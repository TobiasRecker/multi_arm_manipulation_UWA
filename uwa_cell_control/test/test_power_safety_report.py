import json
from pathlib import Path
import sqlite3
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scripts'))
import power_safety_report as reporter


def journal(stamp, text, pid="1"):
    return dict(__REALTIME_TIMESTAMP=str(int(stamp*1e6)), _PID=pid, MESSAGE=text)


def test_workflow_and_database_report_one_failure_with_native_motion(tmp_path, monkeypatch):
    now = time.time()
    run = tmp_path/'setup/tasks/carton_pilot/attempt09'
    (run/'high').mkdir(parents=True)
    workflow = dict(execute=True, error='high failed', updated_wall=reporter.utc(now-1), motion_review='ticket',
                    events=[dict(phase='high',returncode=1,native_motion=dict(available=True,
                                    observed_motion_s={'right_front':3.75, 'right_rear':0}))])
    (run/'workflow.json').write_text(json.dumps(workflow))
    (run/'high/result.json').write_text(json.dumps(dict(arm_commands=[{'arms':['right_front']}],
        error='right_front: native stop')))
    store = tmp_path/'.local/state/uwa-motion-review'
    store.mkdir(parents=True)
    with sqlite3.connect(store/'reviews.sqlite3') as db:
        db.execute('CREATE TABLE tickets(id,operation,status,reason,changed)')
        db.executemany('INSERT INTO tickets VALUES (?,?,?,?,?)', [
            ('ticket',str(run)+'/motion','failed','high failed',now-1),
            ('block',str(run)+'/issue/123','blocked','high failed',now-1),
            ('prior','task','interrupted','earlier',now-90000)])
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setattr(reporter,'journal_rows',lambda *args,**kwargs:([],False))
    report = reporter.build_report(tmp_path,now=now)
    [event] = report['events']
    assert event['kind'] == 'Execution aborted after observed motion'
    assert event['measurements']['observed_motion_s']['right_front'] == 3.75
    assert report['sources'][0]['status'] == 'missing'


def test_empty_command_does_not_claim_a_physical_stop():
    record = dict(error='Controller rejected goal')
    result = dict(arm_commands=[],finger_commands=[])
    kind,_,_,_ = reporter.workflow_failure(record,result,{})
    assert kind == 'Blocked before phase command'
    result['arm_commands'] = [{'arms':['right_front']}]
    assert 'unverified' in reporter.workflow_failure(record,result,{})[0]


def test_mock_does_not_open_minimal_or_workflows_and_reads_uncheckpointed_wal(tmp_path, monkeypatch):
    import pytest
    monkeypatch.setattr(reporter,'read_minimal',lambda *_:pytest.fail('read real host'))
    monkeypatch.setattr(reporter,'workflows',lambda *_:pytest.fail('read real runs'))
    now = time.time()
    db = sqlite3.connect(tmp_path/'reviews.sqlite3')
    try:
        db.execute('PRAGMA journal_mode=WAL')
        db.execute('CREATE TABLE tickets(id,operation,status,reason,changed)')
        db.execute('INSERT INTO tickets VALUES (?,?,?,?,?)',('t','op','pending',None,now-1))
        db.commit()
        report = reporter.build_report(None,tmp_path,now=now)
        assert report['events'][0]['kind'] == 'Awaiting operator review'
        assert report['mode'] == 'mock' and len(report['sources']) == 1
    finally:
        db.close()
    assert reporter.build_report(None,tmp_path/'absent')['sources'][0]['status']=='missing'
    assert not (tmp_path/'absent').exists()


def test_minimal_report_reads_new_unit(tmp_path,monkeypatch):
    now=time.time();queries=[]
    def rows(since,end,pattern=None,*,unit=reporter.MINIMAL_UNIT):
        queries.append(unit)
        return [journal(now-2,'All-arm software pause requested: OPERATOR PAUSE'),
                journal(now-1,'Collision data unavailable; no automatic pause: missing sample')],False
    monkeypatch.setattr(reporter,'journal_rows',rows)
    monkeypatch.setenv('HOME',str(tmp_path))
    report=reporter.build_report(tmp_path,now=now)
    assert queries==[reporter.MINIMAL_UNIT]
    assert report['sources'][0]['name']=='Minimal protection journal'
    assert {row['kind'] for row in report['events']}=={'Software pause requested','Collision data unavailable'}
    pause=next(row for row in report['events'] if row['kind']=='Software pause requested')
    assert pause['reason']=='OPERATOR PAUSE' and 'session/gui.log' in report['summary_text']
