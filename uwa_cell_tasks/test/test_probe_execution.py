"""Exercise series reporting and the withdrawal order without devices."""

from contextlib import contextmanager, nullcontext
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import execute_probe as execution
import run_probe as library


def test_probe_options_are_shared_between_demo_and_live():
    assert library.validate_request({}) == library.DEFAULTS
    assert library.validate_request({'force_threshold_n': 6, 'speed_mm_s': 10}, 'live') == dict(
        library.DEFAULTS, force_threshold_n=6, speed_mm_s=10)
    assert library.validate_request({'precontact_advance_mm': 3.5}, 'live')['precontact_advance_mm'] == 3.5
    assert library.validate_request({'withdrawal_speed_mm_s': 12})['withdrawal_speed_mm_s'] == 12
    for invalid in ({'speed_mm_s': float('nan')}, {'force_threshold_n': False},
                    {'repetitions': 1.5}, {'max_travel_mm': -1.}, {'precontact_advance_mm': -1.},
                    {'precontact_advance_mm': float('inf')}, {'precontact_advance_mm': True}, {'arm': 'left_rear'},
                    {'withdrawal_speed_mm_s': 0}, {'withdrawal_speed_mm_s': float('inf')}):
        with pytest.raises(ValueError):
            library.validate_request(invalid)


def test_probe_speed_presets_and_provisional_limit():
    program = library.catalog(Path('/unused'), live=False)
    assert program['program_speed'] == dict(presets_mm_s=dict(slow=10., normal=17.5, fast=25.), max_mm_s=25.)
    assert program['defaults']['speed_mm_s'] == 17.5
    for mode in ('demo', 'plan', 'live'):
        assert library.validate_request({}, mode)['speed_mm_s'] == 17.5
        for speed in (10., 13.25, 17.5, 25.):
            assert library.validate_request({'speed_mm_s': speed}, mode)['speed_mm_s'] == speed
        with pytest.raises(ValueError, match='at most 25 mm/s'):
            library.validate_request({'speed_mm_s': 25.2}, mode)


def test_new_carton_plan_rejects_speed_above_provisional_limit_before_creating_output(tmp_path):
    from plan_probe import plan_carton_probe

    out = tmp_path / 'too-fast'
    with pytest.raises(ValueError, match='at most 25 mm/s'):
        plan_carton_probe(out, speed_m_s=.0252)
    assert not out.exists()


def test_new_executable_single_probe_respects_provisional_limit(tmp_path):
    from plan_probe import probe_plan

    out = tmp_path / 'too-fast-single'
    with pytest.raises(ValueError, match='at most 25 mm/s'):
        probe_plan(None, {}, output=out, arm='left_rear', tool_profile={}, direction_xyz=[1, 0, 0],
                   direction_frame='world', max_travel_m=.03, speed_m_s=.0252, force_threshold_n=4,
                   clearance=None, executable=True)
    assert not out.exists()


def test_executor_resolves_relative_staged_plan_before_building_model(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    path = Path('staging/plan.json')
    path.parent.mkdir()
    path.write_text('{"executable": true}')
    monkeypatch.setitem(sys.modules, 'uwa_cell_protection.srv', SimpleNamespace(PrepareProbe=object))

    def model(directory, *args):
        assert directory == tmp_path / 'staging/native-probe-model'
        raise RuntimeError('model test finished')

    monkeypatch.setattr(execution, 'lightweight_hardware_problem', model)
    monkeypatch.setattr(execution, 'config', lambda _: None)
    assert execution.run(SimpleNamespace(plan=path)) == 1
    assert json.loads(path.with_name('execution.json').read_text())['error'] == 'model test finished'


@pytest.mark.parametrize(('scope', 'review_timeout_s'), [
    ('carton_center', 900), ('facing', 1800), ('opposite', 1800), ('all', 1800),
])
def test_executor_waits_for_resume_acknowledgements_before_dispatch(monkeypatch, tmp_path, scope, review_timeout_s):
    arm = 'left_rear'
    holders = ['right_front', 'right_rear']
    arms = [arm, *holders]
    plan = dict(executable=True, model_identity='model', arm=arm, holders=holders, start={}, scope=scope,
                corner_ids=['corner'], sequence=[dict(kind='probe', wall_inset_m=.010)],
                preview={'duration_s': 10.}, limits={'joint_rad_s': .1},
                settings=dict(max_travel_m=.03, speed_m_s=.005, force_threshold_n=4., repetitions=5))
    path = tmp_path / 'plan.json'
    path.write_text(json.dumps(plan))
    client = Mock()
    client.protection_status = dict(paused=False, reason='OPERATOR RESUME', generation=2, arms={
        name: dict(confirmed=False, generation=1, paused=True, factor=0.) for name in arms})

    def acknowledge(timeout_sec):
        for channel in client.protection_status['arms'].values():
            channel.update(confirmed=True, generation=2, paused=False, factor=1.)

    client.spin_once.side_effect = acknowledge
    client.health.side_effect = lambda: setattr(client, 'records', {
        name: {'received_monotonic_s': execution.time.monotonic()} for name in arms})
    store = Mock()
    dispatch = Mock()
    monkeypatch.setitem(sys.modules, 'uwa_cell_protection.srv', SimpleNamespace(PrepareProbe=object))
    monkeypatch.setattr(execution, 'lightweight_hardware_problem', lambda *args: SimpleNamespace(
        profiles={arm: {'namespace': '/left_rear'}}))
    monkeypatch.setattr(execution, 'config', lambda _: None)
    monkeypatch.setattr(execution, 'model_identity', lambda _: 'model')
    monkeypatch.setattr(execution, 'validate_probe_plan', lambda *args: None)
    monkeypatch.setattr(execution, 'ReviewStore', lambda: store)
    monkeypatch.setattr(execution, 'motion_context', nullcontext)
    monkeypatch.setattr(execution, 'MinimalHardwareClient', lambda *args: client)
    approval = Mock(return_value=nullcontext('review'))
    monkeypatch.setattr(execution, 'approval', approval)
    monkeypatch.setattr(execution, 'run_sequence', dispatch)

    assert execution.run(SimpleNamespace(plan=path, photo=None, review_speed_percent=100 / 3)) == 0
    assert approval.call_args.kwargs['timeout_s'] == review_timeout_s
    client.spin_once.assert_called_once()
    store.begin_component.assert_called_once()
    dispatch.assert_called_once()


def test_next_coupled_transfer_processes_lagging_completion_status(monkeypatch):
    arms = ['left_rear', 'right_front', 'right_rear']
    plan = dict(arm=arms[0], holders=arms[1:], tool0_point_m=[0, 0, 0],
                sequence=[dict(kind='motion', group=dict(arms=arms, phase=phase))
                          for phase in ('upright', 'opposite')])
    channels = {arm: {'action_active': False} for arm in arms}
    client = SimpleNamespace(protection_status={'arms': channels})
    events = []

    def follow(_client, group, _segment):
        assert all(not channel['action_active'] for channel in channels.values())
        events.append(group['phase'])
        channels['right_front']['action_active'] = True

    def wait(predicate, *, timeout):
        assert timeout > 0 and not predicate()
        channels['right_front']['action_active'] = False
        events.append('acknowledged')
        assert predicate()

    client.wait = wait
    monkeypatch.setattr(execution, 'Chain', lambda *args: SimpleNamespace(forward=lambda _: np.eye(4)))
    monkeypatch.setattr(execution, 'capture_forces', lambda *_: nullcontext((None, {})))
    monkeypatch.setattr(execution, 'follow_loaded', follow)

    execution.run_sequence(client, plan, SimpleNamespace(original_description='', profiles={}), {}, [], lambda: None)

    assert events == ['upright', 'acknowledged', 'opposite']


def test_worker_pose_and_independent_signed_holder_sum():
    sample = dict(outcome='force_limit', trigger_positions=[.002, 0., 0.],
                  stopped_positions=[.003, 0., 0.], peak_force_n=5.8, force_threshold_n=4.,
                  trigger_device_timestamp=60.04, brake_started_device_timestamp=60.04,
                  stopped_device_timestamp=60.07)
    axis = np.array([1., 0., 0.])
    arms = ('worker', 'front', 'rear')
    rotations = {arm: np.eye(3) for arm in arms}
    rotations['rear'] = np.diag([-1., -1., 1.])

    def row(received, stamp, force, position=0.):
        return dict(received_monotonic_s=received, device_time_s=stamp,
                    wrench_base=[force, 0., 0., 0., 0., 0.], positions=[position, 0., 0.])

    rows = {
        'worker': [row(1.02, 60.01, 0., .00185), row(1.05, 60.04, -5., .002)],
        'front': [row(t, t + 100., f) for t, f in
                  ((.1, 10.), (.2, 10.), (.9, 10.), (1., 10.), (1.05, 13.), (1.1, 10.))],
        'rear': [row(t, t + 500., f) for t, f in
                 ((.1, -9.), (.2, -9.), (.9, -9.), (1., -9.), (1.05, -7.), (1.1, -9.))],
    }
    metrics = execution.metrics(sample, rows, 'worker', arms[1:], axis, rotations, 0., 1., 1.12, np.asarray)
    assert metrics['overtravel_m'] == pytest.approx(.001)
    assert metrics['overshoot_n'] == pytest.approx(1.8)
    assert metrics['trigger_to_standstill_s'] == pytest.approx(.03)
    assert metrics['approach_speed_m_s'] == pytest.approx(.005)
    assert metrics['holder_reaction_peak_n'] == pytest.approx(1.)
    assert metrics['holder_corroboration'] == 'inconclusive'
    rows['rear'][4]['wrench_base'][0] = -10.
    metrics = execution.metrics(sample, rows, 'worker', arms[1:], axis, rotations, 0., 1., 1.12, np.asarray)
    assert metrics['holder_reaction_peak_n'] == pytest.approx(4.)
    assert metrics['holder_corroboration'] == 'confirmed'


def test_withdraws_before_handling_telemetry_failure(monkeypatch):
    events = []
    arm = 'left_rear'
    names = [str(i) for i in range(6)]
    plan = dict(arm=arm, holders=[], tool0_point_m=[0, 0, 0],
                sequence=[dict(kind='probe', label='centre', expects_contact=True,
                               axis_world=[1, 0, 0], group=dict(start=dict.fromkeys(names, 0.)))])
    problem = SimpleNamespace(original_description='', profiles={}, names={arm: names})
    monkeypatch.setattr(execution, 'Chain', lambda *args: SimpleNamespace(forward=lambda _: np.eye(4)))
    measured = [0.001] + [0.] * 5

    @contextmanager
    def capture(*args):
        def fail(*args):
            events.append('trace')
            raise RuntimeError('telemetry read failed')
        yield fail, {}

    def make_return(entry, stopped, phase, **kwargs):
        assert stopped == dict(zip(names, measured, strict=True))
        assert phase == .2
        return {'phase': 'retreat'}

    monkeypatch.setattr(execution, 'capture_forces', capture)
    monkeypatch.setattr(execution, 'run_stroke', lambda *args: (
        dict(outcome='force_limit', stopped_positions=measured, stopped_command_phase_s=.2), 0., 1., 2.))
    monkeypatch.setattr(execution, 'probe_return', make_return)
    monkeypatch.setattr(execution, 'wait_for_reviewed_resume', lambda *args: None)
    monkeypatch.setattr(execution, 'follow_unloaded', lambda _, group, __: events.append(group['phase']))
    result = {'probes': []}
    execution.run_sequence(None, plan, problem, result, [], lambda: events.append('save'))
    assert events == ['retreat', 'trace', 'save']
    assert result['probes'][0]['retreat_completed'] is True
    assert result['probes'][0]['telemetry_error'] == 'telemetry read failed'


def test_wall_series_finishes_checked_withdrawals_and_reports_a_missed_contact(monkeypatch):
    arm = 'left_rear'
    names = [str(i) for i in range(6)]
    sequence = [dict(kind='probe', label=label, expects_contact=True, axis_world=[1, 0, 0],
                     group=dict(start=dict.fromkeys(names, 0.))) for label in ('miss', 'hit')]
    plan = dict(arm=arm, holders=[], tool0_point_m=[0, 0, 0], sequence=sequence, shared_wall_axis=True)
    problem = SimpleNamespace(original_description='', profiles={}, names={arm: names})
    outcomes = iter(('travel_exhausted', 'force_limit'))
    monkeypatch.setattr(execution, 'Chain', lambda *args: SimpleNamespace(forward=lambda _: np.eye(4)))
    monkeypatch.setattr(execution, 'capture_forces', lambda *_: nullcontext((lambda *_: {}, {})))
    monkeypatch.setattr(execution, 'run_stroke', lambda *_: (
        dict(outcome=next(outcomes), stopped_positions=[0.] * 6, stopped_command_phase_s=.2), 0., 1., 2.))
    monkeypatch.setattr(execution, 'probe_return', lambda *args, **kwargs: {'phase': 'retreat'})
    monkeypatch.setattr(execution, 'wait_for_reviewed_resume', lambda *_: None)
    retreat = Mock()
    monkeypatch.setattr(execution, 'follow_unloaded', retreat)
    monkeypatch.setattr(execution, 'metrics', lambda *args: {})

    result = {'probes': []}
    with pytest.raises(RuntimeError, match='No force contact within the reviewed travel at miss'):
        execution.run_sequence(None, plan, problem, result, [], lambda: None)

    assert retreat.call_count == 2
    assert [trial['outcome'] for trial in result['probes']] == ['travel_exhausted', 'force_limit']
    assert all(trial['retreat_completed'] for trial in result['probes'])
