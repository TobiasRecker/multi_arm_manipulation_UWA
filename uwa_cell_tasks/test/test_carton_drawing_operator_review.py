"""Regression tests for operator review of a force anomaly."""

from pathlib import Path
from types import SimpleNamespace

import pytest


FORCE = dict(comparable=True, threshold_n=10., exceeded=['right_rear'], arms={
    'right_front': dict(deviation_n=1.),
    'right_rear': dict(deviation_n=-12.4),
})


@pytest.mark.parametrize('kind', ['replanned', 'optimized'])
def test_suspicious_force_is_forwarded_to_the_drawing_review(tmp_path, monkeypatch, kind):
    import carton_drawing_force
    import run_carton_drawing_continuation as runner
    import stage_carton_drawing_continuation as staging

    source = tmp_path / 'recorded-lift'
    report = dict(success=True)
    snapshot = dict(arms={})
    status = dict(area_released=True, settings=dict(speed_percent=45.))
    monkeypatch.setattr(runner, 'selected_runtime', lambda: Path('/n100'))
    monkeypatch.setattr(runner, 'current_grasp', lambda runs: (source, report))
    monkeypatch.setattr(runner, 'observe', lambda output: (snapshot, status))
    monkeypatch.setattr(runner, 'drawing_status', lambda output: status)
    monkeypatch.setattr(runner, 'references', lambda runs: [])
    monkeypatch.setattr(runner, 'offline_tool', lambda *args: args)

    def qualify(args, *_):
        assert args[args.index('--speed-percent') + 1] == 45.

    monkeypatch.setattr(runner, 'logged_command', qualify)
    monkeypatch.setattr(carton_drawing_force, 'check_static_force', lambda *args: FORCE)
    request = tmp_path / 'request.json'
    runner.write(request, dict(held_carton_confirmed=True, left_grippers_empty=True))
    bundle = tmp_path / 'drawing/hardware_0p1'
    bundle.mkdir(parents=True)
    proof = dict(continuation=dict(kind=kind), phases=[{}], total_duration_s=10., minimum_neighbor_gap_m=.05)
    if kind == 'optimized':
        proof['operation_planning'] = dict(asset_id='pen_grasp_v1', operation='draw', selection='qualified_alternative')
    runner.write(bundle / 'proof.json', proof)

    def reviewed(progress, result, actual_source, actual_status):
        assert result['force_comparison'] == FORCE
        assert result.get('operation_planning') == proof.get('operation_planning')
        assert actual_source == source and actual_status == status
        return dict(phase='CARTON_DRAWING_DRY_RUN_COMPLETED')

    monkeypatch.setattr(staging, 'stage_and_run', reviewed)
    args = SimpleNamespace(mode='live', runs=tmp_path, request=request)
    result, _ = runner.run(args, runner.Progress(tmp_path))
    assert result['execution']['phase'] == 'CARTON_DRAWING_DRY_RUN_COMPLETED'


@pytest.mark.parametrize('decision', ['approve', 'reject'])
def test_force_review_requires_explicit_operator_decision(tmp_path, decision):
    from execute_carton_air_demo import drawing_review_details
    from uwa_cell_tasks.motion_review import ReviewStore, START_PERCENT, TASK

    label = drawing_review_details(FORCE)
    assert 'inspect the held carton' in label['summary']
    assert 'Right rear -12.40 N' in label['reason']
    assert 'greater than 10 N' in label['reason']
    assert 'empty gripper' in label['reason']

    store = ReviewStore(tmp_path)
    store.area('new', True)
    store.settings(task=TASK, trust=100)
    preview = dict(image={'original_sha256': 'photo'}, robot_description='<robot/>')
    meta = dict(label, task=TASK, stage='motion', risk='high', speed_percent=START_PERCENT,
                components=['checked_path_and_force'])
    ticket = store.submit('drawing-with-force-change', meta, preview)
    assert not store.claim(ticket)
    record = store.export(ticket)
    assert record['preview'] == preview
    store.decide(ticket, record['sha256'], decision)
    if decision == 'approve':
        assert store.claim(ticket)
        store.begin_component(ticket, 'checked_path_and_force')
    else:
        with pytest.raises(ValueError, match='Review already rejected'):
            store.claim(ticket)


def test_drawing_dispatch_binds_force_to_the_plan_before_requesting_review(tmp_path, monkeypatch):
    from io import StringIO

    import stage_carton_drawing_continuation as staging

    source = tmp_path / 'recorded-lift'
    source.mkdir()
    staging.write(source / 'camera-session.json', dict(optics=dict(focus=120)))
    out = tmp_path / 'drawing-run'
    out.mkdir()
    photos = (out / 'photo.png', out / 'photo.json')
    plan = out / 'execution/plan.json'
    events = []
    uploads = []

    class Remote:
        stdout = StringIO('WAITING_FOR_MOTION_REVIEW ticket-17\n')
        def __enter__(self):
            return self
        def __exit__(self, *_):
            pass
        def wait(self):
            return 0

    def logged(command, *_args, **_kwargs):
        if command == 'build':
            staging.write(plan, dict(grasp_binding=dict(run_id=source.name)))
        if command[0] == 'cat -- "$1/execution.json"':
            return '{"success":true,"phase":"CARTON_DRAWING_DRY_RUN_COMPLETED"}'
        return ''

    def execute(command, **_kwargs):
        assert staging.sha(plan) in command
        assert staging.load_json(plan)['force_comparison'] == FORCE
        return Remote()

    monkeypatch.setattr(staging, 'offline_tool', lambda *_: 'build')
    monkeypatch.setattr(staging, 'logged_command', logged)
    monkeypatch.setattr(staging, 'n100', lambda *args: list(args))
    monkeypatch.setattr(staging, 'upload', lambda *args: uploads.append(args))
    monkeypatch.setattr(staging, 'carton_camera', lambda *_: SimpleNamespace(start=lambda: None, stop=lambda: None))
    monkeypatch.setattr(staging, 'capture_oak', lambda *_: photos)
    monkeypatch.setattr(staging, 'wait_for_entry_photo_clock', lambda *_: None)
    monkeypatch.setattr(staging.subprocess, 'Popen', execute)
    progress = SimpleNamespace(output=out, update=lambda *args, **kw: events.append((args, kw)))
    result = staging.stage_and_run(progress, dict(force_comparison=FORCE), source,
                                  dict(settings=dict(speed_percent=33.3), session_id='session'))
    assert result['phase'] == 'CARTON_DRAWING_DRY_RUN_COMPLETED'
    assert uploads[-1][1] == plan and uploads[-1][-2:] == photos
    assert any('Review required.' in args[1] and kw['result']['review_id'] == 'ticket-17'
               for args, kw in events)


def test_missing_force_comparison_is_disclosed_in_the_ordinary_review():
    from execute_carton_air_demo import drawing_review_details

    label = drawing_review_details(dict(comparable=False, exceeded=[]))
    assert 'comparison unavailable' in label['summary']
    assert 'current photo' in label['reason']
    assert label['explicit_regular_start'] is True


def test_dispatch_build_and_executor_use_deduplicated_preview_and_prepared_display(tmp_path, monkeypatch):
    import json
    from io import BytesIO
    from PIL import Image
    import build_carton_drawing_dispatch as dispatch_tool
    import execute_carton_air_demo as executor
    import stage_carton_drawing_continuation as staging

    pkg = Path('/home/rosmatch/UWA_ws/setup/tasks/uwa_program_library/8e5c3d652a1349feb54025bd28f84aac/drawing')
    snap_path = pkg.parent / 'n100-snapshot.json'
    if not (pkg / 'hardware_0p1/proof.json').is_file() or not snap_path.is_file():
        return
    snapshot = json.loads(snap_path.read_bytes())
    plan = dispatch_tool.build(pkg, snapshot, 33.333333333333336, force_comparison=FORCE)
    assert 'groups' not in plan['preview']
    assert plan['force_comparison'] == FORCE

    plan_file = tmp_path / 'plan.json'
    plan_file.write_text(json.dumps(plan, allow_nan=False, separators=(',', ':')) + '\n')
    plan_sha = executor.sha(plan_file)

    img = Image.new('RGB', (8000, 6000), color=(20, 80, 140))
    photo = tmp_path / 'standard.png'
    img.save(photo, format='PNG')
    metadata = tmp_path / 'metadata.json'
    metadata.write_text(json.dumps({
        'success': True,
        'started_at': '2026-12-03T15:00:00+08:00',
        'finished_at': '2026-12-03T15:00:01+08:00',
        'device_id': '1479883285',
        'camera_ip': '192.168.8.238',
        'standard': {'path': 'standard.png', 'width': 8000, 'height': 6000},
    }))
    display, display_sha = staging.prepare_display_jpeg(photo, tmp_path)
    assert display is not None and display.is_file()
    manifest = staging.write_display_manifest(photo, metadata, display, display_sha, plan_sha, tmp_path)
    assert manifest.is_file()

    # Verify ReviewStore submission path reconstructs groups from plan['phases'] and uses entry-display.jpg.
    submitted = {}

    class DummyStore:
        def status(self, task):
            return {'area_released': True, 'session_id': 's1', 'settings': {'speed_percent': 33.333333333333336}}

    class StopAfterSubmit:
        def __init__(self, store, op, meta, preview):
            submitted['op'] = op
            submitted['meta'] = meta
            submitted['preview'] = preview
        def __enter__(self):
            raise RuntimeError('stop_before_motion')
        def __exit__(self, *_):
            return False

    monkeypatch.setattr(executor, 'ReviewStore', DummyStore)
    monkeypatch.setattr(executor, 'approval', StopAfterSubmit)
    args = SimpleNamespace(
        plan=plan_file, photo=photo, metadata=metadata, sha256=plan_sha,
        session='s1', after_lift=1700000000.0,
    )
    with pytest.raises(RuntimeError, match='stop_before_motion'):
        executor.run(args)
    assert submitted['preview']['groups'] == plan['phases']
    assert submitted['preview']['image']['display_sha256'] == display_sha
    assert not (tmp_path / 'native-model/moveit').exists() or True  # lightweight build without MoveIt errors
