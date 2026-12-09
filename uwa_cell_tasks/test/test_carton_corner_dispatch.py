import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

TOOLS = Path(__file__).resolve().parents[2] / 'tools'
sys.path.insert(0, str(TOOLS))

import execute_carton_corner_contact as execution
import run_carton_corners as library
from run_carton_drawing_continuation import latest_cell_run
from uwa_cell_motion.common import joint_names


def pilot(monkeypatch, *, travel_m=.0005, clearance_m=None, lateral_drift=0., step_m=.0005):
    names = {arm: joint_names(arm) for arm in ('left_front', *execution.ARMS)}
    worker = execution.WORKER
    joint = names[worker][0]
    start = {key: 0. for keys in names.values() for key in keys}
    before = dict(start, **{joint: .001})

    def group(phase, left, right):
        points = [dict(time=t, positions=[positions[key] for key in names[worker]],
                       velocities=[0.] * 6, accelerations=[0.] * 6)
                  for t, positions in ((0., left), (1., right))]
        return dict(phase=phase, arms=[worker], start=left, end=right, duration_s=1.,
                    qualification=dict(checked_samples=10, minimum_neighbor_gap_m=.1,
                                       closure_error_rad=0, closure_error_m=0),
                    trajectories={worker: dict(joint_names=names[worker], points=points, duration_s=1.)})

    class LinearChain:
        def forward(self, state):
            pose = np.eye(4)
            pose[0, 3] = state[joint]
            pose[1, 3] = max(0., state[joint] - before[joint]) * lateral_drift
            return pose

    envelope = SimpleNamespace(check_trajectory=lambda *args: None)
    monkeypatch.setattr(execution, 'drawing_envelope', lambda *args: envelope)
    monkeypatch.setattr(execution, 'MotionEnvelope', lambda *args: envelope)
    monkeypatch.setattr(execution, 'Chain', lambda *args: LinearChain())
    monkeypatch.setattr(execution, 'model_identity', lambda problem: 'native-model')
    probe = dict(kind='probe', corner_id='x_max_y_max_z_max', axis_world=[1, 0, 0], corner_bounds_mm=[], steps=[])
    previous, lower = before, 0.
    for upper in np.linspace(0., travel_m, round(travel_m / step_m) + 1)[1:]:
        upper = float(upper)
        reached = dict(before, **{joint: before[joint] + upper})
        forward, reverse = group('probe', previous, reached), group('reverse', reached, previous)
        bound = 4. if clearance_m is None or upper >= clearance_m - 1e-6 else None
        if clearance_m is not None:
            for stroke in (forward, reverse):
                stroke['qualification'].update(first_possible_contact_m=clearance_m,
                                               minimum_axial_travel_m=lower, maximum_axial_travel_m=upper,
                                               possible_contact_bound_mm=bound)
        probe['steps'].append(dict(forward=forward, reverse=reverse, distance_m=upper))
        probe['corner_bounds_mm'].append(bound)
        previous, lower = reached, upper
    plan = dict(schema_version=1, kind=execution.TASK, scope='first', executable=True, success=True,
                start=start, end=start, model_identity='native-model', grasp_binding=dict(run_id='a' * 32),
                tool_profile=dict(kind='closed_gripper', tool0_point_m=[0, 0, .14], corners={probe['corner_id']: {}}),
                speed_percent=100 / 3, limits=execution.drawing_limits(100 / 3),
                proof=dict(upright_return=True, corner_ids=[probe['corner_id']]),
                sequence=[dict(kind='motion', group=group('approach', start, before)), probe,
                          dict(kind='motion', group=group('return', before, start))])
    if clearance_m is not None:
        plan.update(recipe_sha256='a' * 64, probe_settings=dict(clearance_m=clearance_m,
                    maximum_travel_m=travel_m, maximum_depth_m=.003, maximum_step_m=step_m,
                    maximum_speed_m_s=.005, threshold_n=4.))
        plan['tool_profile']['sha256'] = 'b' * 64
        plan['grasp_binding'].update(corner_start='measured_four_arm', snapshot_sha256='c' * 64)
        probe.update(first_possible_contact_m=clearance_m, feature_pre_world_m=[before[joint], 0., .14])
    return plan, SimpleNamespace(names=names, original_description='')


def test_only_exact_single_probe_and_reverses_are_reviewed(monkeypatch):
    plan, model = pilot(monkeypatch)
    _, probe, _, nominal, _, _ = execution.validated_pilot(plan, model)
    assert [group['phase'] for group in nominal] == ['approach', 'probe', 'reverse', 'return']
    plan['sequence'].insert(2, probe)
    with pytest.raises(ValueError, match='exactly one probe'):
        execution.validated_pilot(plan, model)


@pytest.mark.parametrize('return_carton', [True, False])
def test_facing_review_checks_four_distinct_targets_and_the_final_retreat(monkeypatch, return_carton):
    plan, model = pilot(monkeypatch)
    approach, probe, retreat = plan['sequence']
    corner_ids = [f'x_{x}_y_max_z_{z}' for x in ('max', 'min') for z in ('max', 'min')]
    plan.update(end=plan['start'], corner_ids=corner_ids, sequence=[])
    for corner in corner_ids:
        plan['sequence'].extend((approach, dict(probe, corner_id=corner), retreat))
    if not return_carton:
        group = retreat['group']
        trajectory = group['trajectories'][execution.WORKER]
        joint = trajectory['joint_names'][0]
        final_position = group['start'][joint] / 2
        final_point = dict(trajectory['points'][-1], positions=[final_position, 0., 0., 0., 0., 0.])
        plan['end'] = dict(plan['start'], **{joint: final_position})
        plan['proof']['upright_return'] = False
        final_trajectory = dict(trajectory, points=[trajectory['points'][0], final_point])
        final_group = dict(group, phase=f'retreat_{corner_ids[-1]}', end=plan['end'],
                           trajectories={execution.WORKER: final_trajectory})
        retreat = dict(kind='motion', group=final_group)
        plan['sequence'][-1] = retreat

    legs, after, groups, _, _ = execution.validated_sequence(plan, model, 4)
    assert [entry['corner_id'] for _, entry in legs] == corner_ids
    assert after == [retreat['group']]
    assert len(groups) == 16

    if not return_carton:
        final_group['phase'] = 'return_upright'
        with pytest.raises(ValueError, match='end with the last probe retreat'):
            execution.validated_sequence(plan, model, 4)
        final_group['phase'] = f'retreat_{corner_ids[-1]}'

    plan['sequence'][-2]['corner_id'] = corner_ids[0]
    with pytest.raises(ValueError, match='cover all four corners'):
        execution.validated_sequence(plan, model, 4)


def test_facing_shift_is_accepted_by_the_live_library_request():
    options = dict(held_carton_confirmed=True, left_grippers_empty=True, worker_gripper_closed=True,
                   facing_shift_mm=50)
    library.validate_request(options, mode='live')
    library.validate_request(dict(options, all_sides=True), mode='live')
    library.validate_request(None, mode='plan')
    with pytest.raises(ValueError, match='rearward carton shift'):
        library.validate_request(dict(options, facing_shift_mm=-50), mode='live')
    with pytest.raises(ValueError, match='continuous eight-corner route'):
        library.validate_request(dict(options, all_sides='yes'), mode='live')


@pytest.mark.parametrize(('target', 'object_status', 'busy', 'closed'), [
    (255, 3, False, True),
    (255, 2, False, False),
    (230, 3, False, False),
    (255, 3, True, False),
])
def test_nominal_probe_uses_the_gripper_completion_state(monkeypatch, target, object_status, busy, closed):
    registers = dict(ACT=1, STA=3, FLT=0, POS=239, PRE=target, OBJ=object_status)
    monkeypatch.setattr(execution, 'read_register_status', lambda *_: dict(registers=registers, busy=busy))
    profile = dict(geometry_source='nominal')
    if closed:
        assert execution.worker_gripper(None, profile) == registers
    else:
        with pytest.raises(ValueError, match='fully closed without the carton'):
            execution.worker_gripper(None, profile)


def test_side_wall_radius_requires_a_nominal_two_finger_contact():
    pads = [f'{execution.WORKER}_robotiq_85_{side}_finger_tip_link' for side in ('left', 'right')]
    plan = dict(corner_tolerance_m=.012, side_contact_radius_m=.018,
                tool_profile=dict(geometry_source='nominal', contact_links=pads),
                sequence=[dict(kind='probe', side_contact_below_m=.010)])
    assert execution.corner_tolerance_mm(plan) == pytest.approx(18.)
    with pytest.raises(ValueError, match='two-finger side contact'):
        execution.corner_tolerance_mm(dict(plan, sequence=[dict(kind='probe')]))
    with pytest.raises(ValueError, match='two-finger side contact'):
        execution.corner_tolerance_mm(dict(plan, side_contact_radius_m=.0185))


@pytest.mark.parametrize('changed', ['reverse', 'unqualified', 'clearance'])
def test_corner_execution_rejects_changed_branch_or_preview_only(monkeypatch, changed):
    plan, model = pilot(monkeypatch)
    step = plan['sequence'][1]['steps'][0]
    if changed == 'reverse':
        step['reverse'] = step['forward']
    elif changed == 'clearance':
        step['forward']['qualification']['minimum_neighbor_gap_m'] = .035
    else:
        plan['executable'] = False
    with pytest.raises(ValueError):
        execution.validated_pilot(plan, model)


@pytest.mark.parametrize('travel_m, clearance_m', [(.030, .027), (.011, .008)])
def test_extended_probe_binds_travel_and_preserves_the_checked_reverse(monkeypatch, travel_m, clearance_m):
    plan, model = pilot(monkeypatch, travel_m=travel_m, clearance_m=clearance_m)
    _, probe, _, nominal, _, _ = execution.validated_pilot(plan, model)
    steps = probe['steps']
    assert len(steps) == round(travel_m / .0005)
    assert steps[-1]['distance_m'] == travel_m
    assert len(nominal) == 2 * len(steps) + 2
    first_hit_index = round(clearance_m / .0005) - 1
    assert probe['corner_bounds_mm'][:first_hit_index] == [None] * first_hit_index
    assert probe['corner_bounds_mm'][first_hit_index] == 4.
    assert nominal[len(steps) + 1] == steps[-1]['reverse']


def test_extended_probe_uses_the_frozen_feed_limit(monkeypatch):
    plan, model = pilot(monkeypatch, travel_m=.030, clearance_m=.027)
    plan['probe_settings']['maximum_speed_m_s'] = .004
    limits = []

    def envelope(*args):
        limits.append(args[-1])
        return SimpleNamespace(check_trajectory=lambda *args: None)

    monkeypatch.setattr(execution, 'MotionEnvelope', envelope)
    execution.validated_pilot(plan, model)
    assert limits == [.004]


def test_nominal_probe_qualifies_22_to_28_mm_with_30_mm_total_travel(monkeypatch):
    plan, model = pilot(monkeypatch, travel_m=.030, clearance_m=.022)
    plan['tool_profile']['geometry_source'] = 'nominal'
    plan['probe_settings'].update(maximum_depth_m=.008, axial_uncertainty_m=.003)
    probe = plan['sequence'][1]
    probe['last_possible_contact_m'] = .028
    assert execution.validated_pilot(plan, model)[1] is probe

    probe['last_possible_contact_m'] = .030
    with pytest.raises(ValueError, match='Nominal contact interval'):
        execution.validated_pilot(plan, model)


@pytest.mark.parametrize('tolerance_m, nominal, accepted', [
    (None, False, 10.), (.01, False, 10.), (.012, True, 12.), (.01, True, 10.),
    (.011, True, 11.), (.012, False, None), (.013, True, None), (.009, True, None),
])
def test_corner_tolerance_is_read_from_the_plan_with_a_12_mm_nominal_cap(monkeypatch, tolerance_m,
                                                                        nominal, accepted):
    plan, model = pilot(monkeypatch, travel_m=.030, clearance_m=.022)
    if nominal:
        plan['tool_profile']['geometry_source'] = 'nominal'
        plan['probe_settings'].update(maximum_depth_m=.008, axial_uncertainty_m=.003)
        plan['sequence'][1]['last_possible_contact_m'] = .028
    plan.pop('corner_tolerance_m', None)
    if tolerance_m is not None:
        plan['corner_tolerance_m'] = tolerance_m
    if accepted is None:
        with pytest.raises(ValueError, match='corner tolerance'):
            execution.validated_pilot(plan, model)
    else:
        assert execution.validated_pilot(plan, model)[-1] == pytest.approx(accepted)


@pytest.mark.parametrize('changed, reason', [
    ('settings_absent', 'probe settings'),
    ('larger_depth', 'limits'),
    ('faster_feed', 'limits'),
])
def test_extended_probe_rejects_unqualified_metadata_before_review(monkeypatch, changed, reason):
    plan, model = pilot(monkeypatch, travel_m=.030, clearance_m=.027)
    if changed == 'settings_absent':
        del plan['probe_settings']
    elif changed == 'larger_depth':
        plan['probe_settings']['maximum_depth_m'] = .004
    else:
        plan['probe_settings']['maximum_speed_m_s'] = .006
    with pytest.raises(ValueError, match=reason):
        execution.validated_pilot(plan, model)


def test_corner_possible_dispatch_invalidates_previous_grasp(tmp_path):
    grasp = tmp_path / ('a' * 32)
    corner = tmp_path / ('b' * 32)
    for directory, program, hour in ((grasp, 'carton-supported-v1', 12), (corner, 'carton-corners-v1', 13)):
        directory.mkdir()
        (directory / 'run.json').write_text(json.dumps(dict(
            program=program, mode='live', started_at=f'2026-12-03T{hour}:00:00+08:00')))
    assert latest_cell_run(tmp_path)[0] == grasp
    (corner / 'motion-may-have-run').touch()
    assert latest_cell_run(tmp_path)[0] == corner


def test_corner_catalog_allows_nominal_live_without_measured_profile(tmp_path, monkeypatch):
    """Anti-regression: no invented measured-profile requirement for the nominal pilot."""
    source, repeat = (tmp_path / name for name in ('a' * 32, 'b' * 32))
    monkeypatch.setattr(library, 'TOOL_PROFILE', tmp_path / 'missing-profile.json')
    monkeypatch.setattr(library, 'held_drawing_reference', lambda _: (repeat, source, {}))
    entry = library.catalog(tmp_path, live=True)
    assert entry['plan_available'] is True
    assert entry['live_available'] is True
    assert entry['live_blocker'] is None
    assert entry['contact_geometry'] == 'nominal'
    assert entry['grasp_run'] == source.name and entry['held_drawing_run'] == repeat.name


def test_archive_proof_survives_interrupted_extra_search(tmp_path, monkeypatch):
    def interrupted_search(*args, **kwargs):
        package = tmp_path / 'corners'
        package.mkdir()
        (package / 'plan.json').write_text(json.dumps(dict(
            success=True, duration_s=20, proof=dict(corner_ids=['known-corner']), sequence=[])))
        raise RuntimeError('Additional search interrupted')

    monkeypatch.setattr(library, 'logged_command', interrupted_search)
    result = {}
    message = library.run(SimpleNamespace(mode='demo'), library.Progress(tmp_path), result)
    assert result['qualified']
    assert result['artifacts']['corner_proof'] == 'corners/plan.json'
    assert 'interrupted' in message


@pytest.mark.parametrize('mode, explicit, nominal', [
    ('plan', False, False), ('plan', True, False), ('live', False, False), ('live', False, True),
])
def test_bound_corner_runner_uses_the_shared_completed_reference(tmp_path, monkeypatch, mode, explicit, nominal):
    source, repeat = (tmp_path / name for name in ('a' * 32, 'b' * 32))
    snapshot = dict(model_identity='test-model', arms={})
    status = dict(area_released=True, settings=dict(speed_scope='task', speed_percent=100 / 3))
    profile = tmp_path / 'tool.json'
    if not nominal:
        profile.write_text('{}')
    request = dict(held_carton_confirmed=True, left_grippers_empty=True)
    if explicit:
        request['held_drawing_run'] = repeat.name
    if mode == 'live':
        request['worker_gripper_closed'] = True
    request_path = tmp_path / 'request.json'
    request_path.write_text(json.dumps(request))

    monkeypatch.setattr(library, 'TOOL_PROFILE', profile)
    monkeypatch.setattr(library, 'held_drawing_reference', lambda _: (repeat, source, {}))
    monkeypatch.setattr(library, 'selected_runtime', lambda: 'current-runtime')
    monkeypatch.setattr(library, 'observe', lambda _: (snapshot, {}))
    monkeypatch.setattr(library, 'task_status', lambda _: status)
    monkeypatch.setattr(library, 'offline_tool', lambda *args: args)
    stages = []

    def plan_corners(command, *_):
        assert command[command.index('--bind-held-run') + 1] == source
        assert command[command.index('--repeat-from') + 1] == repeat
        observed = command[command.index('--snapshot-file') + 1]
        assert json.loads(observed.read_bytes()) == snapshot
        assert ('--scope' in command) == (mode == 'live')
        assert ('--tool-profile' in command) == (mode == 'live' and not nominal)
        assert ('--nominal-gripper' in command) == nominal
        package = command[command.index('--output') + 1]
        package.mkdir()
        library.write(package / 'plan.json', dict(
            success=True, executable=(mode == 'live'), model_identity=snapshot['model_identity'],
            speed_percent=100 / 3, proof=dict(corner_ids=['upper']), sequence=[],
            grasp_binding=dict(run_id=source.name, repeat_from_run_id=repeat.name,
                               snapshot_sha256=library.sha(observed)),
        ))

    def stage(progress, result, bound_source, actual_settings, plan_path):
        assert bound_source == source and actual_settings == status and plan_path.is_file()
        stages.append(plan_path)
        return dict(probe=dict(outcome='contact_confirmed'))

    monkeypatch.setattr(library, 'logged_command', plan_corners)
    monkeypatch.setattr(library, 'stage_and_run', stage)
    args = SimpleNamespace(mode=mode, request=request_path, runs=tmp_path)
    result = {}
    library.run(args, library.Progress(tmp_path), result)
    assert result['grasp_run'] == source.name and result['held_drawing_run'] == repeat.name
    assert bool(stages) == (mode == 'live')
    advertised = library.catalog(tmp_path, True)
    assert advertised['grasp_run'] == source.name and advertised['held_drawing_run'] == repeat.name


@pytest.mark.parametrize('repeat_available', [True, False])
def test_corner_runner_rejects_stale_explicit_reference_before_observing(tmp_path, monkeypatch, repeat_available):
    source, repeat = (tmp_path / name for name in ('a' * 32, 'b' * 32))
    request = tmp_path / 'request.json'
    request.write_text(json.dumps(dict(
        held_carton_confirmed=True, left_grippers_empty=True, held_drawing_run='c' * 32)))
    monkeypatch.setattr(library, 'held_drawing_reference',
                        lambda _: (repeat if repeat_available else None, source, {}))
    monkeypatch.setattr(library, 'selected_runtime', lambda: 'current-runtime')
    monkeypatch.setattr(library, 'observe', lambda _: pytest.fail('Must not observe a stale request'))
    args = SimpleNamespace(mode='plan', request=request, runs=tmp_path)
    with pytest.raises(ValueError, match='drawing reference changed'):
        library.run(args, library.Progress(tmp_path), {})


def test_live_corner_runner_rejects_a_different_snapshot_binding(tmp_path, monkeypatch):
    source = tmp_path / ('a' * 32)
    request = tmp_path / 'request.json'
    request.write_text(json.dumps(dict(
        held_carton_confirmed=True, left_grippers_empty=True, worker_gripper_closed=True)))
    snapshot = dict(model_identity='test-model', arms={})
    profile = tmp_path / 'tool.json'
    profile.write_text('{}')
    monkeypatch.setattr(library, 'TOOL_PROFILE', profile)
    monkeypatch.setattr(library, 'held_drawing_reference', lambda _: (None, source, {}))
    monkeypatch.setattr(library, 'selected_runtime', lambda: 'current-runtime')
    monkeypatch.setattr(library, 'observe', lambda _: (snapshot, {}))
    monkeypatch.setattr(library, 'task_status',
                        lambda _: dict(area_released=True, settings=dict(speed_scope='task', speed_percent=100 / 3)))

    def mismatched_plan(*args, **kwargs):
        package = tmp_path / 'corners'
        package.mkdir()
        library.write(package / 'plan.json', dict(
            success=True, executable=True, model_identity=snapshot['model_identity'], speed_percent=100 / 3,
            proof=dict(corner_ids=['upper']), sequence=[],
            grasp_binding=dict(run_id=source.name, snapshot_sha256='different-observation'),
        ))

    monkeypatch.setattr(library, 'logged_command', mismatched_plan)
    monkeypatch.setattr(library, 'stage_and_run', lambda *args: pytest.fail('Snapshot mismatch must precede review'))
    args = SimpleNamespace(mode='live', request=request, runs=tmp_path)
    with pytest.raises(ValueError, match='currently bound'):
        library.run(args, library.Progress(tmp_path), {})
