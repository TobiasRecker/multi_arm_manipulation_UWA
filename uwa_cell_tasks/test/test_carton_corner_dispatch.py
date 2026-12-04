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


def pilot(monkeypatch):
    names = {arm: joint_names(arm) for arm in ('left_front', *execution.ARMS)}
    worker = execution.WORKER
    joint = names[worker][0]
    start = {key: 0. for keys in names.values() for key in keys}
    before, stop = dict(start, **{joint: .001}), dict(start, **{joint: .0015})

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
            return pose

    envelope = SimpleNamespace(check_trajectory=lambda *args: None)
    monkeypatch.setattr(execution, 'drawing_envelope', lambda *args: envelope)
    monkeypatch.setattr(execution, 'MotionEnvelope', lambda *args: envelope)
    monkeypatch.setattr(execution, 'Chain', lambda *args: LinearChain())
    monkeypatch.setattr(execution, 'model_identity', lambda problem: 'native-model')
    probe = dict(kind='probe', corner_id='x_max_y_max_z_max', axis_world=[1, 0, 0], corner_bounds_mm=[4.],
                 steps=[dict(forward=group('probe', before, stop), reverse=group('reverse', stop, before),
                             distance_m=.0005)])
    plan = dict(schema_version=1, kind=execution.TASK, scope='first', executable=True, success=True,
                start=start, end=start, model_identity='native-model', grasp_binding=dict(run_id='a' * 32),
                tool_profile=dict(kind='closed_gripper', tool0_point_m=[0, 0, .14], corners={probe['corner_id']: {}}),
                speed_percent=100 / 3, limits=execution.drawing_limits(100 / 3),
                proof=dict(upright_return=True, corner_ids=[probe['corner_id']]),
                sequence=[dict(kind='motion', group=group('approach', start, before)), probe,
                          dict(kind='motion', group=group('return', before, start))])
    return plan, SimpleNamespace(names=names, original_description='')


def test_only_exact_single_probe_and_reverses_are_reviewed(monkeypatch):
    plan, model = pilot(monkeypatch)
    _, probe, _, nominal, _ = execution.validated_pilot(plan, model)
    assert [group['phase'] for group in nominal] == ['approach', 'probe', 'reverse', 'return']
    plan['sequence'].insert(2, probe)
    with pytest.raises(ValueError, match='exactly one probe'):
        execution.validated_pilot(plan, model)


@pytest.mark.parametrize('changed', ['scope', 'reverse', 'travel', 'unqualified', 'clearance'])
def test_corner_execution_rejects_changed_branch_or_preview_only(monkeypatch, changed):
    plan, model = pilot(monkeypatch)
    step = plan['sequence'][1]['steps'][0]
    if changed == 'scope':
        plan['scope'] = 'all'
    elif changed == 'reverse':
        step['reverse'] = step['forward']
    elif changed == 'travel':
        step['distance_m'] = .002
    elif changed == 'clearance':
        step['forward']['qualification']['minimum_neighbor_gap_m'] = .035
    else:
        plan['executable'] = False
    with pytest.raises(ValueError):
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
