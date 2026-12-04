"""Deterministic regression tests for the offline carton controller family."""

from itertools import product
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))

from carton_local_repair import world_translation
from carton_tolerance_bounds import bound_controls, point_at, split_controls
from carton_tolerance_corridor import CorridorCheck, ParameterBox, controller_controls, interpolate, seam_error
from carton_tolerance_retarget import CartonToleranceRetarget
from offline_motion_proof_cache import OfflineMotionProofCache
from plan_carton_drawing_1to1 import HOLDERS, ROBOT_IDS, joint_names


def test_offline_proof_binds_controller_and_exact_variant_separately_from_hints(tmp_path):
    cache = OfflineMotionProofCache(tmp_path)
    family = {'reference_sha256': 'abc', 'model_signature': 'cell-v1'}
    scope = dict(family, length_m=.0044, tangential_grip_m=0.)
    changed = dict(scope, length_m=.0043)
    report = dict(executable=False, robot_commands_sent=False,
                  individual_audit=dict(geometry_passed=True, original_timing_passed=True))
    controller = b'{"phases": []}\n'
    hints = [{'id': 'present_y_min', 'frame': 'carton'}]

    cache.save_hints(family, hints)
    assert cache.load_hints(family) == hints
    assert cache.load(scope) is None

    receipt = cache.save(scope, report, {'joint': 0.}, controller)
    assert cache.load(scope) == (receipt, controller)
    assert cache.load(changed) is None
    assert cache.load(dict(scope, model_signature='cell-v2')) is None

    (tmp_path / 'controllers' / f'{receipt["controller_sha256"]}.json').write_bytes(b'{}')
    assert cache.load(scope) is None
    assert cache.load_hints(family) == hints


def test_bilinear_restriction_contains_all_measurement_uncertainty():
    region = ParameterBox((-.002, .003), (-.001, .002))
    measurement = ParameterBox((.001, .002), (-.0005, .0005))

    def offset(length, grip):
        return (length + grip, length - grip + length * grip)

    original = np.array([[offset(length, grip) for grip in region.grip] for length in region.length])
    clipped = interpolate(original, region, measurement)
    for (i, length), (j, grip) in product(enumerate(measurement.length), enumerate(measurement.grip)):
        np.testing.assert_allclose(clipped[i, j], offset(length, grip), atol=1e-16)
    with pytest.raises(ValueError, match='outside the verified parameter box'):
        interpolate(original, region, ParameterBox((.002, .00301), measurement.grip))
    with pytest.raises(ValueError, match='Invalid carton tolerance interval'):
        ParameterBox((.002, .001), measurement.grip)


def test_controller_bounds_cover_motion_between_knots():
    # The derivative peaks inside the interval even though the two supplied
    # knot velocities are zero. Restriction must preserve that interpolant.
    time = [0., 2.]
    values = np.array([[[0.], [0.], [0.]], [[1.], [0.], [0.]]])
    controls, = controller_controls(time, values)
    curve = BPoly.from_derivatives(time, values)
    for restricted, begin, end in zip(split_controls(controls), [0., 1.], [1., 2.], strict=True):
        low, high, speed, acceleration = bound_controls(restricted, end - begin)
        check_times = np.linspace(begin, end, 21)
        assert np.all(curve(check_times) >= low) and np.all(curve(check_times) <= high)
        assert np.all(abs(curve(check_times, nu=1)) <= speed)
        assert np.all(abs(curve(check_times, nu=2)) <= acceleration)
        np.testing.assert_allclose(point_at(restricted), curve((begin + end) / 2))


def test_carton_frame_translation_rotates_and_joins_at_rest():
    times = np.arange(11, dtype=float)
    rotation = Rotation.from_euler('z', .4 * times).as_matrix()
    poses = np.broadcast_to(np.eye(4), (len(times), 4, 4)).copy()
    poses[:, :3, :3] = rotation
    twist = np.zeros((len(times), 6))
    twist[:, -1] = .4
    phase = SimpleNamespace(times=times, nominal_object_poses=poses, twist=twist,
                            twist_rate=np.zeros_like(twist))
    direction = np.array([-.0022, 0., 0.])
    window = (1., 3., 7., 9.)
    pullback = world_translation(phase, window, direction, 'carton')
    fixed_world = world_translation(phase, window, direction, 'world')
    for shift in (pullback, fixed_world):
        np.testing.assert_array_equal(shift[[0, 1, 9, 10]], 0.)
    np.testing.assert_allclose(pullback[3:8, 0], rotation[3:8] @ direction)
    np.testing.assert_allclose(pullback[3:8, 1], np.cross(twist[3:8, 3:], pullback[3:8, 0]))
    np.testing.assert_allclose(pullback[3:8, 2], -.4**2 * pullback[3:8, 0])
    np.testing.assert_array_equal(fixed_world[3:8, 1:], 0.)


def test_phase_seam_checks_velocity_and_acceleration():
    first = np.zeros((2, 3, 1))
    second = np.zeros((2, 3, 1))
    assert seam_error([('approach', first), ('draw', second)]) is None
    second[0, 2, 0] = .01
    assert seam_error([('approach', first), ('draw', second)]) == {
        'kind': 'phase_seam', 'phase': 'draw', 'prior_phase': 'approach', 'error': .01,
    }


def test_interval_reserves_uncertainty_for_one_fixed_command(monkeypatch):
    times = np.array([0., 1.])
    values = np.zeros((2, 3, 1))
    controls = controller_controls(times, values)
    box = ParameterBox((0., .001), (0., .001))
    phase = SimpleNamespace(times=times, nominal_values=values,
                            retarget=SimpleNamespace(dimensions=lambda _: [.44, .34, .18]))
    family = SimpleNamespace(phases={'transfer': phase},
                             phase_controls=lambda *_: [(box, None, controls.reshape(1, 1, 1, 6, 1))])
    case = SimpleNamespace(names=('joint',), proof={'phases': []})
    kinematics = SimpleNamespace(
        check=lambda *_args, **_kw: {'issues': [], 'checks': {'grip_closure_m': {'bound': .00008, 'limit': .0001}}},
        reference_carton_excursion=lambda _: (0., 0.), fixed_position=.0001, fixed_angle=.001,
    )
    verifier = CorridorCheck(case, family, kinematics, None, max_depth=0, required_error_budget_m=.00001)
    monkeypatch.setattr(verifier, '_evaluate_geometry', lambda *_a, **_kw: {'proven': True, 'reserve_m': .00005})
    report = verifier.verify_phase('transfer', box, 1)
    assert report['status'] == 'proven'
    assert report['fixed_command_error_budget_m'] == pytest.approx(.00002)

    verifier.required_error_budget_m = .00003
    report = verifier.verify_phase('transfer', box, 1)
    assert report['status'] == 'unproven'
    assert report['blockers'][0]['kind'] == 'fixed_command_kinematic_reserve'


def _chain(arm, base_x):
    names = joint_names(arm)
    joints = []
    axes = [(0, 0, 1), (0, 1, 0), (0, 1, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
    offsets = [(base_x, 0, 0), (0, 0, .15), (.25, 0, 0), (.22, 0, 0), (0, 0, 0), (0, 0, 0)]
    for name, axis, offset in zip(names, axes, offsets, strict=True):
        fixed = np.eye(4)
        fixed[:3, 3] = offset
        joints.append((name, 'revolute', fixed, np.array(axis)))
    return SimpleNamespace(joints=joints)


def test_retarget_preserves_fixed_jaws_worker_and_original_times():
    problem = SimpleNamespace(chains={arm: _chain(arm, i * .4) for i, arm in enumerate(HOLDERS)})
    proof = dict(grasp_offsets={arm: np.eye(4) for arm in HOLDERS}, measured_carton=dict(
        dimensions_nominal_m=[.44, .3425, .18], collision_outer_m=[.44, .345, .18],
    ))
    provisional = CartonToleranceRetarget(problem, proof)
    joints = np.array([.4, -.65, .9, .3, .6, -.2])
    nominal_object = np.eye(4)
    nominal_object[:3, 3] = [.5, .3, .25]
    proof['grasp_offsets'] = {
        arm: np.linalg.inv(nominal_object) @ provisional.kinematics[arm].evaluate(joints[None])[0][0]
        for arm in HOLDERS
    }
    retarget = CartonToleranceRetarget(problem, proof)
    times = [0., .25, 1.75]
    states = {f'{arm}_robotiq_85_left_knuckle_joint': .25 + .1 * i
              for i, arm in enumerate(ROBOT_IDS)}
    trajectories = {}
    for arm in ROBOT_IDS:
        names = joint_names(arm)
        states.update(zip(names, joints, strict=True))
        trajectories[arm] = dict(joint_names=names, duration_s=times[-1], points=[
            dict(time=t, positions=joints.tolist(), velocities=[0.] * 6, accelerations=[0.] * 6) for t in times
        ])
    phase = dict(id='test', start=states, end=states.copy(), trajectories=trajectories, duration_s=times[-1])
    nominal = retarget.retarget_phase(phase, 0., 0.)
    assert nominal == phase
    adapted = retarget.retarget_phase(phase, .002, -.001)
    for name in states.keys() - set(retarget.names):
        assert adapted['start'][name] == adapted['end'][name] == states[name]
    for arm in ('left_front', 'left_rear'):
        assert adapted['trajectories'][arm] == phase['trajectories'][arm]
    offsets = retarget.grasp_offsets(.002, -.001)
    np.testing.assert_allclose(offsets['right_front'][:3, 3] - proof['grasp_offsets']['right_front'][:3, 3],
                               [-.001, -.001, 0.])
    np.testing.assert_allclose(offsets['right_rear'][:3, 3] - proof['grasp_offsets']['right_rear'][:3, 3],
                               [.001, 0., 0.])
    for arm in HOLDERS:
        points = adapted['trajectories'][arm]['points']
        assert [point['time'] for point in points] == times
        poses = retarget.kinematics[arm].evaluate(np.asarray([point['positions'] for point in points]))[0]
        reconstructed = poses @ np.linalg.inv(offsets[arm])
        np.testing.assert_allclose(reconstructed, np.broadcast_to(nominal_object, reconstructed.shape), atol=1e-10)
