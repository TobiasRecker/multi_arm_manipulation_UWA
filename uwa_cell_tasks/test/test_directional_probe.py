"""Verify the arbitrary-stop withdrawing trajectory sent to JTC."""

from types import SimpleNamespace

import numpy as np
import pytest
from scipy.interpolate import BPoly

from uwa_cell_motion.common import joint_names
from uwa_cell_tasks import contact_drawing, directional_probe as probe
from uwa_cell_tasks.timing import interpolation_peak


def test_transport_spline_preserves_exact_rest_conditions(monkeypatch):
    original = contact_drawing.sample_segment

    def rounded_segment(segment, times, derivative):
        sampled = original(segment, times, derivative).copy()
        sampled[[0, -1]] = np.nextafter(sampled[[0, -1]], np.inf)
        return sampled

    monkeypatch.setattr(contact_drawing, 'sample_segment', rounded_segment)
    rows = [[-.37, .63], [-.52, .78]]
    _, values, _, _ = contact_drawing.controller_spline(rows, np.array([0., 1.]),
                                                        (.1, .2, 2.), 'probe_transfer')
    np.testing.assert_array_equal(values[[0, -1], 0], [rows[0], rows[-1]])
    np.testing.assert_array_equal(values[[0, -1], 1:], np.zeros((2, 2, 2)))


@pytest.fixture
def forward():
    arm = 'left_rear'
    names = joint_names(arm)
    parent = 'world'
    joints = []
    for name in names:
        link = name + '_link'
        joints.append(f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
                      f'<child link="{link}"/><origin xyz="0.1 0 0"/><axis xyz="0 0 1"/></joint>')
        parent = link
    joints.append(f'<joint name="tool_mount" type="fixed"><parent link="{parent}"/>'
                  f'<child link="{arm}_tool0"/><origin xyz="0.1 0 0"/></joint>')
    problem = SimpleNamespace(original_description=f'<robot name="probe">{"".join(joints)}</robot>')
    knots = np.array([0., .3, .6, .9])
    q = np.zeros((4, 6))
    q[:, 0] = [.0, .001, .002, .003]
    velocity = np.zeros_like(q)
    velocity[1:3, 0] = 1. / 300
    zero = np.zeros_like(q)
    points = [dict(time=t, positions=x.tolist(), velocities=v.tolist(), accelerations=a.tolist())
              for t, x, v, a in zip(knots, q, velocity, zero, strict=True)]
    curve = BPoly.from_derivatives(knots, np.stack([q, velocity, zero], axis=1))
    trajectory = dict(joint_names=names, points=points, duration_s=.9)
    state = dict.fromkeys(probe.JOINTS, 0.)
    group = dict(arms=[arm], start=state, duration_s=.9, trajectories={arm: trajectory})
    entry = dict(label='test', group=group, checked_return=dict(tool0_point_m=[.02, 0., 0.],
                 joint_limit_rad_s=.1, tcp_limit_m_s=.005, minimum_neighbor_gap_m=.047))
    return problem, entry, arm, names, state, curve


@pytest.mark.parametrize('phase', [.02, .2, .3, .44, .77, .9])
@pytest.mark.parametrize('continuous', [False, True])
def test_reverse_prefix_starts_at_measured_joints(forward, phase, continuous):
    problem, entry, arm, names, state, curve = forward
    entry['checked_return']['continuous'] = continuous
    actual = curve(phase)
    actual[1] += .0002
    state.update(zip(names, actual, strict=True))
    withdrawal = probe.probe_return(entry, state, phase, problem=problem)
    assert withdrawal['start'] == state
    assert withdrawal['end'] == dict.fromkeys(probe.JOINTS, 0.)
    trajectory = withdrawal['trajectories'][arm]
    positions = [p['positions'][0] for p in trajectory['points']]
    assert positions == sorted(positions, reverse=True)
    assert interpolation_peak(trajectory, 2) <= probe.ACCELERATION_RAD_S2
    assert interpolation_peak(trajectory, 3) <= probe.JERK_RAD_S3
    assert withdrawal['qualification']['minimum_neighbor_gap_m'] == .047


def test_reverse_uses_adjacent_certified_interval(forward):
    problem, entry, arm, names, state, curve = forward
    # A measured point 0.2 s ahead of the nominal knot estimate is accepted
    # when the neighboring checked envelope contains its return connector.
    q = curve(.44)
    q[0] += .0007
    state.update(zip(names, q, strict=True))
    withdrawal = probe.probe_return(entry, state, .299, problem=problem)
    assert withdrawal['trajectories'][arm]['points'][1]['positions'][0] == .001


def test_continuous_reverse_reuses_certified_intervals_and_skips_knot_stops(forward):
    problem, entry, arm, names, state, curve = forward
    phase = .8
    measured = curve(phase)
    measured[1] += .0002
    state.update(zip(names, measured, strict=True))
    legacy = probe.probe_return(entry, state, phase, problem=problem)
    entry['checked_return'].update(continuous=True, tcp_limit_m_s=.010)
    withdrawal = probe.probe_return(entry, state, phase, problem=problem)
    trajectory = withdrawal['trajectories'][arm]
    points = trajectory['points']
    assert withdrawal['start'] == state
    assert withdrawal['end'] == legacy['end']
    assert withdrawal['duration_s'] < legacy['duration_s']
    assert any(any(point['velocities']) for point in points[1:-1])
    assert not any(points[0]['velocities']) and not any(points[-1]['velocities'])
    boxes = probe.return_boxes(entry['group']['trajectories'][arm])[::-1]
    controls = probe.bernstein_controls(points)
    assert np.all(controls >= boxes[:, 0, None, :])
    assert np.all(controls <= boxes[:, 1, None, :])
    assert interpolation_peak(trajectory, 2) <= probe.ACCELERATION_RAD_S2
    assert interpolation_peak(trajectory, 3) <= probe.JERK_RAD_S3


@pytest.mark.parametrize(('override', 'tcp_limit', 'expected'), [
    (None, .083, .020), (.012, .083, .012), (.080, .050, .050),
])
def test_withdrawal_feed_defaults_to_double_and_respects_override(override, tcp_limit, expected):
    assert probe.withdrawal_feed(.010, override, tcp_limit) == expected


def test_wall_targets_enforce_a_shared_axis_and_central_reflection():
    axis = np.array([0., -1., 0.])
    plan = dict(scope='all', axis_world=axis.tolist(), sequence=[])
    for side, sign in [('max', 1), ('min', -1)]:
        pose = np.diag([sign, sign, 1., 1.])
        for nx, x in [('min', -.2), ('max', .21)]:
            for nz, z in [('min', -.08), ('max', .079)]:
                target = np.array([x, .17, z]) * sign
                plan['sequence'].append(dict(kind='probe', corner_id=f'x_{nx}_y_{side}_z_{nz}',
                    axis_world=axis.tolist(), carton_pose_world=pose.tolist(), corner_carton_m=target.tolist(),
                    target_world_m=(pose[:3, :3] @ target).tolist(), expects_contact=True))
    probe.validate_wall_targets(plan)
    last = plan['sequence'][-1]
    last['axis_world'] = [-1., 0., 0.]
    with pytest.raises(ValueError, match='common axis'):
        probe.validate_wall_targets(plan)
    last['axis_world'] = axis.tolist()
    last['corner_carton_m'][0] += .001
    last['target_world_m'][0] -= .001
    with pytest.raises(ValueError, match='form a rectangle'):
        probe.validate_wall_targets(plan)


def test_reverse_missing_geometric_coverage(forward):
    problem, entry, _, names, state, curve = forward
    q = curve(.44)
    q[2] += .02
    state.update(zip(names, q, strict=True))
    with pytest.raises(ValueError, match='No certified return interval'):
        probe.probe_return(entry, state, .44, problem=problem)


def test_reverse_not_needed_at_start(forward):
    problem, entry, _, _, state, _ = forward
    assert probe.probe_return(entry, state, 0., problem=problem) is None
