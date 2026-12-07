"""Shared three-arm trajectory and equilibrium commands for the contact-free carton pilot."""

import numpy as np
from scipy.interpolate import BPoly, CubicHermiteSpline
from scipy.spatial.transform import Rotation

from match_cooperative_handling.rigid_object import rigid
from uwa_cell_motion.common import joint_names
try:
    from object_following import grasp_target, mean_pose, pose_twist
except ModuleNotFoundError:
    from uwa_cell_motion.object_following import grasp_target, mean_pose, pose_twist

WORKER = 'left_rear'
HOLDERS = ('right_front', 'right_rear')
ARMS = (WORKER, *HOLDERS)
LIMITS = dict(max_linear_velocity=.03, max_angular_velocity=.10, max_joint_velocity=.1,
              max_joint_acceleration=.2, max_joint_jerk=.5)
PILOT_WORKER_POSE_GAIN = [1.25, 1.25, 1.25, .8, .8, .8]
HOLDER_CLOSURE_OFFSET_GAIN = 1.
# Task planning clearance from forearm segment to flange centre. The
# measured C403A0 posture had 125.4 mm in this calibrated proxy.
PILOT_FOREARM_FLANGE_MIN_M = .135


def pilot_command_limits(joint_limit, tcp_limit, *, full_grasp=False):
    if full_grasp:
        scale = min(joint_limit / LIMITS['max_joint_velocity'], 1.5)
        return dict(LIMITS, max_joint_velocity=min(joint_limit, .15),
                    max_linear_velocity=min(tcp_limit, LIMITS['max_linear_velocity'] * scale),
                    max_angular_velocity=LIMITS['max_angular_velocity'] * scale)
    return dict(LIMITS, max_joint_velocity=min(joint_limit, LIMITS['max_joint_velocity']),
                max_linear_velocity=min(tcp_limit, LIMITS['max_linear_velocity']))


def pilot_controller_parameters(arm, limits):
    """Contact-free pilot profile. Force compliance is commissioned separately for contact."""
    return dict(inverse_mode='jparse', use_ft_sensor=False, require_wrench=False,
                admittance=[0.] * 6, wrench_twist_gain=[0.] * 6,
                pose_error_gain=PILOT_WORKER_POSE_GAIN if arm == WORKER else [.5] * 3 + [.4] * 3,
                immediate_zero_on_zero_command=False, reset_equilibrium_on_zero_command=True,
                command_timeout=.12, enable_collision_avoidance=False, **limits)


def array(value, shape, label):
    result = np.asarray(value, float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f'{label} must be finite with shape {shape}')
    return result


class Reference:
    def __init__(self, raw):
        self.times = np.asarray(raw['times_s'], float)
        if (self.times.ndim != 1 or len(self.times) < 3 or not np.isfinite(self.times).all()
                or self.times[0] != 0. or np.any(np.diff(self.times) <= 0.)):
            raise ValueError('Carton reference requires increasing times from zero')
        if self.times[-1] > 840.:
            raise ValueError('Mock reference exceeds the two-replay Library time budget')
        count = len(self.times)
        self.initial = {arm: array(raw['initial_joints_rad'][arm], (6,), arm) for arm in ARMS}
        self.positions = {
            arm: array(raw['right_joints_rad'][arm], (count, 6), arm + ' positions') for arm in HOLDERS}
        self.velocities = {
            arm: array(raw['right_velocity_rad_s'][arm], (count, 6), arm + ' velocities') for arm in HOLDERS}
        self.accelerations = {
            arm: array(raw['right_acceleration_rad_s2'][arm], (count, 6), arm + ' accelerations')
            for arm in HOLDERS}
        self.interpolation = BPoly.from_derivatives(self.times, np.stack([
            np.concatenate([values[arm] for arm in HOLDERS], axis=1)
            for values in (self.positions, self.velocities, self.accelerations)], axis=1))
        self.velocity = self.interpolation.derivative()
        self.offsets = {arm: rigid(raw['object_from_tcp'][arm]) for arm in ARMS}
        self.from_tcp = {arm: np.linalg.inv(self.offsets[arm]) for arm in HOLDERS}
        self.bases = {arm: rigid(raw['world_from_base'][arm]) for arm in ARMS}
        self.worker_base = np.linalg.inv(self.bases[WORKER])
        self.axis = array(raw['left_approach_axis_tcp'], (3,), 'tool-axis')
        if not np.isclose(np.linalg.norm(self.axis), 1.):
            raise ValueError('The approach axis needs unit norm')
        distances = array(raw['left_offset_m'], (count,), 'axial offsets')
        rates = array(raw['left_offset_rate_m_s'], (count,), 'axial rates')
        self.distance = CubicHermiteSpline(self.times, distances, rates)
        if any(not np.allclose(self.positions[arm][0], self.initial[arm], atol=1e-9, rtol=0)
               for arm in HOLDERS):
            raise ValueError('Holder trajectories do not begin at the reference initialization')

    def holder_state(self, phase):
        positions = self.interpolation(np.clip(phase, 0., self.times[-1]))
        return dict(zip((name for arm in HOLDERS for name in joint_names(arm)), positions))


def limited(vector, norm):
    return vector * min(1., norm / max(np.linalg.norm(vector), 1e-12))


def pose_message(msg):
    value = msg.pose
    result = np.eye(4)
    result[:3, 3] = (value.position.x, value.position.y, value.position.z)
    q = value.orientation
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    return result


def object_poses(reference, chains, state):
    return [reference.bases[arm] @ chains[arm].forward(state) @ reference.from_tcp[arm] for arm in HOLDERS]


def equilibrium_command(equilibrium, target, feed, limits):
    translation = target[:3, 3] - equilibrium[:3, 3]
    rotation = Rotation.from_matrix(target[:3, :3] @ equilibrium[:3, :3].T).as_rotvec()
    return np.r_[limited(feed[:3] + 2. * translation, limits['max_linear_velocity']),
                 limited(feed[3:] + 2. * rotation, limits['max_angular_velocity'])]


def cartesian_targets(reference, chains, phase, earlier, latest):
    """Return base-frame equilibrium targets and feedforward for one synchronized update."""
    phase = float(np.clip(phase, 0., reference.times[-1]))
    a, b = max(0., phase - .002), min(reference.times[-1], phase + .002)
    before, planned, after = (reference.holder_state(t) for t in (a, phase, b))
    pair = object_poses(reference, chains, latest[1])
    current = mean_pose(pair)
    targets = {}
    for arm in HOLDERS:
        forward = chains[arm].forward
        target = forward(planned)
        feed = pose_twist(forward(before), forward(after), b - a)
        common = np.linalg.inv(reference.bases[arm]) @ current @ reference.offsets[arm]
        measured = forward(latest[1])
        rotation = Rotation.from_matrix(common[:3, :3] @ measured[:3, :3].T).as_rotvec()
        # Apply the holders' relative correction to their equilibrium poses.
        target[:3, 3] += HOLDER_CLOSURE_OFFSET_GAIN * (common[:3, 3] - measured[:3, 3])
        target[:3, :3] = Rotation.from_rotvec(HOLDER_CLOSURE_OFFSET_GAIN * rotation).as_matrix() @ target[:3, :3]
        targets[arm] = (target, feed)
    prior = mean_pose(object_poses(reference, chains, earlier[1]))
    twist = pose_twist(prior, current, latest[0] - earlier[0])
    target, feed = grasp_target(current, reference.offsets[WORKER], reference.axis,
                                float(reference.distance(phase)), 0., twist)
    basis = reference.worker_base[:3, :3]
    targets[WORKER] = (reference.worker_base @ target, np.r_[basis @ feed[:3], basis @ feed[3:]])
    return targets, pair, target


def projected_tcp_standoff(reference, phase, target, measured):
    axis_world = target[:3, :3] @ reference.axis
    return float(reference.distance(phase)) + float((target[:3, 3] - measured[:3, 3]) @ axis_world)
