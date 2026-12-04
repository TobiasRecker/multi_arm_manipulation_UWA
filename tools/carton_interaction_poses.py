"""Object-relative pose candidates for an offline measured carton comparison."""

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import make_interp_spline
from scipy.spatial.transform import Rotation

from plan_carton_drawing_1to1 import (
    HOLDERS, WORKER, _phase_holders_stationary, expand_periodic_branches, joint_names,
)
from uwa_cell_motion.carton_paths import solve_near


@dataclass(frozen=True)
class PoseAdjustment:
    """Translate the object centre in world; rotate about that centre locally."""

    translation_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation_vector_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self):
        for name in ('translation_m', 'rotation_vector_rad'):
            vector = np.asarray(getattr(self, name), dtype=float)
            if vector.shape != (3,) or not np.all(np.isfinite(vector)):
                raise ValueError('Object pose adjustments require finite translation and rotation vectors')
            object.__setattr__(self, name, tuple(float(value) for value in vector))

    @property
    def is_identity(self):
        return not any(self.translation_m) and not any(self.rotation_vector_rad)

    def apply(self, pose):
        moved = pose.copy()
        moved[:3, 3] += self.translation_m
        moved[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(self.rotation_vector_rad).as_matrix()
        return moved

    def interpolate(self, other, progress):
        translation = (1 - progress) * np.asarray(self.translation_m) + progress * np.asarray(other.translation_m)
        rot = (1 - progress) * np.asarray(self.rotation_vector_rad) + progress * np.asarray(other.rotation_vector_rad)
        return PoseAdjustment(tuple(translation), tuple(rot))


@dataclass(frozen=True)
class PoseCandidate:
    adjustment: PoseAdjustment
    state: dict
    sigma_min: float
    neighbor_gap_m: float
    transition_rate_lower_bound_s: float | None = None


def pose_adjustments(*, translation_m=0.03, rotation_rad=np.deg2rad(5.0)):
    """Explore each signed translation and tilt around an archived workpiece pose."""
    if not np.isfinite(translation_m) or not np.isfinite(rotation_rad) or min(translation_m, rotation_rad) < 0:
        raise ValueError('Pose search step sizes must be finite and nonnegative')
    steps = [sign * axis for axis in np.eye(3) for sign in (1.0, -1.0)]
    return [PoseAdjustment(),
            *(PoseAdjustment(tuple(translation_m * step)) for step in steps if translation_m),
            *(PoseAdjustment(rotation_vector_rad=tuple(rotation_rad * step)) for step in steps if rotation_rad)]


class WorkerKinematics:
    """Local inverse continuation for the calibrated worker chain at tool0."""

    def __init__(self, teacher):
        self.names = tuple(joint_names(WORKER))
        self.chain = teacher.problem.chains[WORKER]
        self.bounds = np.asarray([teacher.collision.bounds[name] for name in self.names])
        self.indices = {name: index for index, name in enumerate(self.names)}

    def forward(self, q):
        transform = np.eye(4)
        origin = np.empty((len(self.names), 3))
        axis_world = np.empty_like(origin)
        for name, kind, fixed, axis in self.chain.joints:
            transform = transform @ fixed
            if kind in ('revolute', 'continuous'):
                index = self.indices[name]
                origin[index] = transform[:3, 3]
                axis_world[index] = transform[:3, :3] @ axis
                transform[:3, :3] = transform[:3, :3] @ Rotation.from_rotvec(axis * q[index]).as_matrix()
        return transform, np.vstack((np.cross(axis_world, transform[:3, 3] - origin).T, axis_world.T))

    def error(self, q, target):
        tool, jacobian = self.forward(q)
        angular = Rotation.from_matrix(target[:3, :3] @ tool[:3, :3].T).as_rotvec()
        return np.r_[target[:3, 3] - tool[:3, 3], angular], jacobian

    def solve(self, target, seed, *, max_change=0.5):
        seed = np.asarray(seed, dtype=float)
        if seed.shape != (len(self.names),) or not np.all(np.isfinite(seed)):
            raise ValueError('Worker IK seed must have one finite position per joint')
        q = seed.copy()
        for _ in range(30):
            if np.any(q < self.bounds[:, 0]) or np.any(q > self.bounds[:, 1]):
                raise ValueError('Worker IK exceeds a calibrated joint bound')
            error, jacobian = self.error(q, target)
            if np.max(np.abs(error)) < 1e-9:
                if np.max(np.abs(q - seed)) > max_change:
                    raise ValueError('Worker IK leaves the local continuation')
                return q
            try:
                delta = np.linalg.solve(jacobian, error)
            except np.linalg.LinAlgError as exc:
                raise ValueError('Worker IK Jacobian is singular') from exc
            q += delta * min(1.0, 0.15 / max(np.max(np.abs(delta)), 1e-12))
        raise ValueError('Worker IK failed to follow the object-relative target')


def _archived_object_pose(teacher, state):
    primary_holder = HOLDERS[0]
    return teacher.problem.chains[primary_holder].forward(state) @ np.linalg.inv(teacher.offsets[primary_holder])


def _scaled_sigma(jacobian):
    scale = np.array([1.0, 1.0, 1.0, 0.5, 0.5, 0.5])
    return float(np.linalg.svd(scale[:, None] * jacobian, compute_uv=False)[-1])


def _reference_worker_seeds(teacher, worker, state, guesses, adjacent):
    """Discover distinct IK branches once and use nearby valid windings as continuation seeds."""
    target = worker.chain.forward(state)
    reference = np.asarray([state[name] for name in worker.names])
    rng = np.random.default_rng(42)
    branches = [reference]
    for seed in (*guesses, *rng.uniform(-3.0, 3.0, (24, len(reference)))):
        try:
            try:
                position = worker.solve(target, seed)
            except ValueError:
                candidate = solve_near(teacher.problem, WORKER, state, target, seed)
                position = worker.solve(target, candidate)
        except ValueError:
            continue
        if not any(np.max(np.abs((position - previous + np.pi) % (2 * np.pi) - np.pi)) < 1e-6
                   for previous in branches):
            branches.append(position)
    anchors = [reference, *adjacent]
    if adjacent:
        anchors.append(np.mean(adjacent, axis=0))
    seeds = []
    for branch in branches:
        # The closest winding at each junction may differ from that of the archived pose.
        for anchor in anchors:
            for seed in expand_periodic_branches(branch, anchor, worker.bounds)[:2]:
                if not any(np.max(np.abs(seed - previous)) < 1e-7 for previous in seeds):
                    seeds.append(seed)
    return seeds


def screen_pose_candidates(case, phase_id, worker_seeds, adjustments=None, *, limit=12, adjacent_states=(),
                           diagnostics=None):
    """Check single standoff states; callers qualify complete paths independently."""
    if limit < 1:
        raise ValueError('Pose search shortlist must contain at least one slot')
    teacher = case.teacher
    worker = WorkerKinematics(teacher)
    phase_state = case.phases[phase_id]['start']
    recorded_pose = _archived_object_pose(teacher, phase_state)
    relative = np.linalg.solve(recorded_pose, worker.chain.forward(phase_state))
    adjustment_set = pose_adjustments() if adjustments is None else adjustments
    joint_limit = float(case.proof['limits']['joint_rad_s'])
    candidate_list = []

    def reject(adjustment, stage, error):
        if diagnostics is not None:
            diagnostics.append(dict(adjustment=adjustment, stage=stage, reason=str(error)))

    adjacent_states = tuple(adjacent_states)
    seeds = _reference_worker_seeds(teacher, worker, phase_state, tuple(worker_seeds),
                                    [np.array([state[name] for name in worker.names]) for state in adjacent_states])
    adjacent = [np.array([state[name] for name in case.names]) for state in adjacent_states]
    for adjustment in adjustment_set:
        pose = adjustment.apply(recorded_pose)
        try:
            held_state = dict(phase_state) if adjustment.is_identity else teacher.solve(pose, phase_state)
        except ValueError as error:
            reject(adjustment, 'held_pose', error)
            continue
        target = pose @ relative
        holder_sigma = min(_scaled_sigma(teacher.arm_kinematics(arm, held_state)[1]) for arm in HOLDERS)
        solved = []
        for seed in seeds:
            try:
                q = worker.solve(target, seed)
                if any(np.max(np.abs(q - solution)) < 1e-7 for solution in solved):
                    continue
                solved.append(q)
                state = dict(held_state, **dict(zip(worker.names, q, strict=True)))
                audit = case.audit(phase_id, [state])
            except ValueError as error:
                reject(adjustment, 'worker_pose', error)
                continue
            sigma = min(holder_sigma, _scaled_sigma(worker.forward(q)[1]))
            q_state = np.array([state[name] for name in case.names])
            bound = sum(float(np.max(np.abs(q_state - other))) for other in adjacent) / joint_limit if adjacent else None
            candidate_list.append(PoseCandidate(adjustment, state, sigma, audit['minimum_neighbor_gap_m'], bound))

    ranked = sorted(candidate_list, key=lambda candidate: (candidate.transition_rate_lower_bound_s or 0.0,
                                                            -candidate.sigma_min, -candidate.neighbor_gap_m))
    by_pose = {}
    for candidate in ranked:
        by_pose.setdefault(candidate.adjustment, []).append(candidate)
    shortlist = [candidates[0] for candidates in by_pose.values()]
    shortlist.extend(candidate for candidate in ranked if candidate is not by_pose[candidate.adjustment][0])
    return shortlist[:limit]


def _arc_parameters(times, spline, count):
    """Follow the archived geometric interpolant without inheriting its easing."""
    dense_times = np.linspace(times[0], times[-1], max(129, 4 * count))
    q = spline(dense_times)
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    if arc[-1] < 1e-10:
        return np.linspace(times[0], times[-1], count)
    unique, keep = np.unique(arc, return_index=True)
    samples = np.interp(np.linspace(0, arc[-1], count), unique, dense_times[keep])
    samples[-1] = times[-1]
    return samples


def retarget_stationary_phases(case, phase_ids, adjustment, start_state, *, tool_target=None):
    """Trace each archived object-relative tool path on the supplied worker branch."""
    phase_ids = tuple(phase_ids)
    if not phase_ids:
        raise ValueError('Stationary retargeting requires at least one phase')
    teacher = case.teacher
    worker = WorkerKinematics(teacher)
    archived_pose = _archived_object_pose(teacher, case.phases[phase_ids[0]]['start'])
    pose = adjustment.apply(archived_pose)
    actual_pose = _archived_object_pose(teacher, start_state)
    if not np.allclose(pose, actual_pose, atol=1e-7, rtol=0.0):
        raise ValueError('Stationary start state does not match requested carton pose')
    world_from_archived = pose @ np.linalg.inv(archived_pose)

    def target_pose(reference):
        moved = world_from_archived @ reference
        return moved if tool_target is None else tool_target(moved)

    displaced_phases = {}
    state = dict(start_state)
    q = np.array([state[name] for name in worker.names])
    start_pose = worker.chain.forward(case.phases[phase_ids[0]]['start'])
    error, _ = worker.error(q, target_pose(start_pose))
    if np.max(np.abs(error)) > 1e-7:
        raise ValueError('Worker start state does not match the first archived tool target')

    for phase_id in phase_ids:
        source = case.phases[phase_id]
        if (not _phase_holders_stationary(source) or not np.allclose(
                _archived_object_pose(teacher, source['start']), archived_pose, atol=1e-7, rtol=0.0)):
            raise ValueError(f'{phase_id}: requires stationary holders in the reference')
        times, spline = case.spline(phase_id, worker.names)
        count = 65 if phase_id in {'draw_y_max', 'draw_y_min', 'draw_bottom_circle'} else 33
        rows = [state]
        for reference_q in spline(_arc_parameters(times, spline, count))[1:]:
            target = target_pose(worker.forward(reference_q)[0])
            try:
                q = worker.solve(target, q, max_change=0.25)
            except ValueError as error:
                raise ValueError(f'{phase_id}: {error}') from error
            state = dict(state, **dict(zip(worker.names, q, strict=True)))
            rows.append(state)
        displaced_phases[phase_id] = rows, np.linspace(0.0, 1.0, count)
    return displaced_phases


def retarget_holder_transition(case, phase_id, start_adjustment, end_adjustment, start_state, end_state, progress):
    """Reseed the two holder arms together along a smoothly offset archived object path."""
    progress = np.asarray(progress, dtype=float)
    if (progress.ndim != 1 or len(progress) < 2 or not np.all(np.isfinite(progress))
            or progress[0] != 0.0 or progress[-1] != 1.0 or np.any(np.diff(progress) <= 0)):
        raise ValueError('Transition grid must increase from zero to one')
    teacher = case.teacher
    holder_names = [name for arm in HOLDERS for name in joint_names(arm)]
    times, spline = case.spline(phase_id, holder_names)
    phase = case.phases[phase_id]
    desired_start = start_adjustment.apply(_archived_object_pose(teacher, phase['start']))
    if not np.allclose(desired_start, _archived_object_pose(teacher, start_state), atol=1e-7, rtol=0.0):
        raise ValueError(f'{phase_id}: transition start state does not match the prescribed holder correction')
    rows = [dict(start_state)]
    prev = rows[-1]
    for u, positions in zip(progress[1:], spline(times[0] + progress[1:] * (times[-1] - times[0])), strict=True):
        archived = dict(zip(holder_names, positions, strict=True))
        if start_adjustment.is_identity and end_adjustment.is_identity:
            moved = dict(prev, **archived)
        else:
            blend = u**3 * (10 - 15 * u + 6 * u**2)
            adjustment = start_adjustment.interpolate(end_adjustment, blend)
            target = adjustment.apply(_archived_object_pose(teacher, archived))
            moved = teacher.solve(target, prev)
        rows.append(moved)
        prev = moved
    if max(abs(end_state[name] - prev[name]) for name in holder_names) > 1e-6:
        raise ValueError(f'{phase_id}: retargeted transition misses the required holder end state')
    rows[-1] = dict(end_state)
    return rows


def _resting_curve(knots, positions):
    zero = np.zeros(positions.shape[1])
    rest = [(1, zero), (2, zero)]
    return make_interp_spline(knots, positions, k=5, bc_type=(rest, rest))


def retarget_holder_curve(case, phase_id, start_adjustment, end_adjustment, start_state, end_state, *, knot_count=129):
    """Return both holder curves on the same normalized archived phase clock."""
    progress = np.linspace(0.0, 1.0, knot_count)
    states = retarget_holder_transition(
        case, phase_id, start_adjustment, end_adjustment, start_state, end_state, progress,
    )
    positions = np.array([[state[name] for name in case.holder_names] for state in states])
    return _resting_curve(progress, positions)


def qualify_shifted_worker_transfer(case, phase_id, holder_curve, candidate, start_state, end_state):
    """Retain the exact holder and worker spline pieces under a common retiming."""
    from plan_carton_drawing_1to1 import ROBOT_IDS, _retime_controller_phase_uniform, audit_controller_samples

    worker_curve = _resting_curve(candidate.progress, candidate.positions)
    # At every break of either curve, provide position, velocity and acceleration.
    # Between breaks those data reconstruct both degree-five polynomial pieces.
    progress = np.unique(np.r_[holder_curve.t, worker_curve.t])
    archived_duration = case.phases[phase_id]['duration_s']
    times = progress * archived_duration
    phase = dict(id=phase_id, duration_s=archived_duration, start=start_state, end=end_state, trajectories={})
    holder_cols = {name: index for index, name in enumerate(case.holder_names)}
    for arm in ROBOT_IDS:
        names = joint_names(arm)
        if arm in HOLDERS:
            cols = [holder_cols[name] for name in names]
            data = np.stack([holder_curve(progress, derivative)[:, cols] / archived_duration**derivative
                             for derivative in range(3)], axis=1)
        elif arm == WORKER:
            data = np.stack([worker_curve(progress, derivative) / archived_duration**derivative
                             for derivative in range(3)], axis=1)
        else:
            data = np.zeros((len(times), 3, len(names)))
            data[:, 0] = [start_state[name] for name in names]
        boundaries = np.array([[state[name] for name in names] for state in (start_state, end_state)])
        if not np.allclose(data[[0, -1], 0], boundaries, atol=1e-7, rtol=0.0):
            raise ValueError(f'{phase_id}: combined spline does not meet a required arm boundary')
        data[[0, -1], 0] = boundaries
        data[[0, -1], 1:] = 0.0
        phase['trajectories'][arm] = dict(
            joint_names=names, duration_s=archived_duration,
            points=[dict(time=float(t), positions=q.tolist(), velocities=v.tolist(), accelerations=a.tolist())
                    for t, (q, v, a) in zip(times, data, strict=True)],
        )
    record, samples = _retime_controller_phase_uniform(
        phase, case.names, start_state, case.limits, case.envelope, retime=True,
    )
    record.update(audit_controller_samples(case.teacher, phase_id, record['start'], case.names, samples))
    return record
