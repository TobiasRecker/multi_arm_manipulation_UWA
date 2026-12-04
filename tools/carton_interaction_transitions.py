"""Generate free-worker joint transfers against a supplied moving scene.

The caller owns the shared scene progress and must independently qualify any
controller interpolant made from the returned candidate knots.
"""
from dataclasses import dataclass
from itertools import product

import numpy as np


@dataclass(frozen=True)
class WorkerTransfer:
    progress: np.ndarray
    positions: np.ndarray
    score: float
    method: str
    checked: int


def _profiles(start, end, reference_at):
    delta = end - start
    offsets = [np.zeros(len(start))]
    directions = np.eye(len(start))
    for magnitude in (0.45, -0.45, 0.85, -0.85):
        offsets.extend(magnitude * directions)
    if len(start) == 6:
        # First move the arm body away from the workpiece, then swing the wrist.
        for lift, elbow in product((-.55, .55), (-.55, .55)):
            offsets.append(np.array([0., lift, elbow, -lift - elbow, 0., 0.]))
    for offset in offsets:
        for begin, finish in ((0., 1.), (0., .75), (.25, 1.), (.13, .88), (0., .58), (.42, 1.)):
            def evaluate(s, offset=offset, begin=begin, finish=finish):
                u = np.clip((s - begin) / (finish - begin), 0., 1.)
                eased = u * u * (3 - 2 * u)
                bend = 16 * u * u * (1 - u) * (1 - u)
                return start + eased * delta + bend * offset

            yield 'direct' if not offset.any() else 'joint_detour', evaluate

    if reference_at is not None:
        adjust_start = start - reference_at(0.)
        adjust_end = end - reference_at(1.)
        for blend in (.22, .4, .62, 1.):
            def evaluate(s, blend=blend):
                before = max(0., 1 - s / blend)
                after = max(0., 1 - (1 - s) / blend)
                return reference_at(s) + before * before * adjust_start + after * after * adjust_end

            yield 'reference_detour', evaluate


def _worker_length(positions):
    return float(np.max(np.abs(np.diff(positions, axis=0)), axis=1).sum())


def _layered_detour(start, end, clear, bounds, reference_at, rng):
    """Connect a small beam of worker states in increasing scene progress."""
    progress = np.linspace(0., 1., 11)
    delta = end - start
    n = len(delta)
    basis = np.eye(n)
    offsets = np.vstack([np.zeros((1, n)), .46 * basis, -.46 * basis,
                         .9 * basis, -.9 * basis, rng.normal(0., .42, size=(12, n))])
    frontier = [(0., [start])]
    for index, s in enumerate(progress[1:], 1):
        if index == len(progress) - 1:
            points = end[None, :]
        else:
            fractions = np.clip(np.array([s, s-.24, s+.24]), 0, 1)
            bases = start[None, :] + fractions[:, None] * delta[None, :]
            if reference_at is not None:
                bases = np.vstack([bases, reference_at(s)])
            points = (bases[:, None, :] + offsets[None, :, :]).reshape(-1, n)
            points = points[np.all((bounds[:, 0] <= points) & (points <= bounds[:, 1]), axis=1)]
        prev_s = progress[index-1]
        eligible = []
        for point in points:
            if not clear(s, point):
                continue
            for cost, route in sorted(frontier, key=lambda x: x[0] + np.max(np.abs(x[1][-1]-point)))[:4]:
                before = route[-1]
                edge = point - before
                step = np.max(np.abs(edge))
                checks = (0.5, 0.25, 0.75) if step > .28 else (0.5,)
                if all(clear(prev_s + u*(s-prev_s), before + u*edge) for u in checks):
                    eligible.append((cost+step, [*route, point]))
                    break
        if not eligible:
            return None
        eligible.sort(key=lambda x: x[0] + np.max(np.abs(end - x[1][-1])))
        frontier = []
        for cost, route in eligible:
            if all(np.max(np.abs(route[-1]-old[-1])) > .12 for _, old in frontier):
                frontier.append((cost, route))
                if len(frontier) == 8:
                    break
    _, route = frontier[0]
    route = np.asarray(route)
    return lambda s: np.array([np.interp(s, progress, column) for column in route.T])


class _SearchBudgetReached(Exception):
    pass


def search_worker_transfer(start_q, end_q, *, check_state, bounds, reference_at=None,
                           seed=17, max_checks=4000, max_candidates=4):
    """Return candidates and search counts for a parametrized moving scene.

    ``check_state(progress, q)`` returns whether the supplied worker state is
    feasible at the given normalized scene progress. ``reference_at`` can
    supply a known worker path to seed searches. ``bounds`` has one row of
    lower and upper limits per joint.
    """
    start, end, bounds = (np.asarray(value, dtype=float) for value in (start_q, end_q, bounds))
    if start.ndim != 1 or not len(start) or end.shape != start.shape or bounds.shape != (len(start), 2):
        raise ValueError('Incompatible transfer endpoint or joint-limit dimensions')
    if not all(np.isfinite(value).all() for value in (start, end, bounds)) or np.any(bounds[:, 0] > bounds[:, 1]):
        raise ValueError('Invalid transfer endpoint or joint limits')
    if max_checks < 2 or max_candidates < 1:
        raise ValueError('Transfer search budget must permit endpoint checks and one candidate')

    memo, attempts, results = {}, 0, []

    def clear(s, q):
        if np.any(q < bounds[:, 0]) or np.any(q > bounds[:, 1]):
            return False
        key = (round(float(s), 12), tuple(np.round(q, 10)))
        if key not in memo:
            if len(memo) >= max_checks:
                raise _SearchBudgetReached
            try:
                memo[key] = bool(check_state(float(s), q))
            except ValueError:
                memo[key] = False
        return memo[key]

    def screen(method, candidate):
        nonlocal attempts
        attempts += 1
        progress = np.linspace(0., 1., 51)
        positions = np.asarray([candidate(s) for s in progress])
        positions[0], positions[-1] = start, end
        if not np.isfinite(positions).all():
            return
        # Interleave the grid so expensive checks can reject broad collisions early.
        indices = sorted(range(len(progress)), key=lambda i: (i % 10 != 0, i % 5 != 0, i))
        if all(clear(progress[i], positions[i]) for i in indices):
            score = _worker_length(positions)
            if all(np.max(np.abs(old.positions - positions)) > .04 for old in results):
                results.append(WorkerTransfer(progress, positions, score, method, len(indices)))

    exhausted = False
    endpoint_clear = clear(0., start) and clear(1., end)
    if endpoint_clear:
        try:
            for method, candidate in _profiles(start, end, reference_at):
                screen(method, candidate)
                if len(results) >= max_candidates:
                    break
            if len(results) < max_candidates:
                layered = _layered_detour(start, end, clear, bounds, reference_at, np.random.default_rng(seed))
                if layered is not None:
                    screen('layered_detour', layered)
        except _SearchBudgetReached:
            exhausted = True

    return sorted(results, key=lambda item: item.score), dict(
        attempted=attempts, geometry_checks=len(memo), rejected_states=sum(not ok for ok in memo.values()),
        exhausted=exhausted, endpoint_clear=endpoint_clear,
    )


def qualify_recorded_worker_transfer(teacher, phase, candidate, *, envelope):
    """Replace only the worker curve, retime the shared phase, and audit it."""
    from scipy.interpolate import make_interp_spline

    from carton_drawing_limits import drawing_limits
    from plan_carton_drawing_1to1 import (
        ROBOT_IDS,
        WORKER,
        _retime_controller_phase_uniform,
        audit_controller_samples,
        joint_names,
        phase_controller_arrays,
    )

    worker_names = joint_names(WORKER)
    all_names = [name for arm in ROBOT_IDS for name in joint_names(arm)]
    times, _ = phase_controller_arrays(phase, worker_names)
    duration = times[-1]
    q0, q1 = candidate.positions[0], candidate.positions[-1]
    zero = np.zeros(len(worker_names))
    at_rest = [(1, zero), (2, zero)]
    worker = make_interp_spline(candidate.progress, candidate.positions, k=5,
                                bc_type=(at_rest, at_rest))
    progress = times / duration
    values = np.stack([worker(progress, k) / duration**k for k in (0, 1, 2)], axis=1)
    values[0], values[-1] = [q0, zero, zero], [q1, zero, zero]

    start = dict(phase['start'], **dict(zip(worker_names, q0)))
    end = dict(phase['end'], **dict(zip(worker_names, q1)))
    points = [dict(time=float(t), positions=q.tolist(), velocities=v.tolist(), accelerations=a.tolist())
              for t, (q, v, a) in zip(times, values)]
    trajectories = dict(phase['trajectories'], **{WORKER: dict(phase['trajectories'][WORKER], points=points)})
    source = dict(phase, start=start, end=end, trajectories=trajectories)
    record, samples = _retime_controller_phase_uniform(
        source, all_names, start, drawing_limits(teacher.speed_percent), envelope, retime=True,
    )
    record.update(audit_controller_samples(teacher, phase['id'], start, all_names, samples))
    return record
