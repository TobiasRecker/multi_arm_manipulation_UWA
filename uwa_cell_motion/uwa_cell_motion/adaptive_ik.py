"""Offline prediction and correction on one continuous joint branch."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class AdaptiveIKSamples:
    progress: np.ndarray
    joints: np.ndarray
    ik_calls: int
    rejected_steps: int


def sample_adaptive_ik(
    start,
    solve,
    predict_tangent,
    accepts_interpolation,
    *,
    target_joint_step_rad=.035,
    max_joint_step_rad=.05,
    max_progress_step=.125,
    min_progress_step=1e-4,
):
    """Sample a smooth phase over shared progress [0, 1].

    `solve(progress, seed)` must solve all active joints on the seeded branch.
    `predict_tangent(progress, joints)` returns dq/ds. An ill-conditioned
    tangent can be reported as None. `accepts_interpolation` receives both
    interval ends and estimates task error between accepted IK solutions.
    Call separately at each task corner or change in constraints. Preserve
    the returned nonuniform progress when building the controller path and
    qualify that path independently.
    """
    settings = [target_joint_step_rad, max_joint_step_rad, max_progress_step, min_progress_step]
    if (not np.all(np.isfinite(settings))
            or not 0 < target_joint_step_rad <= max_joint_step_rad
            or not 0 < min_progress_step <= max_progress_step <= 1):
        raise ValueError('Invalid adaptive IK step limits')
    q = np.array(start, dtype=float, copy=True)
    if q.ndim != 1 or not q.size or not np.all(np.isfinite(q)):
        raise ValueError('Adaptive IK needs a finite vector of starting joints')
    progress = [0.]
    joints = [q]
    calls = rejected = 0
    previous_step = max_progress_step

    while progress[-1] < 1.:
        position = progress[-1]
        tangent = predict_tangent(position, q)
        if tangent is None:
            predicted = max(min_progress_step, previous_step * .5)
        else:
            tangent = np.asarray(tangent, dtype=float)
            if tangent.shape != q.shape or not np.all(np.isfinite(tangent)):
                raise ValueError('Adaptive IK returned an invalid joint tangent')
            largest = float(np.max(np.abs(tangent)))
            predicted = target_joint_step_rad / max(largest, np.finfo(float).eps)
        step = min(max_progress_step, previous_step * 1.25, max(min_progress_step, predicted))
        last_error = None
        while True:
            next_position = min(1., position + step)
            calls += 1
            try:
                candidate = solve(next_position, q.copy())
            except ValueError as error:
                last_error = error
            else:
                candidate = np.array(candidate, dtype=float, copy=True)
                if candidate.shape != q.shape or not np.all(np.isfinite(candidate)):
                    raise ValueError('Adaptive IK returned invalid joint positions')
                if (np.max(np.abs(candidate - q)) <= max_joint_step_rad
                        and accepts_interpolation(position, q, next_position, candidate)):
                    break
                last_error = None
            rejected += 1
            if next_position - position <= min_progress_step * (1 + 1e-9):
                raise ValueError(f'Adaptive IK could not resolve progress {position:.6f}') from last_error
            step = max(min_progress_step, step * .5)

        previous_step = next_position - position
        q = candidate
        progress.append(next_position)
        joints.append(q)

    return AdaptiveIKSamples(np.asarray(progress), np.asarray(joints), calls, rejected)
