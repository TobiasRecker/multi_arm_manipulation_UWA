#!/usr/bin/env python3
"""Compare joint-branch sampling on archived, object-relative carton motion."""

import argparse
from copy import copy
from pathlib import Path
import time

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

from plan_carton_drawing_1to1 import HOLDERS, PEN_LENGTH_M, WORKER, joint_names, write_json
from uwa_cell_motion.adaptive_ik import AdaptiveIKSamples, sample_adaptive_ik
from uwa_cell_motion.carton_paths import solve_near


TRANSFERS = ('present_z_min', 'present_y_min', 'return_from_y_min', 'return_box')
CIRCLES = ('draw_y_max', 'draw_bottom_circle', 'draw_y_min')
HOUSE_EDGES = tuple(f'draw_z_min_edge_{index}' for index in range(1, 9))
MIDPOINT_POSITION_M = .000035
MIDPOINT_ANGLE_RAD = .00025
MIDPOINT_FREE_WORKER_RAD = .004


class RecordedPhase:
    """Continue the recorded task at the recorded grasp and arm branches."""

    def __init__(self, case, pid):
        self.phase = case.phases[pid]
        self.names = case.names
        self.times, self.spline = case.spline(pid)
        self.rate = self.spline.derivative()
        source_times = np.linspace(self.times[0], self.times[-1], 4097)
        distances = np.linalg.norm(np.diff(self.spline(source_times), axis=0), axis=1)
        arc = np.r_[0., np.cumsum(distances)]
        # Both methods sample the same geometric progress. Remove the old
        # controller's time law before solving and retiming the new path.
        use = np.r_[True, np.diff(arc) > 1e-13]
        if np.count_nonzero(use) < 2:
            raise ValueError(f'{pid}: the archived phase has no geometric progress')
        self.source_time = PchipInterpolator(arc[use] / arc[use][-1], source_times[use])
        self.source_time_rate = self.source_time.derivative()
        self.teacher = copy(case.teacher)
        self.teacher.tcp_offsets = dict(self.teacher.tcp_offsets, **{WORKER: np.eye(4)})
        self.chains = self.teacher.problem.chains
        self.active = HOLDERS if pid in TRANSFERS else (WORKER,)
        self.columns = {arm: [self.names.index(joint) for joint in joint_names(arm)]
                        for arm in (*HOLDERS, WORKER)}
        self.grasp_inverse = np.linalg.inv(case.teacher.offsets[HOLDERS[0]])
        self.start = np.array([self.phase['start'][joint] for joint in self.names])

    def as_state(self, joints):
        return dict(self.phase['start'], **dict(zip(self.names, joints, strict=True)))

    def reference(self, progress):
        if progress == 1.:
            return self.spline(self.times[-1])
        return self.spline(self.source_time(progress))

    def targets(self, reference_state):
        if self.active == HOLDERS:
            center = self.chains[HOLDERS[0]].forward(reference_state) @ self.grasp_inverse
            return tuple(center @ self.teacher.offsets[arm] for arm in self.active)
        return (self.chains[WORKER].forward(reference_state),)

    def solve(self, progress, seed):
        reference = self.as_state(self.reference(progress))
        state = self.as_state(seed)
        if self.active == HOLDERS:
            center = self.chains[HOLDERS[0]].forward(reference) @ self.grasp_inverse
            system = self.teacher.solve(center, state)
            names = (*joint_names(HOLDERS[0]), *joint_names(HOLDERS[1]))
            reference.update({joint: system[joint] for joint in names})
        else:
            target, = self.targets(reference)
            cols = self.columns[WORKER]
            q = solve_near(self.teacher.problem, WORKER, state, target, seed[cols])
            reference.update(zip(joint_names(WORKER), q, strict=True))
        return np.array([reference[joint] for joint in self.names])

    def tangent(self, progress, joints):
        t = self.source_time(progress)
        reference_state = self.as_state(self.spline(t))
        current_state = self.as_state(joints)
        tangent = self.rate(t) * self.source_time_rate(progress)
        source_arm = self.active[0]
        source_pose, source_jacobian = self.teacher.arm_kinematics(source_arm, reference_state)
        twist = source_jacobian @ tangent[self.columns[source_arm]]
        for arm, target in zip(self.active, self.targets(reference_state), strict=True):
            _, jacobian = self.teacher.arm_kinematics(arm, current_state)
            target_twist = twist.copy()
            target_twist[:3] += np.cross(twist[3:], target[:3, 3] - source_pose[:3, 3])
            try:
                tangent[self.columns[arm]] = np.linalg.solve(jacobian, target_twist)
            except np.linalg.LinAlgError:
                return None
        return tangent if np.all(np.isfinite(tangent)) else None

    def interpolation_errors(self, progress, joints):
        reference = self.reference(progress)
        state = self.as_state(joints)
        linear = angular = 0.
        for arm, target in zip(self.active, self.targets(self.as_state(reference)), strict=True):
            actual = self.chains[arm].forward(state)
            position_error = actual[:3, 3] - target[:3, 3]
            if arm == WORKER:
                position_error += PEN_LENGTH_M * (actual[:3, 2] - target[:3, 2])
            linear = max(linear, float(np.linalg.norm(position_error)))
            orientation = Rotation.from_matrix(actual[:3, :3] @ target[:3, :3].T)
            angular = max(angular, float(orientation.magnitude()))
        free_worker = (float(np.max(np.abs((joints - reference)[self.columns[WORKER]])))
                       if self.active == HOLDERS else 0.)
        return linear, angular, free_worker

    def accepts_interpolation(self, left_s, left_joints, right_s, right_joints):
        errors = self.interpolation_errors((left_s + right_s) / 2, (left_joints + right_joints) / 2)
        limits = (MIDPOINT_POSITION_M, MIDPOINT_ANGLE_RAD, MIDPOINT_FREE_WORKER_RAD)
        return all(error <= limit for error, limit in zip(errors, limits, strict=True))


def fixed_samples(phase, count):
    """Baseline uniform progress using the same candidate, corrector and start."""
    progress = np.linspace(0., 1., count)
    joints = [phase.start]
    for position in progress[1:]:
        joints.append(phase.solve(position, joints[-1]))
    return AdaptiveIKSamples(progress, np.asarray(joints), count - 1, 0)


def compare_phase(case, pid, generation_only):
    begun = time.perf_counter()
    phase = RecordedPhase(case, pid)
    shared_prep_wall_s = time.perf_counter() - begun
    count = 161 if pid in TRANSFERS else 129 if pid in CIRCLES else 33
    methods = (
        ('fixed', lambda: fixed_samples(phase, count)),
        ('adaptive', lambda: sample_adaptive_ik(phase.start, phase.solve, phase.tangent,
                                               phase.accepts_interpolation)),
    )
    results = {}
    for name, sample in methods:
        begun = time.perf_counter()
        try:
            samples = sample()
        except ValueError as error:
            results[name] = dict(generation_passed=False, generation_error=str(error))
            continue
        generation_seconds = time.perf_counter() - begun
        end = np.array([phase.phase['end'][joint] for joint in phase.names])
        progress = np.linspace(0., 1., 513)
        interpolated = np.stack([np.interp(progress, samples.progress, column)
                                 for column in samples.joints.T], axis=1)
        linear, angular, free_worker = np.max([phase.interpolation_errors(s, row)
                                              for s, row in zip(progress, interpolated, strict=True)], axis=0)
        result = results[name] = dict(
            generation_passed=True, generation_wall_s=generation_seconds,
            ik_knot_requests=samples.ik_calls,
            rejected_steps=samples.rejected_steps,
            knot_count=len(samples.progress), endpoint_joint_error_rad=float(np.max(np.abs(samples.joints[-1] - end))),
            linear_preview_max_position_error_m=float(linear),
            linear_preview_max_angle_error_rad=float(angular),
            linear_preview_max_free_worker_joint_error_rad=float(free_worker),
        )
        if generation_only:
            continue
        if result['endpoint_joint_error_rad'] > 1e-5:
            result.update(qualification_passed=False, qualification_error='Recorded phase endpoint mismatch')
            continue
        begun = time.perf_counter()
        try:
            proof = case.qualify(pid, [phase.as_state(row) for row in samples.joints], knots=samples.progress)
        except ValueError as error:
            result.update(qualification_passed=False, qualification_error=str(error))
        else:
            result.update(qualification_passed=True, **{key: proof[key] for key in (
                'duration_s', 'checked_samples', 'minimum_neighbor_gap_m', 'fixed_grip_error_m',
                'fixed_grip_error_rad', 'virtual_task_error_m',
            )})
        result['qualification_wall_s'] = time.perf_counter() - begun
    return dict(phase=pid, active_ik_arms=list(phase.active), shared_prep_wall_s=shared_prep_wall_s,
                reference_duration_s=phase.phase['duration_s'], **results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path, help='qualified carton drawing directory')
    parser.add_argument('--weigh-proof', type=Path, help='bound weigh proof when the archive was relocated')
    parser.add_argument('--output', type=Path, required=True, help='diagnostics JSON path')
    parser.add_argument('--phase', action='append', choices=(*TRANSFERS, *CIRCLES, *HOUSE_EDGES))
    parser.add_argument('--generation-only', action='store_true', help='measure IK without qualifying the new controller spline')
    args = parser.parse_args()

    from compare_carton_interaction import CartonCase

    if args.output.resolve().is_relative_to(args.reference.resolve()):
        parser.error('write diagnostics outside the archived reference')
    start = time.perf_counter()
    case = CartonCase(args.reference, args.weigh_proof)
    results = []
    for pid in args.phase or (*TRANSFERS, *CIRCLES, *HOUSE_EDGES):
        row = compare_phase(case, pid, args.generation_only)
        results.append(row)
        print(pid, ' '.join(f"{mode}={row[mode].get('ik_knot_requests', 'failed')} IK requests"
                            for mode in ('fixed', 'adaptive')), flush=True)
    write_json(args.output, dict(
        reference=str(args.reference.resolve()), controller_speed_percent=case.proof['speed_percent'],
        reference_proof_sha256=case.reference_sha256,
        executable=False, robot_commands_sent=False,
        midpoint_position_limit_m=MIDPOINT_POSITION_M, midpoint_angle_limit_rad=MIDPOINT_ANGLE_RAD,
        midpoint_free_worker_joint_limit_rad=MIDPOINT_FREE_WORKER_RAD,
        generation_only=args.generation_only, wall_s=time.perf_counter() - start, phases=results,
    ))
    passed = 'generation_passed' if args.generation_only else 'qualification_passed'
    return int(any(not row[mode].get(passed) for row in results for mode in ('fixed', 'adaptive')))


if __name__ == '__main__':
    raise SystemExit(main())
