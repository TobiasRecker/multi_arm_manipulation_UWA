#!/usr/bin/env python3
"""Compile and check an offline three-arm grip of a periodically moving carton."""

import argparse
from copy import copy
from dataclasses import dataclass
from itertools import chain, islice
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.interpolate import BPoly, make_interp_spline
from scipy.spatial.transform import Rotation

import plan_carton_drawing_1to1 as drawing
from carton_sync_geometry import (ARCHIVE, HOLDERS, JAW, JOINTS, PADS, PILOT_FOREARM_FLANGE_MIN_M, ROBOT_IDS,
                                  WORKER, WORKER_JOINTS, HeldCarton)
from carton_sync_standoff import (CARTON_CONTACT_DELAY_S, DEFAULT_STANDOFF_MM, FULL_APPROACH_OFFSETS_M,
                                   NEAR_GRASP_STANDOFFS_MM, PILOT_CARTON_RAISE_MM,
                                   PILOT_STANDOFFS_MM, RAISED_PILOT_AMPLITUDE_DEG, RAISED_PILOT_STANDOFF_MM,
                                   full_grasp_gap, full_grasp_stages, pilot_standoff_mm, pilot_tracking_phase)
from carton_sync_tracking import pilot_command_limits
from uwa_cell_motion.carton_paths import quintic, solve_near
from uwa_cell_motion.motion_envelope import MotionEnvelope
from uwa_cell_tasks.contact_drawing import controller_spline

AMPLITUDE_CANDIDATES_DEG = (5., 3., 2.)
SAMPLES_PER_PERIOD = 96
MATCH_TCP_M_S = .030
MATCH_ANGULAR_RAD_S = .10
MATCH_JERK_RAD_S3 = .5
REFERENCE_OFFSETS_M = (.030, .020, .010, 0.)
APPROACH_PROFILES = {'reference': REFERENCE_OFFSETS_M, 'video': (.100, .065, .030, 0.), 'pilot': (.100,)}
ARM_COLUMNS = {arm: np.array([JOINTS.index(j) for j in drawing.joint_names(arm)]) for arm in ROBOT_IDS}


@dataclass(frozen=True)
class ApproachProfile:
    offsets_m: tuple[float, ...]
    close_on_return: bool = False
    close_mid_cycle: bool = False
    full_grasp: bool = False
    speed_percent: float = drawing.START_PERCENT

    @property
    def contact(self):
        return self.close_on_return or len(self.offsets_m) > 1

    @property
    def closing_window(self):
        if self.full_grasp:
            return self.stages[5][1:]
        if self.close_mid_cycle:
            return 1.375, 1.5
        return (2.625, 2.75) if self.close_on_return else (2.75, 3.)

    @property
    def brake_start(self):
        return self.stages[-1][1] if self.full_grasp or not self.close_on_return else 2.

    @property
    def stages(self):
        if self.full_grasp:
            return full_grasp_stages(self.speed_percent)
        if self.close_mid_cycle:
            begin, end = self.closing_window
            return (
                ('start_periodic_motion', 0., 1.),
                ('track_at_0_mm', 1., begin),
                ('close_while_moving', begin, end),
                ('track_with_left_grip', end, 2.),
                ('stop_upright_all_held', 2., 3.),
            )
        if self.close_on_return:
            begin, end = self.closing_window
            return (
                ('start_periodic_motion', 0., 1.),
                ('track_at_0_mm', 1., 2.),
                ('brake_with_open_gripper', 2., begin),
                ('close_while_moving', begin, end),
                ('stop_upright_all_held', end, 3.),
            )
        if not self.contact:
            tracking = pilot_tracking_phase(pilot_standoff_mm(list(self.offsets_m)))
            return (
                ('start_periodic_motion', 0., 1.),
                (tracking, 1., 2.),
                ('stop_upright_open', 2., 3.),
            )
        start, first, second, _ = (round(offset * 1000) for offset in self.offsets_m)
        return (
            ('start_periodic_motion', 0., 1.),
            (f'track_at_{start}_mm', 1., 2.),
            (f'advance_to_{first}_mm', 2., 2.25),
            (f'advance_to_{second}_mm', 2.25, 2.5),
            ('advance_to_grasp', 2.5, 2.75),
            ('close_while_moving', 2.75, 3.),
            ('hold_while_moving', 3., 4.),
            ('stop_upright_all_held', 4., 5.),
        )

    def stage_at(self, progress):
        stages = self.stages
        return next((name for name, _, end in stages if progress < end), stages[-1][0])

    def gap(self, progress):
        if self.full_grasp:
            return full_grasp_gap(progress, self.stages)
        if self.close_on_return or not self.contact or progress <= 2.:
            return self.offsets_m[0], 0.
        if progress >= 2.75:
            return self.offsets_m[-1], 0.
        step = min(2, int(4 * (progress - 2.)))
        u = 4 * (progress - 2.) - step
        if self.offsets_m == REFERENCE_OFFSETS_M:
            # Preserve the archived reference arithmetic and replay artifacts.
            value = .030 - .010 * (step + float(quintic(u)))
            return value, -.04 * 30 * u**2 * (1 - u)**2
        start, end = self.offsets_m[step:step + 2]
        delta = end - start
        return start + delta * float(quintic(u)), 4 * delta * 30 * u**2 * (1 - u)**2


def phase(progress, stop_at=4.):
    """Unwrapped rotation phase in radians, with C2-compatible ramp ends."""
    if progress < 1.:
        cycles = progress**3 - .5 * progress**4
    elif progress > stop_at:
        x = progress - stop_at
        cycles = stop_at - .5 + x - x**3 + .5 * x**4
    else:
        cycles = progress - .5
    return math.tau * cycles


def pose_at(center, progress, amplitude_deg, profile):
    angle = phase(progress, profile.brake_start)
    axes = np.deg2rad([amplitude_deg * math.sin(angle), 0., amplitude_deg * math.sin(2 * angle)])
    pose = center.copy()
    pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(axes).as_matrix()
    return pose


def jaw_at(progress, closed_angle, window=(2.75, 3.)):
    begin, end = window
    return closed_angle * float(quintic(np.clip((progress - begin) / (end - begin), 0., 1.)))


def local_worker_ik(scene, target, state):
    q0 = np.array([state[j] for j in WORKER_JOINTS])
    q = q0.copy()
    trial = dict(state)
    for _ in range(20):
        trial.update(zip(WORKER_JOINTS, q, strict=True))
        current, jacobian = scene.teacher.arm_kinematics(WORKER, trial)
        error = np.r_[target[:3, 3] - current[:3, 3],
                      Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()]
        if np.max(np.abs(error)) < 1e-9:
            if np.max(np.abs(q - q0)) > .5:
                raise ValueError('Left-rear IK changed branch')
            return trial
        step = np.linalg.solve(jacobian, error)
        q += step * min(1., .15 / max(np.max(np.abs(step)), 1e-12))
        if any(not scene.problem.collision.bounds[j][0] <= v <= scene.problem.collision.bounds[j][1]
               for j, v in zip(WORKER_JOINTS, q, strict=True)):
            raise ValueError('Left-rear IK exceeds joint bounds')
    raise ValueError('Left-rear continuous IK did not converge')


def entry_candidates(scene, profile, previous=None):
    standoff_m = profile.offsets_m[0]
    park = np.array([scene.start[j] for j in WORKER_JOINTS])
    archived_entry = scene.reference.with_name('approach_y_max.json')
    proof = json.loads(scene.reference.read_bytes())
    if drawing.sha256_file(archived_entry) != proof['controller_files']['approach_y_max']:
        raise ValueError('Archived left-rear seed changed')
    draw_state = json.loads(archived_entry.read_bytes())['start']
    draw_seed = np.array([draw_state[j] for j in WORKER_JOINTS])
    bounds = np.array([scene.problem.collision.bounds[j] for j in WORKER_JOINTS])
    seeds = [draw_seed, park, draw_seed * [1., 1., -1., 1., 1., 1.]]
    attempts = []
    found = False
    if profile.close_on_return:
        grasps = scene.grip_candidates(rim_depths=(.008, .005, .010, .015, .025, .035, .045))
        if previous is not None:
            seeds.insert(0, previous['worker_q'])
            rotation = previous['grasp'][:3, :3]
            grasps = sorted(grasps, key=lambda item: np.linalg.norm(item[1][:3, :3] - rotation))
    else:
        grasps = scene.grip_candidates()
    candidates = ((point, grasp, seeds) for point, grasp in grasps)
    if previous is not None and not profile.close_on_return:
        candidates = chain([(previous['point'], previous['grasp'], [previous['worker_q']])], candidates)
    for point, grasp, target_seeds in candidates:
        target = scene.center @ scene.offset_tool(grasp, standoff_m)
        tried = set()
        for seed in target_seeds:
            try:
                q = solve_near(scene.problem, WORKER, scene.start, target, seed)
            except ValueError as error:
                attempts.append(str(error))
                continue
            for candidate in drawing.expand_periodic_branches(q, park, bounds)[:2]:
                branch = tuple(np.round(candidate, decimals=5))
                if not profile.contact and branch in tried:
                    continue
                tried.add(branch)
                standoff = dict(scene.start, **dict(zip(WORKER_JOINTS, candidate, strict=True)))
                try:
                    scene.check(scene.center, standoff)
                    closed_angle, thresholds = 0., []
                    if profile.contact:
                        inserted = standoff
                        steps = max(10, math.ceil(standoff_m / .003))
                        for separation in np.linspace(standoff_m, 0., steps + 1)[1:]:
                            inserted = local_worker_ik(scene, scene.center @ scene.offset_tool(grasp, separation), inserted)
                            scene.check(scene.center, inserted)
                        closed_angle, thresholds = scene.close_angle(scene.center, inserted)
                    route = drawing._plan_worker_route(scene, scene.problem, scene.center, scene.start, park, candidate)
                except (ValueError, np.linalg.LinAlgError) as error:
                    attempts.append(str(error))
                else:
                    found = True
                    yield route, standoff, point, grasp, closed_angle, thresholds
    if not found:
        reasons = '; '.join(dict.fromkeys(attempts))
        raise ValueError(f'No checked left-rear rim approach from the bound start: {reasons}')


def periodic_points(scene, start, grasp, amplitude_deg, profile):
    periods = int(profile.stages[-1][2])
    progress = np.linspace(0., periods, periods * SAMPLES_PER_PERIOD + 1)
    rows = [np.array([start[j] for j in JOINTS])]
    state = start
    for u in progress[1:]:
        pose = pose_at(scene.center, u, amplitude_deg, profile)
        state = scene.teacher.solve(pose, state)
        state = local_worker_ik(scene, pose @ scene.offset_tool(grasp, profile.gap(u)[0]), state)
        rows.append(np.array([state[j] for j in JOINTS]))
    rows = np.stack(rows)
    rest = np.zeros(len(JOINTS))
    derivative_conditions = [(1, rest), (2, rest)]
    spline = make_interp_spline(progress, rows, k=5, bc_type=(derivative_conditions, derivative_conditions))
    values = np.stack([rows, spline(progress, 1), spline(progress, 2)], axis=1)
    values[0, 1:] = values[-1, 1:] = 0.
    seams = []
    periodic_stages = ([profile.stages[-2]] if profile.full_grasp else
                       [('steady_rotation', 1., 2.)] if profile.close_mid_cycle else [profile.stages[1]])
    if profile.contact and not profile.close_on_return:
        periodic_stages.append(profile.stages[-2])
    for stage, start_u, end_u in periodic_stages:
        start_i, end_i = (round(u * SAMPLES_PER_PERIOD) for u in (start_u, end_u))
        indices = slice(start_i, end_i + 1)
        period = rows[indices].copy()
        mismatch = float(np.max(np.abs(period[-1] - period[0])))
        if mismatch > 1e-6:
            raise ValueError(f'{stage}: joint cycle does not close ({mismatch:.6g} rad)')
        period[-1] = period[0]
        periodic = make_interp_spline(progress[indices], period, k=5, bc_type='periodic')
        values[indices] = np.stack([period, periodic(progress[indices], 1), periodic(progress[indices], 2)], axis=1)
        values[end_i] = values[start_i]
        seams.append(dict(stage=stage, independent_ik_seam_error_rad=mismatch,
                          controller_position_velocity_acceleration_equal=True))
    return progress, values, seams


def scale_trajectory(scene, times, values, limits, *, transport_times=False, phase_ranges=(), entry_s=0.,
                     review_caps=None):
    """Apply a single common time law and prove bounds on the output quintics."""
    frames = {arm: [dict(frame=arm + '_tool0', offset_m=[0., 0., 0.]),
                    dict(frame=arm + '_robotiq_85_base_link', offset_m=[0., 0., .145])]
              for arm in ROBOT_IDS}
    envelope = {
        arm: MotionEnvelope(scene.problem.original_description, {arm: frames[arm]},
                            limits['left_joint_rad_s'] if arm == WORKER else limits['joint_rad_s'],
                            limits['left_tcp_m_s'] if arm == WORKER else limits['tcp_m_s'])
        for arm in ROBOT_IDS
    }
    review = MotionEnvelope(scene.problem.original_description, frames, *review_caps) if review_caps else None
    spline = BPoly.from_derivatives(times, values)
    coefficients = spline.c
    widths = np.diff(times)[None, :, None]
    speed = 5 * np.diff(coefficients, axis=0) / widths
    acceleration = 4 * np.diff(speed, axis=0) / widths
    jerk = 3 * np.diff(acceleration, axis=0) / widths
    left = ARM_COLUMNS[WORKER]
    midpoints = (times[:-1] + times[1:]) * .5
    states = [dict(scene.start, **dict(zip(JOINTS, q, strict=True))) for q in spline(midpoints)]
    midpoint_speed = spline(midpoints, 1)
    angular_caps = {WORKER: limits['left_angular_rad_s']}
    if 'holder_angular_rad_s' in limits:
        angular_caps.update(dict.fromkeys(HOLDERS, limits['holder_angular_rad_s']))
    factors = {
        'joint_velocity': np.max(np.abs(speed)) / limits['joint_rad_s'],
        'left_joint_velocity': np.max(np.abs(speed[:, :, left])) / limits['left_joint_rad_s'],
        'joint_acceleration': math.sqrt(np.max(np.abs(acceleration)) / limits['acceleration_rad_s2']),
        'joint_jerk': math.cbrt(np.max(np.abs(jerk)) / limits['jerk_rad_s3']),
        'left_joint_jerk': math.cbrt(np.max(np.abs(jerk[:, :, left])) / limits['left_jerk_rad_s3']),
    }
    for arm, cap in angular_caps.items():
        columns = ARM_COLUMNS[arm]
        max_speed = np.sum(np.max(np.abs(speed[:, :, columns]), axis=0), axis=1)
        max_acceleration = np.sum(np.max(np.abs(acceleration[:, :, columns]), axis=0), axis=1)
        angular_midpoint = np.array([
            np.linalg.norm(scene.teacher.arm_kinematics(arm, state)[1][3:] @ qd[columns])
            for state, qd in zip(states, midpoint_speed, strict=True)
        ])
        # An upstream joint rotates a downstream axis at no more than its own speed.
        angular_acceleration = max_acceleration + .5 * max_speed**2
        angular = np.max(np.minimum(max_speed, angular_midpoint + .5 * np.diff(times) * angular_acceleration))
        factors[f'{arm}_tcp_angular_velocity'] = angular / cap
    limiting = max(factors, key=factors.get)
    scale = float(factors[limiting])
    if limiting in ('joint_velocity', 'left_joint_velocity'):
        columns = left if limiting == 'left_joint_velocity' else np.arange(len(JOINTS))
        joint = int(np.unravel_index(np.argmax(np.abs(speed[:, :, columns])), speed[:, :, columns].shape)[-1])
        limiting = JOINTS[columns[joint]] + '_velocity'
    for _ in range(4):
        scaled_times = times * scale
        if transport_times:
            scaled_times = np.rint(scaled_times * 1e9) / 1e9
        scaled = values.copy()
        scaled[:, 1] /= scale
        scaled[:, 2] /= scale**2
        additional = {}
        ranges = phase_ranges or ((0, len(times) - 1),)
        absolute_times = scaled_times + entry_s
        for arm, columns in ARM_COLUMNS.items():
            scales = []
            for a, b in ranges:
                phase_times = absolute_times[a:b + 1] - absolute_times[a]
                points = [dict(time=float(t), positions=v[0, columns].tolist(),
                               velocities=v[1, columns].tolist(), accelerations=v[2, columns].tolist())
                          for t, v in zip(phase_times, scaled[a:b + 1], strict=True)]
                scales.append(envelope[arm].time_scale(arm, points))
                if review is not None:
                    scales.append(review.time_scale(arm, points))
            additional[arm] = max(scales)
        max_arm = max(additional, key=additional.get)
        if additional[max_arm] <= 1. + 1e-10:
            return scale, scaled_times, scaled, limiting
        if additional[max_arm] > 1.00001:
            # The Bernstein velocity bound already passes at this scale. Only
            # TCP translation or nanosecond timestamp rounding can extend it.
            limiting = f'{max_arm}_tcp_translation'
        scale *= additional[max_arm]
    raise ValueError('Could not qualify common controller timing at the profile cap')


def audit(scene, times, values, transfer_s, entry_s, period_s, grasp, angle, amplitude_deg, profile):
    scene.neighbor_gap_m = math.inf
    scene.forearm_flange_min_m = math.inf
    spline = BPoly.from_derivatives(times, values)
    widths = np.diff(times)
    count = np.maximum(1, np.ceil(5 * np.max(np.abs(np.diff(spline.c, axis=0)), axis=(0, 2)) / .0025))
    instants = [times[0]]
    for i, n in enumerate(count.astype(int)):
        instants.extend(np.linspace(times[i], times[i] + widths[i], n + 1)[1:])
    state = dict(scene.start)
    worker_error = worker_angle = fixed_error = fixed_angle = carton_error = carton_angle = 0.
    closed_contact_samples = 0
    closure_min_angular = math.inf
    close_begin, close_end = profile.closing_window
    stage_counts = {'enter_standoff': 0, **{name: 0 for name, _, _ in profile.stages}}
    if transfer_s > 0.:
        stage_counts['reposition_held_carton'] = 0
    for elapsed, q, qd in zip(instants, spline(instants), spline(instants, 1), strict=True):
        state.update(zip(JOINTS, q, strict=True))
        progress = np.clip((elapsed - entry_s) / period_s, 0., profile.stages[-1][2])
        stage = ('reposition_held_carton' if elapsed < transfer_s else
                 'enter_standoff' if elapsed < entry_s else profile.stage_at(progress))
        actual = {arm: scene.problem.chains[arm].forward(state) for arm in (*HOLDERS, WORKER)}
        object_pose = actual[HOLDERS[0]] @ np.linalg.inv(scene.offsets[HOLDERS[0]])
        try:
            scene.check(object_pose, state, jaw_at(progress, angle, profile.closing_window),
                        profile.contact and progress >= close_begin)
            if profile.contact and progress >= close_end:
                scene.check_closed_contacts(object_pose, state, angle)
                closed_contact_samples += 1
        except ValueError as error:
            raise ValueError(f'{stage} at {elapsed:.3f} s: {error}') from error
        if profile.contact and close_begin <= progress <= close_end:
            _, jacobian = scene.teacher.arm_kinematics(HOLDERS[0], state)
            angular = np.linalg.norm(jacobian[3:] @ qd[ARM_COLUMNS[HOLDERS[0]]])
            closure_min_angular = min(closure_min_angular, float(angular))
        right = actual[HOLDERS[1]]
        target_right = object_pose @ scene.offsets[HOLDERS[1]]
        fixed_error = max(fixed_error, float(np.linalg.norm(right[:3, 3] - target_right[:3, 3])))
        fixed_angle = max(fixed_angle, Rotation.from_matrix(right[:3, :3] @ target_right[:3, :3].T).magnitude())
        if elapsed >= entry_s:
            expected_pose = pose_at(scene.center, progress, amplitude_deg, profile)
            carton_error = max(carton_error, np.linalg.norm(object_pose[:3, 3] - expected_pose[:3, 3]))
            carton_angle = max(carton_angle, Rotation.from_matrix(
                object_pose[:3, :3] @ expected_pose[:3, :3].T).magnitude())
            left = actual[WORKER]
            target_left = object_pose @ scene.offset_tool(grasp, profile.gap(progress)[0])
            worker_error = max(worker_error, float(np.linalg.norm(left[:3, 3] - target_left[:3, 3])))
            worker_angle = max(worker_angle, Rotation.from_matrix(left[:3, :3] @ target_left[:3, :3].T).magnitude())
        stage_counts[stage] += 1
    if fixed_error > .0001 or fixed_angle > .001:
        raise ValueError('Holder grasp closure violates 0.1 mm / 1 mrad')
    if worker_error > .00025 or worker_angle > .001:
        raise ValueError(f'Left TCP leaves the moving approach corridor ({worker_error:.4g} m, {worker_angle:.4g} rad)')
    if carton_error > .00025 or carton_angle > .001:
        raise ValueError(f'Carton leaves the periodic reference ({carton_error:.4g} m, {carton_angle:.4g} rad)')
    return dict(minimum_neighbor_gap_m=scene.neighbor_gap_m, max_fixed_grip_error_m=fixed_error,
                max_fixed_grip_error_rad=fixed_angle, max_left_tracking_error_m=worker_error,
                max_left_tracking_error_rad=worker_angle, max_carton_path_error_m=carton_error,
                max_carton_path_error_rad=carton_angle, checked_samples=len(instants),
                geometry_check_step_rad=.0025, stage_check_samples=stage_counts,
                modeled_closed_contact_samples=closed_contact_samples,
                closure_min_carton_angular_speed_rad_s=closure_min_angular if profile.contact else None)


def write_outputs(output, scene, times, values, transfer_s, entry_s, period_s, point, grasp, closed_angle,
                  limits, profile):
    model = scene.visual_model.relative_to(output).as_posix()
    model_sha = drawing.sha256_file(scene.visual_model)
    stages = []
    if transfer_s > 0.:
        stages.append(dict(id='reposition_held_carton', start_s=0., end_s=transfer_s))
    stages.append(dict(id='enter_standoff', start_s=transfer_s, end_s=entry_s))
    stages.extend(dict(id=name, start_s=entry_s + begin * period_s, end_s=entry_s + end * period_s)
                  for name, begin, end in profile.stages)
    state = dict(scene.start)
    points = []
    first = int(np.searchsorted(times, entry_s - 1e-10))
    finger_positions = {scene.problem.names[arm][6]: scene.start[scene.problem.names[arm][6]]
                        for arm in ROBOT_IDS}
    finger_positions.update(scene.jaws)
    held_pad_features = {}
    for arm in HOLDERS:
        transform = drawing.Chain(scene.problem.original_description, arm + '_tool0',
                                  arm + '_robotiq_85_base_link').forward({})
        held_pad_features[arm] = (transform @ [0., 0., .145, 1.])[:3]
    for index, (t, v) in enumerate(zip(times, values, strict=True)):
        state.update(zip(JOINTS, v[0], strict=True))
        progress = max(0., (index - first) / SAMPLES_PER_PERIOD)
        entrance = index < first
        pose = scene.problem.chains[HOLDERS[0]].forward(state) @ np.linalg.inv(scene.offsets[HOLDERS[0]])
        left = scene.problem.chains[WORKER].forward(state)
        pads = {arm: (scene.problem.chains[arm].forward(state) @ [*feature, 1.])[:3].tolist()
                for arm, feature in held_pad_features.items()}
        points.append(dict(time_s=float(t), phase_rad=phase(progress, profile.brake_start),
                           gap_m=None if entrance else profile.gap(progress)[0],
                           positions=v[0].tolist(), velocities=v[1].tolist(), accelerations=v[2].tolist(),
                           carton_pose=pose.tolist(), left_grip_world_m=(left @ [*scene.feature_tcp, 1.])[:3].tolist(),
                           holder_grip_world_m=pads,
                           grasp_closed=bool(profile.contact and progress >= profile.closing_window[1]),
                           finger_positions=dict(finger_positions, **{JAW: jaw_at(progress, closed_angle, profile.closing_window)}),
                           stage=('reposition_held_carton' if t < transfer_s else
                                  'enter_standoff' if entrance else profile.stage_at(progress))))
    controller = output / 'controller.json'
    drawing.write_json(controller, dict(
        schema_version=1, joint_names=JOINTS, model_urdf=model, model_urdf_sha256=model_sha,
        carton_dimensions_m=scene.dimensions.tolist(), grip_feature_carton_m=point.tolist(),
        initial_joints_rad={arm: values[0, 0, columns].tolist() for arm, columns in ARM_COLUMNS.items()},
        points=points, stages=stages, limits=limits))
    dynamic_times = times[first:] - times[first]
    dynamic_values = values[first:]
    gaps = [profile.gap(np.clip(elapsed / period_s, 0., profile.stages[-1][2])) for elapsed in dynamic_times]
    reference = output / 'mock_reference.json'
    drawing.write_json(reference, dict(
        schema_version=1, times_s=dynamic_times.tolist(),
        initial_joints_rad={arm: dynamic_values[0, 0, columns].tolist() for arm, columns in ARM_COLUMNS.items()},
        right_joints_rad={arm: dynamic_values[:, 0, ARM_COLUMNS[arm]].tolist() for arm in HOLDERS},
        right_velocity_rad_s={arm: dynamic_values[:, 1, ARM_COLUMNS[arm]].tolist() for arm in HOLDERS},
        right_acceleration_rad_s2={arm: dynamic_values[:, 2, ARM_COLUMNS[arm]].tolist() for arm in HOLDERS},
        object_from_tcp={arm: t.tolist() for arm, t in dict(scene.offsets, **{WORKER: grasp}).items()},
        world_from_base={arm: matrix.tolist() for arm, matrix in scene.world_from_base.items()},
        left_offset_m=[offset for offset, _ in gaps], left_offset_rate_m_s=[rate / period_s for _, rate in gaps],
        left_approach_axis_tcp=scene.approach_axis_tcp.tolist(), tcp_frame='tool0',
        left_offset_convention='Positive offsets are opposite the approach axis',
        model_urdf=model, model_urdf_sha256=model_sha))
    return dict(controller_file=controller.name, controller_sha256=drawing.sha256_file(controller),
                mock_reference_file=reference.name, mock_reference_sha256=drawing.sha256_file(reference),
                model_urdf=model, model_urdf_sha256=model_sha, stages=stages)


def time_connector(scene, rows, limits, label, *, transport_times=False):
    base_times, entry_values, _, _ = controller_spline(
        rows, np.linspace(0., 1., len(rows)),
        (limits['joint_rad_s'], limits['acceleration_rad_s2'], limits['left_jerk_rad_s3']), label)
    _, times, values, limiting = scale_trajectory(scene, base_times, entry_values, limits, transport_times=transport_times)
    return times, values, limiting


def presentation_transfer(scene, displacement, limits):
    # Keep the worker at its measured pose until both holders finish the transfer.
    candidate = copy(scene)
    rows = [[scene.start[j] for j in JOINTS]]
    q = scene.start
    for u in np.linspace(0., 1., 51)[1:]:
        target = scene.center.copy()
        target[:3, 3] += u * displacement
        q = scene.teacher.solve(target, q)
        scene.check(target, q)
        rows.append([q[j] for j in JOINTS])
    connector = time_connector(scene, rows, limits, 'reposition_held_carton', transport_times=True)
    candidate.center, candidate.start = target, q
    return candidate, connector


def pilot_centers(scene, profile, limits, previous_center=None):
    if profile.contact:
        if previous_center is None:
            yield scene, None
        return
    minimum_transfer_m = .01
    previous_shift = None if previous_center is None else previous_center - scene.center[:3, 3]
    transfer_to_previous = previous_shift is not None and np.linalg.norm(previous_shift) >= minimum_transfer_m
    if not transfer_to_previous:
        yield scene, None
    to_lift = scene.lift_center[:3, 3] - scene.center[:3, 3]
    offsets = [fraction * to_lift for fraction in (1., .75, .5)]
    offsets.extend(scene.center[:3, :3] @ delta for delta in (
        [0., .04, 0.], [0., -.04, 0.], [.04, 0., 0.], [-.04, 0., 0.], [0., 0., .04]))
    if transfer_to_previous:
        offsets.insert(0, previous_shift)
    for displacement in offsets:
        if np.linalg.norm(displacement) < minimum_transfer_m:
            continue
        try:
            candidate = presentation_transfer(scene, displacement, limits)
        except (ValueError, np.linalg.LinAlgError) as error:
            print(f'Pilot presentation shift {displacement.tolist()} rejected: {error}', flush=True)
            continue
        yield candidate
    if transfer_to_previous:
        yield scene, None


def qualify_candidate(scene, route, standoff, grasp, angle, limits, profile, attempts, point, connector, amplitudes):
    rows = []
    for row in route:
        state = dict(scene.start, **dict(zip(WORKER_JOINTS, row, strict=True)))
        rows.append([state[j] for j in JOINTS])
    hardware_profile = not profile.contact or profile.close_on_return
    entry_limits = limits
    if profile.full_grasp:
        joint_cap = scene.problem.cfg['command_velocity_limit_rad_s']
        entry_limits = dict(limits, joint_rad_s=min(limits['joint_rad_s'], joint_cap),
                            left_joint_rad_s=min(limits['left_joint_rad_s'], joint_cap))
    entry_times, entry, entry_limit = time_connector(scene, rows, entry_limits, 'enter_standoff',
                                                     transport_times=hardware_profile)
    transfer_s = 0.
    if connector is not None:
        transfer_times, transfer, _ = connector
        if np.max(np.abs(transfer[-1] - entry[0])) > 1e-6:
            raise ValueError('Pilot transfer and arm entry do not share an exact C2 junction')
        transfer_s = float(transfer_times[-1])
        entry_times = np.r_[transfer_times[:-1], transfer_s + entry_times]
        entry = np.concatenate([transfer[:-1], entry])
    entry_s = float(entry_times[-1])
    periodic_limits = limits
    if hardware_profile:
        command = pilot_command_limits(limits['joint_rad_s'], limits['tcp_m_s'], full_grasp=profile.full_grasp)
        periodic_limits = dict(limits, joint_rad_s=command['max_joint_velocity'],
                               left_joint_rad_s=command['max_joint_velocity'], tcp_m_s=command['max_linear_velocity'],
                               left_tcp_m_s=command['max_linear_velocity'], jerk_rad_s3=command['max_joint_jerk'],
                               left_angular_rad_s=command['max_angular_velocity'],
                               holder_angular_rad_s=command['max_angular_velocity'])
    for amplitude in amplitudes:
        candidate = dict(amplitude_deg_per_axis=amplitude, grip_site_carton_m=point.tolist())
        attempts.append(candidate)
        try:
            progress, values, seams = periodic_points(scene, standoff, grasp, amplitude, profile)
            phase_ranges = (tuple((round(begin * SAMPLES_PER_PERIOD), round(end * SAMPLES_PER_PERIOD))
                                  for _, begin, end in profile.stages) if profile.close_on_return else ())
            period_s, dynamic_times, dynamic, period_limit = scale_trajectory(
                scene, progress, values, periodic_limits, phase_ranges=phase_ranges,
                entry_s=entry_s if phase_ranges else 0.,
                review_caps=(limits['joint_rad_s'], limits['tcp_m_s']) if phase_ranges else None)
            if np.max(np.abs(entry[-1] - dynamic[0])) > 1e-6:
                raise ValueError('Entry and synchronous motion do not share an exact C2 junction')
            times = np.r_[entry_times[:-1], entry_s + dynamic_times]
            combined = np.concatenate([entry[:-1], dynamic])
            audit_result = audit(scene, times, combined, transfer_s, entry_s, period_s, grasp, angle, amplitude, profile)
        except (ValueError, np.linalg.LinAlgError) as error:
            candidate.update(qualified=False, reason=str(error))
            print(f'{amplitude:g}° per axis rejected: {error}', flush=True)
            continue
        candidate['qualified'] = True
        return (times, combined, transfer_s, entry_s, period_s, entry_limit, period_limit, amplitude, seams, audit_result)
    return None


def select_path(scene, limits, profile, attempts, previous=None, *, raise_carton=False):
    previous_center = previous['center'] if previous and not raise_carton else None
    near_grasp = profile.close_on_return or (
        not profile.contact and pilot_standoff_mm(list(profile.offsets_m)) in NEAR_GRASP_STANDOFFS_MM)
    amplitudes = (RAISED_PILOT_AMPLITUDE_DEG,) if raise_carton or near_grasp else AMPLITUDE_CANDIDATES_DEG
    if raise_carton:
        centers = (presentation_transfer(scene, np.array([0., 0., PILOT_CARTON_RAISE_MM / 1000]), limits),)
    elif near_grasp:
        centers = ((scene, None),)
    else:
        centers = pilot_centers(scene, profile, limits, previous_center)
    for presentation, connector in centers:
        try:
            exact = previous if previous_center is not None and np.linalg.norm(
                presentation.center[:3, 3] - previous_center) < .005 else None
            entries = entry_candidates(presentation, profile, exact)
            if not profile.contact:
                entries = islice(entries, 6)
            for route, standoff, point, grasp, angle, thresholds in entries:
                candidate = qualify_candidate(presentation, route, standoff, grasp, angle, limits, profile,
                                              attempts, point, connector, amplitudes)
                if candidate is not None:
                    return presentation, point, grasp, angle, thresholds, candidate
        except (ValueError, np.linalg.LinAlgError) as error:
            attempts.append(dict(qualified=False, reason=str(error)))
    raise ValueError('No entry and rotation candidate passed the complete trajectory qualification.')


def previous_presentation(directory, scene):
    proof = json.loads((directory / 'proof.json').read_bytes())
    controller = directory / 'controller.json'
    reference = directory / 'mock_reference.json'
    if (proof.get('profile') != 'pilot' or proof.get('success') is not True or
            proof['model_signature'] != scene.problem.signature or
            proof['bound_held_run']['run_id'] != scene.archive['run_id'] or
            proof['carton_geometry'] != scene.carton_binding or
            drawing.sha256_file(controller) != proof['controller_sha256'] or
            drawing.sha256_file(reference) != proof['mock_reference_sha256']):
        raise ValueError('The previous presentation must belong to this held carton and calibrated cell.')
    plan = json.loads(controller.read_bytes())
    entry = next(stage['start_s'] for stage in plan['stages'] if stage['id'] == 'start_periodic_motion')
    point = min(plan['points'], key=lambda point: abs(point['time_s'] - entry))
    if not math.isclose(point['time_s'], entry, rel_tol=0., abs_tol=1e-8):
        raise ValueError('The previous presentation knot is missing.')
    data = json.loads(reference.read_bytes())
    return dict(center=np.asarray(point['carton_pose'], float)[:3, 3],
                worker_q=np.asarray(data['initial_joints_rad'][WORKER]),
                grasp=np.asarray(data['object_from_tcp'][WORKER]),
                point=np.asarray(plan['grip_feature_carton_m']))


def plan(args):
    begun = time.monotonic()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    offsets = ((args.pilot_standoff_mm / 1000,) if args.profile == 'pilot' else APPROACH_PROFILES[args.profile])
    full_grasp = getattr(args, 'full_grasp', False)
    if full_grasp:
        offsets = FULL_APPROACH_OFFSETS_M
    profile = ApproachProfile(offsets, full_grasp or getattr(args, 'close_on_return', False),
                              full_grasp or getattr(args, 'close_mid_cycle', False), full_grasp, args.speed_percent)
    proof = dict(schema_version=1, success=False, executable=False, robot_commands_sent=False,
                 profile=args.profile, approach_offsets_m=profile.offsets_m,
                 pilot_carton_raise_mm=PILOT_CARTON_RAISE_MM if args.raise_carton else 0)
    if profile.close_on_return:
        proof['close_on_return'] = True
    if profile.close_mid_cycle:
        proof['close_mid_cycle'] = True
    if full_grasp:
        proof.update(full_grasp=True, measured_contact_delay_s=CARTON_CONTACT_DELAY_S)
    try:
        limits = drawing.drawing_limits(args.speed_percent)
        limits.update(jerk_rad_s3=drawing.JERK_RAD_S3, left_joint_rad_s=min(.10, limits['joint_rad_s']),
                      left_tcp_m_s=min(MATCH_TCP_M_S, limits['tcp_m_s']), left_angular_rad_s=MATCH_ANGULAR_RAD_S,
                      left_jerk_rad_s3=MATCH_JERK_RAD_S3)
        scene = HeldCarton(output, args.reference, source=args.held_run, snapshot=args.snapshot_file,
                           repeat=args.repeat_from)
        if args.profile == 'pilot':
            scene.enable_pilot_clamp_check()
            scene.check_pilot_clamp(scene.start)
        if getattr(args, 'reopen_left_first', False):
            _, max_jaw = scene.physical.bounds[JAW]
            sweep = np.linspace(0., max_jaw, math.ceil(max_jaw / .025) + 1)
            for angle in sweep:
                scene.check(scene.center, scene.start, angle, allow_pads=True)
            proof['reopen_left_first'] = dict(jaw_samples=len(sweep), modeled_max_jaw_rad=max_jaw)
        proof.update(bound_held_run=scene.archive, reference_path=str(scene.reference),
                     reference_sha256=scene.reference_sha256, model_signature=scene.problem.signature,
                     operation=scene.operation(profile.offsets_m[0]) if profile.contact else None,
                     speed_percent=args.speed_percent, limits=limits,
                     carton_geometry=scene.carton_binding)
        attempts = []
        proof['rotation_candidates'] = attempts
        preferred = None
        if args.previous_presentation and not args.raise_carton:
            try:
                preferred = previous_presentation(args.previous_presentation, scene)
            except (OSError, ValueError, KeyError, TypeError, StopIteration) as error:
                proof['previous_presentation_note'] = str(error) or 'The previous presentation has no usable start knot.'
        scene, point, grasp, closed_angle, thresholds, candidate = select_path(
            scene, limits, profile, attempts, preferred, raise_carton=args.raise_carton)
        times, combined, transfer_s, entry_s, period_s, entry_limit, period_limit, amplitude, seams, qualification = candidate
        proof.update(qualification)
        if args.profile == 'pilot':
            proof.update(forearm_flange_planning_limit_m=PILOT_FOREARM_FLANGE_MIN_M,
                         minimum_forearm_flange_m=scene.forearm_flange_min_m)
        proof.update(write_outputs(output, scene, times, combined, transfer_s, entry_s, period_s, point, grasp,
                                   closed_angle, limits, profile))
        proof.update(success=True, cycle_period_s=period_s, duration_s=float(times[-1]),
                     limiting_commands=dict(entry=entry_limit, periodic_motion=period_limit),
                     nominal_grip_site_carton_m=point.tolist(),
                     nominal_closed_jaw_rad=closed_angle if profile.contact else None,
                     nominal_pad_contact_angles_rad=thresholds, modeled_pad_links=PADS if profile.contact else (),
                     periodic_seams=seams,
                     rotation_axes_carton=['x', 'z'], rotation_amplitudes_deg=[amplitude, amplitude],
                     rotation_frequency_ratio=[1, 2])
    except (ValueError, KeyError, OSError, np.linalg.LinAlgError) as error:
        proof['error'] = str(error)
        raise
    finally:
        proof['elapsed_s'] = time.monotonic() - begun
        drawing.write_json(output / 'proof.json', proof)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--reference', type=Path, default=ARCHIVE)
    parser.add_argument('--profile', choices=tuple(APPROACH_PROFILES), default='reference')
    parser.add_argument('--speed-percent', type=float, default=drawing.START_PERCENT)
    parser.add_argument('--held-run', type=Path)
    parser.add_argument('--snapshot-file', type=Path)
    parser.add_argument('--repeat-from', type=Path)
    parser.add_argument('--previous-presentation', type=Path, help='Try a checked pilot presentation from an earlier run first.')
    parser.add_argument('--pilot-standoff-mm', type=int, choices=PILOT_STANDOFFS_MM, default=DEFAULT_STANDOFF_MM)
    parser.add_argument('--raise-carton', action='store_true',
                        help='Raise the held carton by 40 mm and rotate 10 degrees per axis at a 30 mm stand-off.')
    parser.add_argument('--close-on-return', action='store_true',
                        help='Close at the open grasp position during the return to upright.')
    parser.add_argument('--close-mid-cycle', action='store_true',
                        help='Time contact for the middle of the steady rotation.')
    parser.add_argument('--full-grasp', action='store_true',
                        help='Start at 30 mm, advance while moving, grasp mid-rotation and hold for a full period.')
    parser.add_argument('--reopen-left-first', action='store_true',
                        help='Check opening the left gripper at the stationary starting pose.')
    args = parser.parse_args()
    if ((args.held_run is None) != (args.snapshot_file is None)
            or (args.repeat_from is not None and args.held_run is None)
            or (args.previous_presentation is not None and args.held_run is None)
            or (args.held_run is not None and args.profile != 'pilot')):
        parser.error('A bound pilot needs both --held-run and --snapshot-file.')
    if args.profile != 'pilot' and args.pilot_standoff_mm != DEFAULT_STANDOFF_MM:
        parser.error('--pilot-standoff-mm applies only to the contact-free pilot.')
    if args.raise_carton and (args.held_run is None or args.pilot_standoff_mm != RAISED_PILOT_STANDOFF_MM):
        parser.error('--raise-carton requires a bound contact-free 30 mm pilot.')
    if args.full_grasp and (args.held_run is None or args.raise_carton or args.close_on_return):
        parser.error('--full-grasp requires a bound pilot at the current carton height.')
    if args.close_on_return and (args.held_run is None or args.pilot_standoff_mm != 0):
        parser.error('--close-on-return requires a bound pilot at the open grasp position.')
    if (args.close_mid_cycle or args.reopen_left_first) and not (args.close_on_return or args.full_grasp):
        parser.error('Mid-cycle closing and reopening require a bound moving-grasp pilot.')
    plan(args)


if __name__ == '__main__':
    main()
