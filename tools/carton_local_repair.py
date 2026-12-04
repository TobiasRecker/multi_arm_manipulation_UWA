"""Plan local workpiece translation repairs with fixed grasps, offline."""

from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np
from scipy.interpolate import BPoly

import plan_carton_drawing_1to1 as drawing
from carton_tolerance_corridor import ParameterBox, controller_controls
from compare_carton_tolerance import derivative_peaks, make_audit_teacher, make_corridor

SCREEN_STEP_S = .25
PAD_S = .6
RAMP_S = 6.


def repair_window(duration, collisions):
    first, last = float(min(collisions)) - PAD_S, float(max(collisions)) + PAD_S
    if not 0. < first <= last < duration:
        raise ValueError('Interference reaches a phase boundary; the neighboring phase is needed')
    return max(0., first - RAMP_S), first, last, min(duration, last + RAMP_S)


def translation_window(times, interval):
    """Quintic fade with zero displacement, velocity and acceleration at both ends."""
    start, plateau_start, plateau_end, stop = interval
    weight = np.zeros((len(times), 3))
    weight[(times >= plateau_start) & (times <= plateau_end), 0] = 1.
    for lo, hi, sign in ((start, plateau_start, 1), (plateau_end, stop, -1)):
        inside = (times > lo) & (times < hi)
        duration = hi - lo
        u = (times[inside] - lo) / duration if sign > 0 else (hi - times[inside]) / duration
        weight[inside, 0] = u**3 * (10. + u * (-15. + 6. * u))
        weight[inside, 1] = sign * 30. * u**2 * (1. - u)**2 / duration
        weight[inside, 2] = 60. * u * (1. - u) * (1. - 2. * u) / duration**2
    return weight


def world_translation(phase, window, local_offset, frame):
    """Apply a faded displacement and account for the rotating frame's transport terms."""
    weight, speed, acceleration = translation_window(phase.times, window).T[:, :, None]
    rotation = phase.nominal_object_poses[:, :3, :3]
    if frame == 'world':
        center = (window[1] + window[2]) / 2
        direction = rotation[np.argmin(abs(phase.times - center))] @ local_offset
        return np.stack((weight * direction, speed * direction, acceleration * direction), axis=1)
    if frame != 'carton':
        raise ValueError(f'Unsupported translation frame {frame!r}')
    direction = rotation @ local_offset
    angular, angular_rate = phase.twist[:, 3:], phase.twist_rate[:, 3:]
    direction_rate = np.cross(angular, direction)
    direction_acceleration = np.cross(angular_rate, direction) + np.cross(angular, direction_rate)
    return np.stack((weight * direction,
                     speed * direction + weight * direction_rate,
                     acceleration * direction + 2 * speed * direction_rate
                     + weight * direction_acceleration), axis=1)


def collision_times(teacher, phase, values, *, on_collision=None, window=None):
    """Find regions to repair. The resulting controller gets a separate proof."""
    inverse_grasp = np.linalg.inv(teacher.offsets[drawing.HOLDERS[0]])
    chain = teacher.problem.chains[drawing.HOLDERS[0]]
    start, stop = window or (0., phase.times[-1])
    times = np.linspace(start, stop, int(np.ceil((stop - start) / SCREEN_STEP_S)) + 1)
    spline = BPoly.from_derivatives(phase.times, values)
    hits = []
    for timestamp, values_at_time in zip(times, spline(times), strict=True):
        state = dict(phase.phase['start'], **dict(zip(phase.names, values_at_time, strict=True)))
        pose = chain.forward(state) @ inverse_grasp
        if not teacher.full_check(pose, state):
            hits.append(float(timestamp))
            if on_collision is not None:
                on_collision(pose, state)
    return hits


class ExactCartonVariant:
    """Single geometry and controller set, independent of tolerance-family interpolation."""

    def __init__(self, retarget, phases, length, grip):
        self.phases = {pid: retarget.prepare_phase(phase) for pid, phase in phases.items()}
        self.values = {pid: phase.values(length, grip) for pid, phase in self.phases.items()}

    def phase_controls(self, pid, box):
        values = self.values[pid]
        controls = controller_controls(self.phases[pid].times, values)
        yield box, values, np.broadcast_to(controls[:, None, None], (len(controls), 2, 2, *controls.shape[1:]))


def assess_translation(case, retarget, teacher, phase, length, grip, window, local_offset, frame, anchor_arm):
    begun = time.perf_counter()
    shift = world_translation(phase, window, local_offset, frame)
    values = phase.values(length, grip, world_translation=shift)
    controller_wall = time.perf_counter() - begun
    hits = collision_times(teacher, phase, values)
    peaks = derivative_peaks(phase.times, values)
    limits = (case.limits['joint_rad_s'], case.limits['acceleration_rad_s2'], drawing.JERK_RAD_S3)
    passed = not hits and all(peaks[i] <= limit for i, limit in enumerate(limits, 1))
    columns = retarget.columns[anchor_arm]
    plateau = (phase.times >= window[1]) & (phase.times <= window[2])
    change = values[plateau, 0][:, columns] - phase.nominal_values[plateau, 0][:, columns]
    return values, shift, dict(frame=frame, screening_passed=passed, collision_times_s=hits,
                               max_translation_mm=float(1000 * np.max(np.linalg.norm(shift[:, 0], axis=1))),
                               anchor_plateau_max_joint_delta_rad=float(np.max(abs(change))),
                               generation_wall_s=controller_wall, screening_wall_s=time.perf_counter() - begun,
                               joint_peak_rad_s=peaks[1], acceleration_peak_rad_s2=peaks[2],
                               jerk_peak_rad_s3=peaks[3])


def _apply_best(variant, verifier, pid, box, candidates):
    original = variant.values[pid]
    ordered = sorted((candidate for candidate in candidates if candidate[2]['screening_passed']),
                     key=lambda candidate: candidate[2]['anchor_plateau_max_joint_delta_rad'])
    for values, shift, details in ordered:
        stationary = ~np.any(shift, axis=(1, 2))
        values[stationary] = original[stationary]
        variant.values[pid] = values
        proof = verifier.verify_phase(pid, box, 20_000, world_translation=shift)
        details['continuous_check'] = proof
        if proof['status'] == 'proven':
            return details['frame']
        variant.values[pid] = original
    return None


def _hint_window(hint, duration):
    window = hint.get('repair_window_s')
    if (not isinstance(window, list) or len(window) != 4
            or not all(isinstance(value, (int, float)) for value in window)
            or not 0 <= window[0] < window[1] <= window[2] < window[3] <= duration):
        return None
    return window


def repair_variant(case, retarget, reference, length, grip, anchor_arm, *, hints=()):
    """Return exact controllers and repair evidence for the complete offline audit.

    A hint only seeds the search. Its candidate must pass the continuous phase
    check and the full-route audit against the new specimen.
    """
    start = time.perf_counter()
    variant = ExactCartonVariant(retarget, case.phases, length, grip)
    offsets = retarget.grasp_offsets(length, grip)
    shift = retarget.nominal_offsets[anchor_arm][:3, 3] - offsets[anchor_arm][:3, 3]
    box = ParameterBox((length, length), (grip, grip))
    hints_by_phase = {hint.get('id'): hint for hint in hints
                      if isinstance(hint, dict) and isinstance(hint.get('id'), str)
                      and hint.get('anchor_arm') == anchor_arm and hint.get('frame') in ('carton', 'world')}
    result = dict(phases=[], discovery_phases=0, hinted_phases=0, success=True,
                  offset_carton_mm=(1000 * shift).tolist(),
                  measured_grasp_offsets={arm: matrix.tolist() for arm, matrix in offsets.items()})
    if not np.any(shift):
        result['wall_s'] = time.perf_counter() - start
        return variant, result

    verifier = make_corridor(case, variant, retarget, max_depth=11, max_checks=100_000)
    with TemporaryDirectory(prefix='carton-repair-screen-') as model_dir:
        teacher = make_audit_teacher(case, retarget, reference, Path(model_dir), length, grip, workers=1)
        for pid, phase in variant.phases.items():
            if phase.stationary or drawing.drawing_mark(pid, teacher.dimensions)[0] is not None:
                continue
            hint = hints_by_phase.get(pid)
            hinted_window = _hint_window(hint, phase.times[-1]) if hint else None
            if hinted_window is not None and collision_times(teacher, phase, variant.values[pid],
                                                               window=hinted_window[1:3]):
                try:
                    seeded = assess_translation(case, retarget, teacher, phase, length, grip, hinted_window,
                                                shift, hint['frame'], anchor_arm)
                except ValueError:
                    pass
                else:
                    selected = _apply_best(variant, verifier, pid, box, [seeded])
                    if selected:
                        result['hinted_phases'] += 1
                        result['phases'].append(dict(hint, source='hint', candidates=[seeded[2]],
                                                     selected_frame=selected))
                        continue
            pair = []

            def pair_at_first_failure(pose, state):
                if not pair:
                    bound = verifier.collision.evaluate(state, {}, pose, 0., 0., length, 0.)
                    pair.extend(bound['pair'])

            result['discovery_phases'] += 1
            hits = collision_times(teacher, phase, variant.values[pid], on_collision=pair_at_first_failure)
            if not hits:
                continue
            row = dict(id=pid, baseline_collision_times_s=hits, limiting_pair=pair,
                       source='discovery', selected_frame=None, candidates=[])
            result['phases'].append(row)
            try:
                window = repair_window(phase.times[-1], hits)
                candidates = [assess_translation(case, retarget, teacher, phase, length, grip,
                                                 window, shift, frame, anchor_arm)
                              for frame in ('carton', 'world')]
            except ValueError as error:
                row['error'] = str(error)
            else:
                row.update(repair_window_s=window, candidates=[candidate[2] for candidate in candidates],
                           selected_frame=_apply_best(variant, verifier, pid, box, candidates))
            if not row['selected_frame']:
                result['success'] = False
                break
    result['wall_s'] = time.perf_counter() - start
    return variant, result


def successful_hints(result, anchor_arm):
    return [dict(id=row['id'], repair_window_s=list(row['repair_window_s']),
                 limiting_pair=row.get('limiting_pair', []), frame=row['selected_frame'], anchor_arm=anchor_arm,
                 offset_carton_mm=result['offset_carton_mm'])
            for row in result['phases'] if row['selected_frame']]
