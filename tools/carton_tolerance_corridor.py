"""Fit and check a deterministic family of offline carton controller splines."""

from collections import Counter
from dataclasses import dataclass
from itertools import product
import time

import numpy as np
from scipy.interpolate import BPoly

from carton_tolerance_bounds import point_at, split_controls
from plan_carton_drawing_1to1 import HOLDERS, MIN_NEIGHBOR_GAP_M, drawing_mark


@dataclass(frozen=True)
class ParameterBox:
    """Closed intervals in metres for centered length and tangential grip offset."""

    length: tuple[float, float]
    grip: tuple[float, float]

    def __post_init__(self):
        for interval in (self.length, self.grip):
            if len(interval) != 2 or not np.isfinite(interval).all() or interval[0] > interval[1]:
                raise ValueError('Invalid carton tolerance interval')

    @property
    def midpoint(self):
        return tuple((interval[0] + interval[1]) / 2 for interval in (self.length, self.grip))

    def contains(self, other):
        return all(outer[0] <= inner[0] <= inner[1] <= outer[1]
                   for outer, inner in zip((self.length, self.grip), (other.length, other.grip)))

    def split(self, axis):
        length, grip = self.midpoint
        if axis == 0:
            return (ParameterBox((self.length[0], length), self.grip),
                    ParameterBox((length, self.length[1]), self.grip))
        return (ParameterBox(self.length, (self.grip[0], grip)),
                ParameterBox(self.length, (grip, self.grip[1])))

    def as_mm(self):
        return dict(length_mm=[1000 * x for x in self.length], grip_y_mm=[1000 * x for x in self.grip])


def controller_controls(times, values):
    """The controller interpolates positions, rates and accelerations quintically."""
    return BPoly.from_derivatives(times, values).c.swapaxes(0, 1)


def interpolate(corners, box, target):
    """Restrict a bilinear family to another rectangle or one measured point."""
    if not box.contains(target):
        raise ValueError('Measured carton interval is outside the verified parameter box')
    result = np.asarray(corners)
    for axis, (outer, inner) in enumerate(zip((box.length, box.grip), (target.length, target.grip))):
        if outer[0] == outer[1]:
            continue
        weight = (np.asarray(inner) - outer[0]) / (outer[1] - outer[0])
        result = np.moveaxis(result, axis, 0)
        lower, upper = result
        result = np.stack([lower if w == 0 else upper if w == 1 else lower + w * (upper - lower)
                           for w in weight])
        result = np.moveaxis(result, 0, axis)
    return result


class ControllerFamily:
    def __init__(self, retarget, phases, length_limit, grip_limit):
        self.length_axis = (-length_limit, 0.0, length_limit)
        self.grip_axis = (-grip_limit, 0.0, grip_limit)
        self.box = ParameterBox((self.length_axis[0], self.length_axis[-1]),
                                (self.grip_axis[0], self.grip_axis[-1]))
        self.phases = {pid: retarget.prepare_phase(phase) for pid, phase in phases.items()}
        self.knots = {}

    def fit(self):
        for pid, phase in self.phases.items():
            self.knots[pid] = np.asarray([[phase.values(length, grip) for grip in self.grip_axis]
                                          for length in self.length_axis])

    def cells(self, box):
        if not self.box.contains(box):
            raise ValueError('Requested box exceeds the fitted controller family')
        seen = set()
        for i, j in product(range(2), repeat=2):
            cell = ParameterBox(self.length_axis[i:i+2], self.grip_axis[j:j+2])
            length = (max(cell.length[0], box.length[0]), min(cell.length[1], box.length[1]))
            grip = (max(cell.grip[0], box.grip[0]), min(cell.grip[1], box.grip[1]))
            if ((box.length[0] < box.length[1] and length[0] == length[1])
                    or (box.grip[0] < box.grip[1] and grip[0] == grip[1])):
                # The adjacent closed cell covers a shared boundary.
                continue
            if length[0] <= length[1] and grip[0] <= grip[1]:
                target = ParameterBox(length, grip)
                if target not in seen:
                    seen.add(target)
                    yield i, j, cell, target

    def values(self, pid, length, grip):
        point = ParameterBox((length, length), (grip, grip))
        i, j, cell, _ = next(self.cells(point))
        return interpolate(self.knots[pid][i:i+2, j:j+2], cell, point)[0, 0]

    def phase_values(self, pid, box):
        for i, j, cell, target in self.cells(box):
            yield target, interpolate(self.knots[pid][i:i+2, j:j+2], cell, target)

    def phase_controls(self, pid, box):
        phase = self.phases[pid]
        for target, values in self.phase_values(pid, box):
            curves = np.asarray([[controller_controls(phase.times, values[k, m]) for m in range(2)]
                                 for k in range(2)])
            yield target, values, np.moveaxis(curves, 2, 0)


def seam_error(values, *, tolerance=1e-8):
    """Check position, velocity and acceleration across the complete phase chain."""
    for (first_id, first), (second_id, second) in zip(values, values[1:]):
        direct_error = abs(first[-1] - second[0])
        if np.max(direct_error) > tolerance:
            return dict(kind='phase_seam', phase=second_id, prior_phase=first_id,
                        error=float(np.max(direct_error)))
    return None


def max_witness(kind, absolute, limit, names, times, phase):
    index = np.unravel_index(np.argmax(absolute), absolute.shape)
    if absolute[index] <= limit:
        return None
    return dict(kind=kind, phase=phase, value=float(absolute[index]), limit=limit,
                joint=names[index[-1]], time_s=float(times[index[-2]]))


class CorridorCheck:
    def __init__(self, case, family, kinematics, collision, *, max_depth=7, max_checks=65000,
                 required_error_budget_m=0.):
        self.case = case
        self.family = family
        self.kinematics = kinematics
        self.collision = collision
        self.max_depth = max_depth
        self.max_checks = max_checks
        self.required_error_budget_m = required_error_budget_m
        self.names = tuple(case.names)
        self.nominal_proof = {row['id']: row for row in case.proof['phases']}

    def check(self, box, *, phase_evaluator=None):
        start = time.perf_counter()
        counts = Counter()
        failed = []
        min_reserve = None

        # A real sampled violation can reject a proposed box before geometry work.
        tasks = []
        for pid, phase in self.family.phases.items():
            for _, values in self.family.phase_values(pid, box):
                for derivative, kind, key in ((1, 'joint_speed', 'joint_rad_s'),
                                              (2, 'joint_acceleration', 'acceleration_rad_s2')):
                    witness = max_witness(kind, abs(values[..., derivative, :]), self.case.limits[key],
                                          self.names, phase.times, pid)
                    if witness is not None:
                        failed.append(witness)
            tasks.append((pid, phase))
        if failed:
            failed.sort(key=lambda witness: witness['value'] / witness['limit'], reverse=True)
            return self._report(box, 'violated', start, counts, failed[:8], min_reserve)

        zone = self.collision.contact_zone(box.grip)
        if not zone['proven']:
            return self._report(box, 'unproven', start, counts, [zone], min_reserve)

        # Verify each internal seam and the final-to-initial reuse seam for the
        # corners. Bilinear interpolation preserves those equalities in each cell.
        corners = {point for _, _, _, cell in self.family.cells(box)
                   for point in product(cell.length, cell.grip)}
        for length, grip in sorted(corners):
            values = [(pid, self.family.values(pid, length, grip)) for pid in self.family.phases]
            problem = seam_error(values + [values[0]])
            if problem is not None:
                return self._report(box, 'violated', start, counts, [problem], min_reserve)

        # The nominal distance is only a priority estimate. Every interval of
        # every phase still needs the kinematic and geometric bounds below.
        tasks.sort(key=lambda task: self._phase_priority(*task, box))
        total_spans = sum(len(phase.times) - 1 for _, phase in tasks)
        per_phase = []
        spans, prior_budget = 0, 0
        for pid, phase in tasks:
            spans += len(phase.times) - 1
            budget = self.max_checks * spans // total_spans
            per_phase.append((pid, box, budget - prior_budget))
            prior_budget = budget
        if phase_evaluator is None:
            results = (self.verify_phase(*task) for task in per_phase)
        else:
            results = phase_evaluator(per_phase)
        fixed_command_budget = zone['reserve_m']
        for result in results:
            for key in ('intervals', 'collision_queries', 'subdivisions'):
                counts[key] += result[key]
            if result['status'] != 'proven':
                return self._report(box, result['status'], start, counts, result['blockers'], min_reserve)
            reserve = result['minimum_collision_reserve_m']
            budget = result['fixed_command_error_budget_m']
            min_reserve = reserve if min_reserve is None else min(min_reserve, reserve)
            fixed_command_budget = budget if fixed_command_budget is None else min(fixed_command_budget, budget)
        return dict(self._report(box, 'proven', start, counts, [], min_reserve, fixed_command_budget),
                    pad_tangential_zone=zone)

    def verify_phase(self, pid, box, budget, *, world_translation=None):
        start = time.perf_counter()
        counts = Counter()
        min_reserve = None
        fixed_command_budget = None
        phase = self.family.phases[pid]
        cells = list(self.family.phase_controls(pid, box))
        geometry_cache = {}
        nominal = controller_controls(phase.times, phase.nominal_values)
        mark = drawing_mark(pid, self.family.phases[pid].retarget.dimensions(0.))
        translation_spline = (BPoly.from_derivatives(phase.times, world_translation)
                              if world_translation is not None else None)
        for target, _, curves in cells:
            for index, (left, right, c_ref, c_trial) in enumerate(
                    zip(phase.times[:-1], phase.times[1:], nominal, curves, strict=True)):
                stack = [(float(left), float(right), c_ref, c_trial, target, 0)]
                while stack:
                    t0, t1, reference, trial, span, depth = stack.pop()
                    if counts['intervals'] >= budget:
                        witness = dict(phase=pid, time_s=t0, kind='interval_budget')
                        return self._report(box, 'unproven', start, counts, [witness], min_reserve)
                    counts['intervals'] += 1
                    dt = t1 - t0
                    translation_controls = None
                    if translation_spline is not None:
                        endpoints = np.stack([translation_spline([t0, t1], nu=order)
                                              for order in range(3)], axis=1)
                        translation_controls = controller_controls([t0, t1], endpoints)[0]
                    limits = self.kinematics.check(trial, reference, span.length, span.grip,
                                                   dt, pid, mark=mark, reference_translation=translation_controls)
                    issues = list(limits['issues'])
                    uncertainty_constraints = ('carton_position_m', 'grip_closure_m',
                                               'virtual_marker_penetration_m', 'virtual_mark_error_m')
                    command_reserve = min(limits['checks'][name]['limit'] - limits['checks'][name]['bound']
                                          for name in uncertainty_constraints if name in limits['checks'])
                    if not issues and command_reserve <= self.required_error_budget_m:
                        issues.append(dict(kind='fixed_command_kinematic_reserve', reserve_m=command_reserve,
                                           required_m=self.required_error_budget_m))
                    if not issues:
                        if translation_spline is None and index not in geometry_cache:
                            cover = np.asarray([data[index] for _, _, data in cells])
                            shift, rotation = self.kinematics.reference_carton_excursion(c_ref)
                            # Applies only after the tested parameter cell has
                            # met the retained-carton constraints above.
                            motion = (shift + self.kinematics.fixed_position,
                                      rotation + self.kinematics.fixed_angle)
                            geometry_cache[index] = self._evaluate_geometry(phase, cover, box, counts,
                                                                             reference=c_ref, motion=motion)
                        distances = geometry_cache.get(index)
                        if distances is None or not distances['proven']:
                            distances = self._evaluate_geometry(phase, trial, span, counts,
                                                                motion=limits['carton_midpoint_excursion'])
                        if distances['proven']:
                            reserve = distances['reserve_m']
                            if reserve is not None:
                                min_reserve = reserve if min_reserve is None else min(min_reserve, reserve)
                            # The same commanded q is used for a measured
                            # value and nearby true variants. Length and
                            # grip measurement errors change closure,
                            # model distances and task coordinates by at
                            # most the sum of their absolute bounds.
                            command_reserve = min(command_reserve, reserve + self.required_error_budget_m)
                            fixed_command_budget = (command_reserve if fixed_command_budget is None
                                                    else min(fixed_command_budget, command_reserve))
                            continue
                        issues.append(distances)
                    if depth >= self.max_depth:
                        witnesses = [dict(issue, phase=pid, time_interval_s=[t0, t1],
                                          **span.as_mm()) for issue in issues]
                        return self._report(box, 'unproven', start, counts, witnesses, min_reserve)
                    counts['subdivisions'] += 1
                    for child in self._split(t0, t1, reference, trial, span, depth):
                        stack.append(child)
        return self._report(box, 'proven', start, counts, [], min_reserve, fixed_command_budget)

    def _split(self, t0, t1, nominal, trial, box, depth):
        # Compare controller variation in time and across the two parameters.
        # Splitting the larger contribution converges without a full time grid
        # for each material or grip combination.
        time_motion = float(np.max(np.ptp(trial, axis=-2)))
        param_motion = np.array([np.max(abs(np.diff(trial, axis=axis))) for axis in (0, 1)])
        axis = int(np.argmax(param_motion))
        if param_motion[axis] > time_motion and depth % 3 != 2:
            for part in box.split(axis):
                yield t0, t1, nominal, interpolate(trial, box, part), part, depth + 1
        else:
            mid = (t0 + t1) / 2
            left, right = split_controls(nominal)
            early, late = split_controls(trial)
            yield mid, t1, right, late, box, depth + 1
            yield t0, mid, left, early, box, depth + 1

    def _phase_priority(self, pid, phase, box):
        excursions = [np.max(abs(values[..., 0, :] - phase.nominal_values[:, 0, :]))
                      for _, values in self.family.phase_values(pid, box)]
        reference_margin = self.nominal_proof[pid]['minimum_neighbor_gap_m'] - MIN_NEIGHBOR_GAP_M
        return -max(excursions) / max(reference_margin, 1e-6), reference_margin

    def _evaluate_geometry(self, phase, trial, span, counts, *, reference=None, motion=None):
        state, excursion, pose, trans, rot = self._collision_input(phase, trial, span, reference)
        if motion is not None:
            trans, rot = min(trans, motion[0]), min(rot, motion[1])
        counts['collision_queries'] += 1
        return self.collision.evaluate(state, excursion, pose, trans + self.required_error_budget_m, rot,
                                       *self._length_center_radius(span))

    def _collision_input(self, phase, trial, span, reference):
        q = point_at(trial if reference is None else reference)
        v_range = np.max(abs(trial - q), axis=tuple(range(trial.ndim - 1)))
        state = dict(phase.phase['start'], **dict(zip(self.names, q, strict=True)))
        excursion = dict(zip(self.names, v_range + 1e-12, strict=True))
        length, grip = span.midpoint if reference is None else (0.0, 0.0)
        offset = self.kinematics.retarget.grasp_offsets(length, grip)[HOLDERS[0]]
        front = self.case.teacher.problem.chains[HOLDERS[0]]
        pose = front.forward(state) @ np.linalg.inv(offset)
        front_radius = np.array([excursion[j] for j in self.kinematics.names_by_arm[HOLDERS[0]]])
        # Bound frame excursion via a point on the first holding wrist. The
        # length/grip variation also shifts the frame relative to that wrist.
        grip_motion = (max(abs(x - length) for x in span.length) / 2
                       + max(abs(x - grip) for x in span.grip))
        trans = self.kinematics.carton_radii @ front_radius + grip_motion
        rot = np.sum(front_radius)
        return state, excursion, pose, float(trans), float(rot)

    @staticmethod
    def _length_center_radius(span):
        return span.midpoint[0], (span.length[1] - span.length[0]) / 2

    @staticmethod
    def _report(box, status, start, counts, witnesses, reserve, fixed_command_budget=None):
        return dict(**box.as_mm(), status=status, wall_s=time.perf_counter() - start,
                    intervals=counts['intervals'], subdivisions=counts['subdivisions'],
                    collision_queries=counts['collision_queries'], blockers=witnesses,
                    minimum_collision_reserve_m=reserve, fixed_command_error_budget_m=fixed_command_budget)
