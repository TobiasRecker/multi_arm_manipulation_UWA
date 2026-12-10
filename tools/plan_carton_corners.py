#!/usr/bin/env python3
"""Plan and compare bounded contact searches with one three-arm held-carton task."""

import argparse
from collections import Counter
from copy import copy
from dataclasses import dataclass
from itertools import product
import json
import math
from pathlib import Path
from types import SimpleNamespace
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

import plan_carton_drawing_1to1 as drawing
from carton_corner_viewer import write_viewer
from carton_corner_operation_route import improve_corner_prefix, load_qualified_reference, preview_groups
from carton_pen_operations import resolve_pen_operation
from carton_corner_geometry import (
    CORNERS, HERE, PHYSICAL_LINKS, apply_side_wall_recess, approach_directions, approach_rotation,
    bind_carton_observation, build_scene, clip_contact_cloud, first_surface, hull_box_vertices,
    overlap_radius, point_for_tool, probe_envelope, read_recipe, read_tool,
)
from uwa_cell_motion.smooth_paths import CLOSE_PROXIMITY_RATIO, clearance_velocity_profile
from uwa_cell_tasks.directional_probe import withdrawal_feed
from uwa_cell_tasks.timing import retime_trajectory_group, timing_efficiency

ROOT = HERE.parents[1]
DEFAULT_REFERENCE = ROOT / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
DEFAULT_RECIPE = HERE / 'config/carton_programs/carton-corners-v1.json'
DEFAULT_PHYSICAL_RECIPE = HERE / 'config/carton_programs/carton-corners-contact-v1.json'
DEFAULT_NOMINAL_RECIPE = HERE / 'config/carton_programs/carton-corners-nominal-contact-v1.json'
AXIAL_NUMERICAL_TOLERANCE_M = 1e-6
NAMES = tuple(joint for arm in drawing.ROBOT_IDS for joint in drawing.joint_names(arm))
WORKER_NAMES = tuple(drawing.joint_names(drawing.WORKER))


@dataclass
class Approach:
    pose: np.ndarray
    corner: np.ndarray
    outward: np.ndarray
    rotation: np.ndarray
    pre: np.ndarray
    clear: dict
    near: dict
    uncertainty: float
    estimate: float
    roll_rad: float | None = None
    travel_m: float | None = None


def _offset_pose(pose, delta):
    moved = pose.copy()
    moved[:3, 3] += delta
    return moved


def mirrored_wall_insets(rectangle, signs):
    side = signs[1]
    return np.array([rectangle[f'{axis}_{"max" if side * signs[index] > 0 else "min"}']
                     for axis, index in (('x', 0), ('z', 2))])


def valid_wall_rectangle(rectangle, dimensions):
    return (isinstance(rectangle, dict) and set(rectangle) == {'x_min', 'x_max', 'z_min', 'z_max'}
            and all(type(value) in (int, float) and math.isfinite(value) and value > 0.
                    for value in rectangle.values())
            and rectangle['x_min'] + rectangle['x_max'] < dimensions[0]
            and rectangle['z_min'] + rectangle['z_max'] < dimensions[2])


def align_wall(pose, side, outward):
    """Rotate the presented side onto the shared outward direction in world."""
    previous = side * pose[:3, 1]
    rotation, _ = Rotation.align_vectors([outward], [previous])
    result = pose.copy()
    result[:3, :3] = rotation.as_matrix() @ pose[:3, :3]
    return result


# Coarse-to-fine roll order for the nominal closed-gripper pilot. Testing the
# four quarter turns first keeps the cheap, unambiguous tool orientations ahead
# of the 15-degree refinements that would otherwise consume the IK budget.
COARSE_ROLLS_DEG = (0., 90., 180., 270.)
DIAGONAL_ROLLS_DEG = (45., 135., 225., 315.)


def nominal_roll_order():
    coarse = [np.deg2rad(value) for value in COARSE_ROLLS_DEG]
    diagonal = [np.deg2rad(value) for value in DIAGONAL_ROLLS_DEG]
    rest = [np.deg2rad(value) for value in range(0, 360, 15)
            if value not in COARSE_ROLLS_DEG and value not in DIAGONAL_ROLLS_DEG]
    return (*coarse, *diagonal, *rest)


def nominal_travel_grid(start, latest, increment):
    """Descending search travels strictly beyond ``latest``.

    ``execute_carton_corner_contact`` requires ``0 < first < last < travel`` for
    the last possible contact, so the final travel must stay strictly greater
    than the latest contact position (e.g. 28.5 mm for a 28.0 mm latest).
    """
    count = int(np.floor((start - latest) / increment + 1e-9))
    grid = [float(start - index * increment) for index in range(max(count, 0) + 1)]
    return [travel for travel in grid if travel > latest + 1e-6]


class HeldPath(list):
    def __init__(self, states, reference=None):
        super().__init__(states)
        self.reference = reference


class CornerPlanner:
    def __init__(self, scene, recipe, recipe_sha256=None, *, facing_shift_m=None, continuous_feed=None,
                 both_sides=False, corner_seeds=None, withdrawal_speed_m_s=None):
        self.scene = scene
        self.binding = dict(recipe_sha256=recipe_sha256, reference_sha256=scene.reference_sha256,
                            model_identity=scene.identity, speed_percent=scene.teacher.speed_percent,
                            tool_profile=scene.tool)
        self.teacher = scene.teacher
        self.probe = recipe['probe']
        self.tolerance = (recipe.get('side_contact_radius_m', recipe['corner_tolerance_m'])
                          if scene.tool.get('contact_links') else recipe['corner_tolerance_m'])
        self.target_tolerance = recipe['corner_tolerance_m']
        self.tool_point = np.asarray(scene.tool['tool0_point_m'])
        self.physical = scene.tool['kind'] == 'closed_gripper'
        self.nominal = scene.tool.get('geometry_source') == 'nominal'
        self.side_contact_drop = recipe.get('side_contact_below_m')
        self.side_wall_recess = recipe.get('side_wall_recess_m')
        self.facing_shift_m = facing_shift_m
        self.continuous_feed = continuous_feed
        self.withdrawal_feed = (withdrawal_feed(continuous_feed, withdrawal_speed_m_s, scene.limits['tcp_m_s'])
                                if continuous_feed is not None else None)
        self.continuous_rectangle = recipe.get('continuous_rectangle_m')
        self.both_sides = both_sides
        self.corner_seeds = corner_seeds or {}
        self.entry_distance = .015 if self.nominal else .025
        if self.nominal:
            faces = ConvexHull(scene.tool_cloud).simplices
            self.tip_edges = np.unique(np.sort(np.vstack((faces[:, :2], faces[:, 1:], faces[:, ::2])), axis=1), axis=0)
            self.tip_hulls = []
            for cloud in scene.tip_clouds:
                hull = ConvexHull(cloud - self.tool_point)
                faces = hull.simplices
                edges = np.unique(np.sort(np.vstack((faces[:, :2], faces[:, 1:], faces[:, ::2])), axis=1), axis=0)
                self.tip_hulls.append((hull.points, edges, hull.equations))
            self.shell_low = np.array([box['lo'] for box in scene.shell_boxes]) - self.teacher.dimensions / 2
            self.shell_high = np.array([box['hi'] for box in scene.shell_boxes]) - self.teacher.dimensions / 2
        self.probe_envelope = probe_envelope(scene, self.probe['maximum_speed_m_s'])
        self.holder_chain = self.teacher.problem.chains[drawing.HOLDERS[0]]
        self.worker_chain = self.teacher.problem.chains[drawing.WORKER]
        self.inverse_grasp = np.linalg.inv(self.teacher.offsets[drawing.HOLDERS[0]])
        self.bounds = np.asarray([self.teacher.collision.bounds[name] for name in WORKER_NAMES])
        self.audit_samples = self.ik_calls = 0
        self.nominal_search_diagnostics = {}
        self.contact_link = scene.tool.get('contact_link')
        holder = drawing.HOLDERS[0]
        reference_inverse = (self.inverse_grasp if 'carton_pose_observation' in scene.binding
                             else np.linalg.inv(scene.proof['grasp_offsets'][holder]))
        anchors = ('approach_y_max', 'approach_z_min', 'approach_y_min')
        self.station_states = [scene.archived[name]['start'] for name in anchors]
        self.archive_object_inverse = reference_inverse
        self.stations = {
            name: self.holder_chain.forward(state) @ reference_inverse
            for name, state in zip(('upright', 'tilted', 'turned'), self.station_states)
        }
        self.initial_wall = 'max' if scene.center[0, 1] < 0. else 'min'
        self.probe_outward = (-1. if self.initial_wall == 'min' else 1.) * scene.center[:3, 1]

    def object_pose(self, state):
        return self.holder_chain.forward(state) @ self.inverse_grasp

    def worker_positions(self, state):
        return np.array([state[name] for name in WORKER_NAMES])

    def worker_ik(self, target, state, seed=None, *, local=True):
        q0 = self.worker_positions(state) if seed is None else seed
        q = q0.copy()
        trial = dict(state)
        self.ik_calls += 1
        for _ in range(58 if not local else 22):
            trial.update(zip(WORKER_NAMES, q))
            tool, jacobian = self.teacher.arm_kinematics(drawing.WORKER, trial)
            error = np.r_[target[:3, 3] - tool[:3, 3],
                          Rotation.from_matrix(target[:3, :3] @ tool[:3, :3].T).as_rotvec()]
            if np.max(np.abs(error)) < 2e-8:
                if local and np.max(np.abs(q - q0)) > .6:
                    break
                return trial
            dq, *_ = np.linalg.lstsq(jacobian, error, rcond=.001)
            q = q + dq * min(1., .35 / max(1e-12, np.max(np.abs(dq))))
            if np.any(q < self.bounds[:, 0]) or np.any(q > self.bounds[:, 1]):
                break
        raise ValueError('No continuous working-arm IK at the requested approach')

    def search_travel(self):
        depth = self.probe['maximum_depth_m']
        if not self.physical:
            depth = min(depth, .001)
        return min(self.probe['maximum_travel_m'], self.probe['clearance_m'] + depth)

    def _allow_tip(self, allowed):
        if self.physical:
            links = self.scene.tool.get('contact_links') or [self.contact_link]
            for link in links:
                self.teacher.held_model.scene.allowed_collision_matrix.set_entry('air_demo_carton', link, allowed)

    def nominal_contact_bound(self, rotation, point, corner, outward, uncertainty):
        half = self.scene.outer / 2
        cloud = (self.scene.tool_cloud - self.tool_point) @ rotation.T + point
        cloud = clip_contact_cloud(cloud, self.tip_edges, outward, abs(outward) @ half + uncertainty)
        shift = uncertainty * outward
        bounds = [float(np.linalg.norm(point - location)) for location in (corner - shift, corner + shift)]
        if len(cloud):
            low = np.maximum(self.shell_low - abs(shift), cloud.min(axis=0))
            high = np.minimum(self.shell_high + abs(shift), cloud.max(axis=0))
            overlaps = np.all(low <= high, axis=1)
            if overlaps.any():
                for location in (corner - shift, corner + shift):
                    extent = np.maximum(abs(low[overlaps] - location), abs(high[overlaps] - location))
                    bounds.append(float(np.linalg.norm(extent, axis=1).max()))
                if max(bounds) > self.tolerance:
                    bounds = bounds[:2]
                    for shell_low, shell_high in zip(low[overlaps], high[overlaps], strict=True):
                        for hull in self.tip_hulls:
                            touch = hull_box_vertices(*hull, rotation, point, shell_low, shell_high)
                            if len(touch):
                                for location in (corner - shift, corner + shift):
                                    bounds.append(float(np.linalg.norm(touch - location, axis=1).max()))
        return max(bounds)

    def check(self, state, approach=None, *, intersect_allowed=False):
        pose = self.object_pose(state)
        alternatives = ()
        if len(self.scene.stationary_poses) > 1:
            relative = pose @ np.linalg.inv(self.scene.center)
            alternatives = tuple(relative @ variant for variant in self.scene.stationary_poses[1:])
        bound = None
        if approach is not None:
            fk = self.worker_chain.forward(state)
            point = fk[:3, :3] @ self.tool_point + fk[:3, 3]
            corner_world = approach.pose[:3, :3] @ approach.corner + approach.pose[:3, 3]
            displacement = point - approach.pre
            if np.linalg.norm(displacement - (displacement @ approach.outward) * approach.outward) > .00025:
                raise ValueError('Contact interpolation leaves the checked axial corridor')
            bound = float(np.linalg.norm(point - corner_world)) + approach.uncertainty
            if self.nominal and intersect_allowed:
                local_rotation = approach.pose[:3, :3].T
                bound = self.nominal_contact_bound(local_rotation @ fk[:3, :3],
                                                   local_rotation @ (point - approach.pose[:3, 3]),
                                                   approach.corner, local_rotation @ approach.outward,
                                                   approach.uncertainty)
                for alternative in alternatives:
                    local_rotation = alternative[:3, :3].T
                    bound = max(bound, self.nominal_contact_bound(
                        local_rotation @ fk[:3, :3], local_rotation @ (point - alternative[:3, 3]),
                        approach.corner, local_rotation @ approach.outward, 0.))
            elif self.physical and intersect_allowed:
                cloud = self.scene.tool_cloud @ fk[:3, :3].T + fk[:3, 3]
                cloud = (cloud - approach.pose[:3, 3]) @ approach.pose[:3, :3]
                radius = overlap_radius(cloud, self.scene.outer / 2 + approach.uncertainty, approach.corner)
                if radius is not None:
                    bound = max(bound, radius + approach.uncertainty)
            if intersect_allowed and bound > self.tolerance:
                raise ValueError(f'Possible contact is outside the {1000 * self.tolerance:g} mm corner region')
        self._allow_tip(intersect_allowed)
        try:
            if not self.teacher.full_check(pose, state):
                raise ValueError('Collision with cell or held carton')
            if self.scene.stationary_poses:
                if any(not self.teacher.full_check(alternative, state) for alternative in alternatives):
                    raise ValueError('Collision with a holder-based carton pose')
                if self.scene.support_bounds is not None:
                    centers, _ = self.teacher.problem.spheres.planning_world(state)
                    points = centers[drawing.WORKER]
                    low, high = self.scene.support_bounds
                    distance = np.linalg.norm(np.maximum(np.maximum(low - points, points - high), 0.), axis=1)
                    if np.any(distance <= self.teacher.problem.spheres.radii[drawing.WORKER]):
                        raise ValueError('Working-arm geometry enters the support envelope below the carton')
        finally:
            self._allow_tip(False)
        return bound

    def audit(self, label, start, samples, approach=None, permitted_after=None, feature_line=None, axial_endpoints=None):
        scene, teacher = self.scene, self.teacher
        minimum_gap, maximum_closure, maximum_angle = math.inf, 0., 0.
        contact_bounds = []
        axial_minimum, axial_maximum = math.inf, -math.inf
        maximum_feature_deviation = 0.
        stationary_feature = (feature_line is not None
                              and np.linalg.norm(feature_line[1] - feature_line[0]) < 1e-10)
        state = dict(start)
        for index, q in enumerate(samples):
            state.update(zip(NAMES, q))
            pose = self.object_pose(state)
            if feature_line is not None:
                feature = self.worker_chain.forward(state)
                point = feature[:3, :3] @ self.tool_point + feature[:3, 3]
                deviation = (np.linalg.norm(point - feature_line[0]) if stationary_feature
                             else drawing.point_segment_distance(point, *feature_line))
                maximum_feature_deviation = max(maximum_feature_deviation, float(deviation))
                if maximum_feature_deviation > .001:
                    raise ValueError(f'{label}: controller feature leaves the straight transfer corridor')
            allowed = False
            if approach is not None and permitted_after is not None:
                fk = self.worker_chain.forward(state)
                point = fk[:3, :3] @ self.tool_point + fk[:3, 3]
                axial = float((approach.pre - point) @ approach.outward)
                axial_minimum = min(axial_minimum, axial)
                axial_maximum = max(axial_maximum, axial)
                if axial_endpoints is not None and index in (0, len(samples) - 1):
                    expected = axial_endpoints[0 if index == 0 else 1]
                    if abs(axial - expected) > AXIAL_NUMERICAL_TOLERANCE_M:
                        raise ValueError(f'{label}: controller rest endpoint differs from the checked axial target')
                allowed = axial >= permitted_after
            contact_bound = self.check(state, approach, intersect_allowed=allowed)
            if allowed:
                contact_bounds.append(contact_bound)
            gap = drawing._exact_min_neighbor_gap(
                teacher.problem.spheres, state, minimum_gap, drawing.MIN_NEIGHBOR_GAP_M)
            minimum_gap = min(minimum_gap, gap)
            arm = drawing.HOLDERS[1]
            expected = pose @ teacher.offsets[arm]
            actual = teacher.problem.chains[arm].forward(state)
            maximum_closure = max(maximum_closure, float(np.linalg.norm(expected[:3, 3] - actual[:3, 3])))
            maximum_angle = max(maximum_angle, float(np.linalg.norm(Rotation.from_matrix(
                actual[:3, :3] @ expected[:3, :3].T).as_rotvec())))
        self.audit_samples += len(samples)
        if maximum_closure > .0001 or maximum_angle > .001:
            raise ValueError(f'{label}: held grasp closure exceeds the existing Cartesian bounds')
        if axial_endpoints is not None:
            lower, upper = sorted(axial_endpoints)
            tolerance = AXIAL_NUMERICAL_TOLERANCE_M
            if (not math.isfinite(axial_minimum) or not math.isfinite(axial_maximum)
                    or abs(axial_minimum - lower) > tolerance or abs(axial_maximum - upper) > tolerance):
                raise ValueError(f'{label}: controller feature leaves or misses the checked axial interval')
        return dict(checked_samples=len(samples), minimum_neighbor_gap_m=minimum_gap,
                    closure_error_m=maximum_closure, closure_error_rad=maximum_angle,
                    possible_contact_bound_mm=1000 * max(contact_bounds) if contact_bounds else None,
                    **(dict(connector='cartesian_feature_line', feature_line_deviation_m=maximum_feature_deviation)
                       if feature_line is not None else {}),
                    **(dict(first_possible_contact_m=self.probe['clearance_m'],
                             minimum_axial_travel_m=axial_minimum, maximum_axial_travel_m=axial_maximum)
                       if axial_endpoints is not None else {}))

    def group(self, name, states, *, approach=None, permitted_after=None, search=False, feature_line=None,
              axial_endpoints=None):
        start, end = states[0], states[-1]
        is_close = bool(approach is not None or search or name.startswith(('probe_', 'approach_', 'retreat_')))
        held_box_fn = lambda st: (self.object_pose(st), self.teacher.dimensions / 2)
        phase_kwargs = (
            dict(held_box_fn=held_box_fn, held_arms=drawing.HOLDERS)
            if not is_close else
            ({} if search else dict(velocity_profile=np.full(
                len(states), CLOSE_PROXIMITY_RATIO * self.scene.limits['joint_rad_s'])))
        )
        record, _ = drawing.qualify_controller_phase(
            self.teacher, name, states, start, envelope=self.scene.envelope, audit=False,
            allow_retime=search or self.continuous_feed is not None, **phase_kwargs)
        # A uniform scale preserves the entire interpolant. The 5 mm/s check is
        # at the selected physical feature instead of the generic flange TCP.
        if search:
            points = record['trajectories'][drawing.WORKER]['points']
            scale = self.probe_envelope.time_scale(drawing.WORKER, points)
            if scale > 1.:
                for trajectory in record['trajectories'].values():
                    for point in trajectory['points']:
                        point['time'] *= scale
                        point['velocities'] = (np.asarray(point['velocities']) / scale).tolist()
                        point['accelerations'] = (np.asarray(point['accelerations']) / scale**2).tolist()
                    trajectory['duration_s'] *= scale
                record['duration_s'] *= scale
        duration = round(record['duration_s'] * 1e9) / 1e9
        record['duration_s'] = duration
        for arm, trajectory in record['trajectories'].items():
            trajectory['duration_s'] = duration
            for point in trajectory['points']:
                point['time'] = round(point['time'] * 1e9) / 1e9
            self.scene.envelope.check_trajectory(arm, trajectory['points'])
        if search:
            self.probe_envelope.check_trajectory(drawing.WORKER, record['trajectories'][drawing.WORKER]['points'])
        times, values = drawing.phase_controller_arrays(record, NAMES)
        samples = drawing.interpolated_samples(times, values)
        evidence = self.audit(name, start, samples, approach, permitted_after, feature_line, axial_endpoints)
        arms = [arm for arm in drawing.ROBOT_IDS if any(
            abs(point['positions'][i] - start[joint]) > 1e-10
            for point in record['trajectories'][arm]['points']
            for i, joint in enumerate(drawing.joint_names(arm)))]
        if not arms or 'left_front' in arms:
            raise ValueError(f'{name}: unexpected moving arm set')
        trajectories = {arm: record['trajectories'][arm] for arm in arms}
        if not search and not name.startswith(('probe_', 'reverse_')):
            if not is_close:
                arm_jnames = [j for arm in arms for j in drawing.joint_names(arm)]
                vel_profile_fn = (
                    (lambda q_arr: clearance_velocity_profile(
                        self.teacher.problem.spheres,
                        [dict(start, **dict(zip(arm_jnames, row))) for row in q_arr],
                        arms, self.scene.limits['joint_rad_s'],
                        held_box_fn=held_box_fn, held_arms=drawing.HOLDERS))
                    if hasattr(self.teacher, 'problem') and hasattr(self.teacher.problem, 'spheres')
                    else None
                )
                retimed_trajs, eff, retimed = retime_trajectory_group(
                    trajectories,
                    (self.scene.limits['joint_rad_s'], self.scene.limits['acceleration_rad_s2'], drawing.JERK_RAD_S3),
                    envelope=self.scene.envelope, velocity_profile_fn=vel_profile_fn,
                    enforce_efficiency=True,
                )
                if retimed:
                    duration = max(float(tr['duration_s']) for tr in retimed_trajs.values())
                    duration = round(duration * 1e9) / 1e9
                    record['duration_s'] = duration
                    record['trajectories'].update(retimed_trajs)
                    ref_pts = next(iter(retimed_trajs.values()))['points']
                    for arm in drawing.ROBOT_IDS:
                        if arm in retimed_trajs:
                            record['trajectories'][arm]['duration_s'] = duration
                            self.scene.envelope.check_trajectory(arm, record['trajectories'][arm]['points'])
                        else:
                            jns = drawing.joint_names(arm)
                            hold_pos = [start[j] for j in jns]
                            zeros = [0.] * len(jns)
                            record['trajectories'][arm] = dict(
                                joint_names=jns, duration_s=duration,
                                points=[dict(time=p['time'], positions=list(hold_pos),
                                             velocities=list(zeros), accelerations=list(zeros))
                                        for p in ref_pts])
                    trajectories = {arm: record['trajectories'][arm] for arm in arms}
                    times, values = drawing.phase_controller_arrays(record, NAMES)
                    samples = drawing.interpolated_samples(times, values)
                    evidence = self.audit(name, start, samples, approach, permitted_after, feature_line, axial_endpoints)
            else:
                eff = timing_efficiency(
                    trajectories, self.scene.limits['joint_rad_s'],
                    duration_s=record['duration_s'], envelope=self.scene.envelope,
                    effective_limit_rad_s=CLOSE_PROXIMITY_RATIO * self.scene.limits['joint_rad_s'],
                )
            evidence['timing_efficiency'] = eff
        return dict(phase=name, arms=arms, start={j: start[j] for j in NAMES},
                    end={j: end[j] for j in NAMES},
                    trajectories=trajectories,
                    duration_s=record['duration_s'], qualification=evidence)

    def approach_candidates(self, corner_id, pose, held, current, *, budget, pen_operation=None):
        signs = CORNERS[corner_id]
        side_contact = self.side_contact_drop is not None
        corner = signs * self.teacher.dimensions / 2
        uncertainty = 0.
        if self.physical:
            measurement = self.scene.tool['corners'].get(corner_id)
            if measurement is None:
                return []
            corner = np.asarray(measurement['centered_carton_m'])
            # Position uncertainty radii bound the error along any unit search axis.
            uncertainty = (self.probe['axial_uncertainty_m'] if self.nominal else
                           measurement['uncertainty_m'] + self.scene.tool['tool_uncertainty_m'])
            available = min(self.probe['maximum_depth_m'],
                            self.probe['maximum_travel_m'] - self.probe['clearance_m'])
            if 2 * uncertainty >= available:
                return []
        base = self.worker_chain.forward(held)[:3, 3] - pose[:3, 3]
        toward_worker = pose[:3, :3].T @ base
        directions = list(approach_directions(signs))
        if self.nominal:
            axes = directions[:3]
            for index, other, angle in product(range(3), range(3), np.deg2rad((15, 30))):
                if index != other:
                    directions.append(np.cos(angle) * axes[index] + np.sin(angle) * axes[other])
        if side_contact:
            directions = [direction for direction in directions if abs(direction[2]) < 1e-12]
        if self.continuous_feed is not None:
            directions = [np.array([0., signs[1], 0.])]
        elif self.side_wall_recess is not None:
            directions = [direction for direction in directions if direction[1] > .99]
        directions.sort(key=lambda direction: -direction @ toward_worker)
        guesses = [self.worker_positions(state) for state in (
            *self.corner_seeds.get(corner_id, ()), current, *self.station_states)]
        checked, candidates, counts = 0, [], {}
        if self.nominal:
            counts_by_stage = self.nominal_search_diagnostics.setdefault(corner_id, Counter())
            counts_by_stage['searches'] += 1
        if pen_operation is None:
            rolls = nominal_roll_order() if self.nominal else (0., np.pi / 2, np.pi, -np.pi / 2)
            local_rolls = [(Rotation.from_rotvec([0., 0., roll]).as_matrix(), None) for roll in rolls]
            combinations = product(directions, local_rolls)
        else:
            from carton_pen_operations import pen_orientation_variants
            local_rolls = tuple(pen_orientation_variants(np.eye(3), pen_operation, samples=8))
            combinations = ((direction, roll) for roll in local_rolls for direction in directions)
        surfaces = {}

        def hits_for(direction):
            direction_key = tuple(direction)
            if direction_key not in surfaces:
                if side_contact:
                    surfaces[direction_key] = self.side_contact_surfaces(corner, direction, signs)
                    counts_by_stage['directions_tested'] += 1
                    if not surfaces[direction_key]:
                        counts_by_stage['no_surface'] += 1
                    return surfaces[direction_key]
                hit = self.corner_surface(corner, direction, signs)
                hits = [] if hit is None else [hit]
                if self.nominal:
                    for inset, axis in product((.001, .002, .004), range(3)):
                        if abs(direction[axis]) > .95:
                            continue
                        target = corner.copy()
                        target[axis] -= inset * signs[axis]
                        new = first_surface(self.teacher.triangles, target, direction)
                        if new is not None and all(np.linalg.norm(new - old) > .0001 for old in hits):
                            hits.append(new)
                surfaces[direction_key] = hits
                if self.nominal:
                    counts_by_stage['directions_tested'] += 1
                    if not hits:
                        counts_by_stage['no_surface'] += 1
            return surfaces[direction_key]

        def targets():
            if not (self.nominal and pen_operation is None):
                for direction, roll in combinations:
                    for surface in hits_for(direction):
                        yield direction, roll, surface
                return
            # A millimetre of outward offset at the top rim can clear the
            # second jaw while the selected fingertip still covers the rim.
            # Check both offsets at the four coarse rolls before fine IK work.
            if signs[2] > 0 and not side_contact:
                above = np.array([0., 0., 1.])
                for roll, surface, axis in product(rolls[:4], hits_for(above)[:1], range(2)):
                    shifted = surface + .001 * signs[axis] * np.eye(3)[axis]
                    yield above, (Rotation.from_rotvec([0., 0., roll]).as_matrix(), None), shifted
            # Offer the primary surface in each direction before insets and
            # retain the coarse-to-fine wrist-roll ordering.
            for roll in rolls:
                local = (Rotation.from_rotvec([0., 0., roll]).as_matrix(), None)
                for direction in directions:
                    primary = hits_for(direction)[:1]
                    for surface in primary:
                        yield direction, local, surface
            for roll in rolls:
                local = (Rotation.from_rotvec([0., 0., roll]).as_matrix(), None)
                for direction in directions:
                    for surface in hits_for(direction)[1:]:
                        yield direction, local, surface

        max_candidates = 3 if pen_operation is None else 5
        for direction, (relative_rotation, roll_value), surface in targets():
            direction_key = (tuple(direction), tuple(relative_rotation[:, 0])) if self.continuous_feed is not None else tuple(direction)
            target_point = surface if side_contact else corner
            if counts.get(direction_key, 0) >= max_candidates:
                continue
            if self.physical and not self.nominal and np.linalg.norm(surface - corner) > .006:
                continue
            if not self.nominal and np.linalg.norm(surface - corner) + uncertainty > .007:
                continue
            travels = [self.search_travel()]
            if self.nominal:
                nominal_rotation = approach_rotation(-direction, 0.) @ relative_rotation
                pre_distance = self.probe['clearance_m'] + uncertainty
                latest = self.probe['clearance_m'] + 2 * uncertainty
                increment = self.probe['maximum_step_m']
                travels = [travel for travel in nominal_travel_grid(travels[0], latest, increment)
                           if self.nominal_contact_bound(nominal_rotation, surface + direction * (pre_distance - travel),
                                                         target_point, direction, uncertainty) <= self.tolerance]
                if not travels:
                    counts_by_stage['contact_bound'] += 1
                    continue
            outward = pose[:3, :3] @ direction
            surface_world = pose[:3, :3] @ surface + pose[:3, 3]
            pre = surface_world + outward * (self.probe['clearance_m'] + uncertainty)
            rotation = (pose[:3, :3] @ nominal_rotation if self.nominal else
                        approach_rotation(-outward, 0.) @ relative_rotation)
            clear_target = point_for_tool(rotation, pre + self.entry_distance * outward, self.tool_point)
            near_target = point_for_tool(rotation, pre, self.tool_point)
            for guess in guesses:
                if checked >= budget:
                    if self.nominal:
                        counts_by_stage['ik_budget_reached'] += 1
                    return sorted(candidates, key=lambda item: item.estimate)
                checked += 1
                if self.nominal:
                    counts_by_stage['ik_seeds'] += 1
                stage = 'clear_ik'
                try:
                    try:
                        clear = self.worker_ik(clear_target, held, guess, local=False)
                    except ValueError:
                        q = drawing.solve_near(self.teacher.problem, drawing.WORKER, held, clear_target, guess)
                        clear = dict(held, **dict(zip(WORKER_NAMES, q)))
                except ValueError:
                    if self.nominal:
                        counts_by_stage[stage] += 1
                    continue
                positions = self.worker_positions(clear)
                options = [positions] if pen_operation is None else drawing.expand_periodic_branches(
                    positions, self.worker_positions(current), self.bounds)[:2]
                for q in options:
                    if any(np.max(np.abs(q - self.worker_positions(other.clear))) < 1e-4 for other in candidates):
                        continue
                    clear = dict(held, **dict(zip(WORKER_NAMES, q)))
                    try:
                        stage = 'clear_collision'
                        self.check(clear)
                        stage = 'near_ik'
                        near = self.worker_ik(near_target, clear)
                        stage = 'near_collision'
                        self.check(near)
                        estimate = np.max(np.abs(q - self.worker_positions(current)))
                        candidate = Approach(pose, target_point, outward, rotation, pre, clear, near,
                                             uncertainty, float(estimate), roll_value)
                        for travel in travels:
                            end = point_for_tool(rotation, pre - travel * outward, self.tool_point)
                            try:
                                stage = 'deep_ik'
                                deep = self.worker_ik(end, near)
                                stage = 'deep_collision_or_contact_bound'
                                self.check(deep, candidate, intersect_allowed=True)
                                if self.nominal and self.teacher.full_check(pose, deep):
                                    counts_by_stage['nominal_tip_misses'] += 1
                                    continue
                            except ValueError as error:
                                if self.nominal:
                                    counts_by_stage[stage] += 1
                                    counts_by_stage[f'{stage}: {error}'] += 1
                                continue
                            candidate.travel_m = float(travel)
                            break
                        if candidate.travel_m is None:
                            continue
                        candidates.append(candidate)
                        if self.nominal:
                            counts_by_stage['candidates'] += 1
                        counts[direction_key] = counts.get(direction_key, 0) + 1
                    except ValueError:
                        if self.nominal:
                            counts_by_stage[stage] += 1
                        continue
                if counts.get(direction_key, 0) >= (3 if pen_operation is None else 5):
                    break
        return sorted(candidates, key=lambda item: item.estimate)

    def side_contact_surfaces(self, corner, direction, signs):
        """Sample solid wall beside the corner at the requested height."""
        if self.continuous_feed is not None:
            point = corner.copy()
            point[[0, 2]] -= signs[[0, 2]] * mirrored_wall_insets(self.continuous_rectangle, signs)
            hit = first_surface(self.teacher.triangles, point, direction)
            return [] if hit is None else [hit]
        hits = []
        for inset in (.006, .012, .020, .030, .045):
            point = corner.copy()
            point[2] -= signs[2] * self.side_contact_drop
            tangent = int(np.argmin(np.abs(direction[:2])))
            point[tangent] -= inset * signs[tangent]
            hit = first_surface(self.teacher.triangles, point, direction)
            if hit is not None:
                hits.append(hit)
        return hits

    def corner_surface(self, corner, direction, signs):
        surface = first_surface(self.teacher.triangles, corner, direction)
        if surface is not None or (self.physical and self.scene.tool.get('geometry_source') != 'nominal'):
            return surface
        # The carton has a cut-out rim. Search the seam up to 4 mm
        # inside the accepted corner region along each incident face.
        adjacent = []
        for inset, axis in product((.001, .002, .004), range(3)):
            target = corner.copy()
            target[axis] -= inset * signs[axis]
            hit = first_surface(self.teacher.triangles, target, direction)
            if hit is not None:
                adjacent.append(hit)
        return min(adjacent, key=lambda hit: np.linalg.norm(hit - corner), default=None)

    def archive_path(self, initial, target, state):
        poses = list(self.stations.values())
        indexes = [next((i for i, pose in enumerate(poses) if np.max(np.abs(pose - end)) < 1e-6), None)
                   for end in (initial, target)]
        if any(index is None for index in indexes) or indexes[0] == indexes[1]:
            return None
        begin, finish = indexes
        reverse = finish < begin
        source_ids = ('present_z_min', 'present_y_min')[min(begin, finish):max(begin, finish)]
        if reverse:
            source_ids = source_ids[::-1]
        recordings = []
        for source_id in source_ids:
            source = self.scene.archived[source_id]
            samples, values = drawing.phase_controller_arrays(source, NAMES)
            q_grid, _ = drawing._arc_length_resample(samples, values, target_step=0.02, max_knots=120)
            if reverse:
                q_grid = q_grid[::-1]
            batch = q_grid if not recordings else q_grid[1:]
            recordings.extend(batch)
        path = [state]
        progress = [dict(zip(NAMES, recordings[0]))]
        for joints in recordings[1:]:
            recording = dict(zip(NAMES, joints))
            pose = self.holder_chain.forward(recording) @ self.archive_object_inverse
            path.append(self.teacher.solve(pose, path[-1]))
            progress.append(recording)
        if np.max(np.abs(self.object_pose(path[-1]) - target)) > 1e-6:
            raise ValueError('Archive did not end at the selected held pose')
        return path, progress

    def holder_path(self, target, state):
        initial = self.object_pose(state)
        try:
            archived = self.archive_path(initial, target, state)
        except ValueError:
            archived = None
        if archived is not None:
            path, progress = archived
            return HeldPath(path, progress)
        distance = np.linalg.norm(target[:3, 3] - initial[:3, 3])
        angle = Rotation.from_matrix(initial[:3, :3].T @ target[:3, :3]).magnitude()
        if distance <= 1e-8 and angle <= 1e-8:
            return HeldPath([dict(state)])
        num = max(3, int(np.ceil(distance / .007 + angle / .035)))
        rot = Slerp([0, 1], Rotation.from_matrix([initial[:3, :3], target[:3, :3]]))
        path = [state]
        for t in np.linspace(0., 1., num + 1)[1:]:
            pose = np.eye(4)
            pose[:3, :3] = rot(t).as_matrix()
            pose[:3, 3] = (1. - t) * initial[:3, 3] + t * target[:3, 3]
            path.append(self.teacher.solve(pose, path[-1]))
        return HeldPath(path)

    def connect(self, name, state, holder_path, goal, *, detour=True):
        q0, q1 = self.worker_positions(state), self.worker_positions(goal)
        last = holder_path[-1]
        if len(holder_path) == 1 and np.max(np.abs(q0 - q1)) < 1e-8:
            return []
        # The nearby branch often connects directly. Fall back to a vetted
        # joint-space detour when the swept path around a stationary carton fails.
        variants = ((0., 1.), (0., .68), (.30, 1.)) if len(holder_path) > 1 else ((0., 1.),)
        s = np.linspace(0., 1., max(2, len(holder_path)))
        routes = []
        if holder_path.reference is not None:
            centerline = np.array([self.worker_positions(row) for row in holder_path.reference])
            for blend in (.35, .65, 1.):
                before = np.maximum(0., 1 - s / blend)
                after = np.maximum(0., 1 - (1 - s) / blend)
                routes.append(centerline + before[:, None]**2 * (q0 - centerline[0])
                              + after[:, None]**2 * (q1 - centerline[-1]))
        for begin, end in variants:
            progress = np.clip((s - begin) / (end - begin), 0, 1)
            routes.append((1 - progress[:, None]) * q0 + progress[:, None] * q1)
        rejected = []
        for route in routes:
            try:
                samples = [dict(holder_path[min(i, len(holder_path) - 1)], **dict(zip(WORKER_NAMES, q)))
                           for i, q in enumerate(route)]
                if len(samples) == 2:
                    for u in np.linspace(0., 1., 11)[1:-1]:
                        self.check(dict(state, **dict(zip(WORKER_NAMES, (1 - u) * q0 + u * q1))))
                else:
                    for knot in samples[1:-1]:
                        self.check(knot)
                return [self.group(name, samples)]
            except ValueError as error:
                rejected.append(str(error))
        if holder_path.reference is not None:
            # The reference standoffs split a difficult coupled transition
            # into loaded presentation and two free worker connectors.
            archived_states = [dict(held, **{j: saved[j] for j in WORKER_NAMES})
                               for held, saved in zip(holder_path, holder_path.reference)]
            before = self.connect(name + '_join', state, HeldPath([state]), archived_states[0], detour=detour)
            during = self.group(name + '_present', archived_states)
            after = self.connect(name + '_leave', archived_states[-1], HeldPath([archived_states[-1]]),
                                 goal, detour=detour)
            return [*before, during, *after]
        if detour and len(holder_path) == 1:
            def route_clear(pose, checked):
                self.check(checked)
                drawing._exact_min_neighbor_gap(self.teacher.problem.spheres, checked, math.inf,
                                                drawing.MIN_NEIGHBOR_GAP_M)

            model = SimpleNamespace(check=route_clear, diagnostics=[])
            positions = drawing._plan_worker_route(
                model, self.teacher.problem, self.object_pose(state), state, q0, q1)
            return [self.group(name, [dict(last, **dict(zip(WORKER_NAMES, q))) for q in positions])]
        reasons = '; '.join(dict.fromkeys(rejected))
        raise ValueError(f'No checked simultaneous connector for the held-carton transfer: {reasons}')

    def connect_cartesian(self, label, start, end):
        first, last = (self.worker_chain.forward(state) for state in (start, end))
        frames = [first[:3, :3], last[:3, :3]]
        orientation = Slerp([0., 1.], Rotation.from_matrix(frames))
        points = tuple(T[:3, :3] @ self.tool_point + T[:3, 3] for T in (first, last))
        distance = np.linalg.norm(points[1] - points[0])
        angle = Rotation.from_matrix(frames[0].T @ frames[1]).magnitude()
        count = max(3, int(np.ceil(distance / .012 + angle / .1)))
        states = [start]
        for progress in np.linspace(0., 1., count + 1)[1:]:
            position = (1. - progress) * points[0] + progress * points[1]
            target = point_for_tool(orientation(progress).as_matrix(), position, self.tool_point)
            states.append(self.worker_ik(target, states[-1]))
            self.check(states[-1])
        if np.max(np.abs(self.worker_positions(states[-1]) - self.worker_positions(end))) > 1e-7:
            raise ValueError('Straight feature path does not reach the requested joint branch')
        states[-1] = end
        return [self.group(label, states, feature_line=points)]

    def make_probe(self, corner_id, approach):
        clear, near = approach.clear, approach.near
        approach_states = [clear]
        for distance in np.linspace(self.entry_distance, 0., 7)[1:-1]:
            point = approach.pre + distance * approach.outward
            target = point_for_tool(approach.rotation, point, self.tool_point)
            approach_states.append(self.worker_ik(target, approach_states[-1]))
        approach_states.append(near)
        approach_group = self.group('approach_' + corner_id, approach_states, approach=approach)
        retreat_group = self.group('retreat_' + corner_id, approach_states[::-1], approach=approach)
        if self.continuous_feed is not None:
            probe = self.make_continuous_probe(corner_id, approach)
            return [dict(kind='motion', group=approach_group), probe, dict(kind='motion', group=retreat_group)]
        clearance = self.probe['clearance_m']
        travel = approach.travel_m if approach.travel_m is not None else self.search_travel()
        segments = max(1, math.ceil(travel / self.probe['maximum_step_m'] - 1e-10))
        states, distances, steps, bounds = [near], np.linspace(0., travel, segments + 1), [], []
        # Probe endpoints are repeatable, rest-to-rest joints. Reverse is the
        # independently audited counterpart of the exact outward controller law.
        for i, distance in enumerate(distances[1:], 1):
            position = approach.pre - distance * approach.outward
            target = point_for_tool(approach.rotation, position, self.tool_point)
            states.append(self.worker_ik(target, states[-1]))
            label = f'{corner_id}_{i:02d}'
            axial = (float(distances[i - 1]), float(distance)) if self.physical else None
            forward = self.group('probe_' + label, states[-2:], approach=approach,
                                 permitted_after=clearance - AXIAL_NUMERICAL_TOLERANCE_M,
                                 search=True, axial_endpoints=axial)
            reverse = self.group('reverse_' + label, states[-2:][::-1], approach=approach,
                                 permitted_after=clearance - AXIAL_NUMERICAL_TOLERANCE_M,
                                 search=True, axial_endpoints=None if axial is None else axial[::-1])
            steps.append(dict(forward=forward, reverse=reverse, distance_m=float(distance)))
            bounds.append(forward['qualification']['possible_contact_bound_mm'])
        if not any(bound is not None for bound in bounds):
            raise ValueError('The checked probe does not reach a qualifying corner interval')
        probe = dict(kind='probe', corner_id=corner_id, axis_world=(-approach.outward).tolist(),
                     steps=steps, corner_bounds_mm=bounds, corner_carton_m=approach.corner.tolist(),
                     T_world_carton=approach.pose.tolist(), feature_pre_world_m=approach.pre.tolist(),
                     first_possible_contact_m=clearance)
        if self.nominal:
            probe['last_possible_contact_m'] = clearance + 2 * approach.uncertainty
        if self.side_contact_drop is not None:
            offset_key = 'side_contact_below_m' if CORNERS[corner_id][2] > 0 else 'side_contact_above_m'
            probe[offset_key] = self.side_contact_drop
        if self.side_wall_recess is not None:
            probe['side_wall_recess_m'] = self.side_wall_recess
        if approach.roll_rad is not None:
            probe['tool_roll_rad'] = approach.roll_rad
        return [dict(kind='motion', group=approach_group), probe, dict(kind='motion', group=retreat_group)]

    def make_continuous_probe(self, corner_id, approach):
        from plan_probe import _carton_clearance, plan_probe

        # The stationary hold hypotheses move with the presentation.
        check_planner = copy(self)
        check_planner.scene = copy(self.scene)
        tip_offsets = self.scene.tool_cloud[:, :2] - self.tool_point[:2]
        check_planner.tolerance = float(np.linalg.norm(tip_offsets, axis=1).max()) + self.target_tolerance
        check_planner.scene.center = approach.pose
        transform = approach.pose @ np.linalg.inv(self.scene.center)
        check_planner.scene.stationary_poses = tuple(transform @ pose for pose in self.scene.stationary_poses)
        if not check_planner.scene.stationary_poses:
            check_planner.scene.stationary_poses = (approach.pose,)
        first = self.probe['clearance_m']
        last = first + 2 * approach.uncertainty
        stroke = plan_probe(self.teacher.problem, approach.near, arm=drawing.WORKER,
                            tool0_point_m=self.tool_point, direction_xyz=-approach.outward,
                            direction_frame='world', max_travel_m=self.probe['maximum_travel_m'],
                            speed_m_s=self.continuous_feed, force_threshold_n=self.probe['threshold_n'],
                            joint_limit_rad_s=self.scene.limits['joint_rad_s'], label=corner_id,
                            withdrawal_speed_m_s=self.withdrawal_feed,
                            clearance=_carton_clearance(check_planner, approach, first, True),
                            solve=self.worker_ik, expects_contact=True)
        reached = stroke['group']['qualification']['maximum_axial_travel_m']
        if reached < first + approach.uncertainty:
            raise ValueError(f'The continuous stroke stops at {1000 * reached:.1f} mm before the nominal wall')
        target = approach.pose[:3, :3] @ approach.corner + approach.pose[:3, 3]
        insets = self.teacher.dimensions[[0, 2]] / 2 - np.abs(approach.corner[[0, 2]])
        stroke.update(corner_id=corner_id, target_world_m=target.tolist(), contact_patch_radius_m=check_planner.tolerance,
                      corner_carton_m=approach.corner.tolist(), carton_pose_world=approach.pose.tolist(),
                      wall_inset_m=float(insets[1]),
                      edge_insets_m=insets.tolist(), first_possible_contact_m=first,
                      last_possible_contact_m=last)
        return stroke

    def reverse_transfer(self, group):
        duration_ns = round(group['duration_s'] * 1e9)
        duration = duration_ns / 1e9
        trajectories = {}
        for arm, trajectory in group['trajectories'].items():
            points = [
                dict(point, time=(duration_ns - round(point['time'] * 1e9)) / 1e9,
                     velocities=[-v for v in point['velocities']])
                for point in reversed(trajectory['points'])
            ]
            self.scene.envelope.check_trajectory(arm, points)
            trajectories[arm] = dict(trajectory, points=points, duration_s=duration)
        evidence = dict(group['qualification'], time_reversal_of=group['phase'])
        return dict(group, phase='return_' + group['phase'], start=group['end'], end=group['start'],
                    trajectories=trajectories, duration_s=duration, qualification=evidence)

    def poses(self, mode, corner_id, state):
        pose = self.object_pose(state)
        if self.both_sides:
            side = 1. if '_y_max_' in corner_id else -1.
            if np.allclose(side * pose[:3, 1], self.probe_outward, atol=1e-6, rtol=0.):
                return [_offset_pose(self.scene.center, np.array([0., self.facing_shift_m, 0.]))
                        if state is self.scene.start and self.facing_shift_m else pose]
            station = self.stations['upright' if side > 0 else 'turned']
            aligned = align_wall(station, side, self.probe_outward)
            return [_offset_pose(aligned, shift) for shift in (
                (0., 0., 0.), (-.025, 0., 0.), (.025, 0., 0.), (0., .025, 0.),
                (0., -.025, 0.), (0., 0., .025), (0., 0., -.025))]
        if self.facing_shift_m is not None:
            return [_offset_pose(self.scene.center, np.array([0., self.facing_shift_m, 0.]))]
        if self.scene.stationary_poses:
            return [pose]
        if mode == 'archived_turn':
            return ([self.stations['upright'], self.stations['tilted']] if '_y_max_' in corner_id else
                    [self.stations['turned']])
        variations = [pose, self.scene.center]
        variations.extend(_offset_pose(pose, np.array([dx, dy, dz]))
                          for dx, dy, dz in [(-.03, 0, 0), (0, .03, 0), (0, -.03, 0), (0, 0, .03),
                                            (0, 0, .06), (-.03, 0, .03)])
        for axis, degrees in ((2, 15), (2, -15), (0, 15), (0, -15), (2, 30), (2, -30), (0, 30), (0, -30),
                              (0, 60), (0, -60), (2, 75), (2, -75)):
            candidate = pose.copy()
            candidate[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(
                np.deg2rad(degrees) * np.eye(3)[axis]).as_matrix()
            variations.append(candidate)
        return [*variations, *self.stations.values()]

    def from_recorded_standoff(self, corner_id, state, budget):
        face = self.object_pose(state)
        side = CORNERS[corner_id][1]
        if self.both_sides and not np.allclose(side * face[:3, 1], self.probe_outward, atol=1e-6, rtol=0.):
            raise ValueError('The current wall is not presented along the common probing direction')
        station = next((q for label, q in zip(self.stations, self.station_states)
                        if np.max(np.abs(face - self.stations[label])) < 1e-6), None)
        if station is None:
            raise ValueError('No archived standoff at the current carton pose')
        canonical = dict(state, **{joint: station[joint] for joint in WORKER_NAMES})
        join = self.connect('transfer_' + corner_id + '_reset', state, HeldPath([state]), canonical)
        candidates = self.approach_candidates(corner_id, face, canonical, canonical, budget=budget)
        for candidate in candidates:
            try:
                transfer = self.connect('transfer_' + corner_id, canonical, HeldPath([canonical]),
                                        candidate.clear, detour=False)
                probe = self.make_probe(corner_id, candidate)
                return candidate, [*join, *transfer], probe
            except ValueError:
                continue
        raise ValueError('No checked approach from the recorded standoff')

    def connect_to_archived_upright(self, state):
        target = self.stations['upright']
        to_upright = self.holder_path(target, state)
        begin = dict(to_upright[-1], **{joint: self.station_states[0][joint] for joint in WORKER_NAMES})
        try:
            return begin, self.connect('transfer_to_upright', state, to_upright, begin, detour=False)
        except ValueError:
            pass
        from prepare_carton_return import home_near

        parked_home = dict(zip(WORKER_NAMES, home_near(self.worker_positions(state), self.bounds), strict=True))
        anchors = (*self.corner_seeds.get('transfer_to_upright', ()), parked_home, self.scene.start,
                   *self.station_states)
        errors = []
        for anchor in anchors:
            parked = dict(state, **{joint: anchor[joint] for joint in WORKER_NAMES})
            try:
                to_upright = self.holder_path(target, parked)
                try:
                    coupled = self.connect('transfer_to_upright', parked, to_upright, begin, detour=False)
                except ValueError:
                    idle_at_upright = to_upright[-1]
                    couple = self.connect('transfer_to_upright', parked, to_upright, idle_at_upright, detour=False)
                    join = self.connect('transfer_worker_at_upright', idle_at_upright, HeldPath([idle_at_upright]), begin)
                    coupled = [*couple, *join]
                park = self.connect('transfer_worker_before_turn', state, HeldPath([state]), parked)
                return begin, [*park, *coupled]
            except ValueError as error:
                errors.append(str(error))
                continue
        reasons = '; '.join(dict.fromkeys(errors))
        raise ValueError(f'No checked worker standoff connects to the archived upright presentation: {reasons}')

    def switch_presented_wall(self, state):
        if self.object_pose(state)[:3, 1] @ self.stations['turned'][:3, 1] > .9:
            turned = self.stations['turned']
            try:
                holders = self.holder_path(turned, state)
            except ValueError:
                return self.connect_to_archived_upright(state)
            anchors = (self.station_states[-1], state, *self.corner_seeds.get('transfer_to_upright', ()))
            for anchor in anchors:
                at_turned = dict(holders[-1], **{joint: anchor[joint] for joint in WORKER_NAMES})
                try:
                    join = self.connect('transfer_to_turned_standoff', state, holders, at_turned)
                    upright, transfer = self.connect_to_archived_upright(at_turned)
                    return upright, [*join, *transfer]
                except ValueError:
                    continue
        return self.connect_to_archived_upright(state)

    def route(self, mode, order, budget, progress=None, *, prefix=None, initial_state=None):
        begun = time.monotonic()
        checked_before, ik_before = self.audit_samples, self.ik_calls
        sequence, completed, presentations, rejected, transfers = [], [], [], [], []
        state = self.scene.start if initial_state is None else dict(self.scene.start, **initial_state)
        if prefix is not None:
            if (self.physical or prefix['mode'] != mode or not self.binding['recipe_sha256']
                    or prefix.get('binding') != self.binding):
                raise ValueError('A preview checkpoint requires the same virtual route, model, speed and recipe')
            completed = list(prefix['corner_ids'])
            sequence = list(prefix['sequence'])
            if not completed or completed != list(order)[:len(completed)]:
                raise ValueError('The preview checkpoint differs from the requested corner order')
            nominal = list(preview_groups(sequence))
            if any(nominal[0]['start'][j] != state[j] for j in NAMES):
                raise ValueError('The preview checkpoint differs from the archived held start')
            transfers = [group for group in nominal if group['phase'].startswith('transfer_')]
            presentations = [self.object_pose(group['end']).tolist() for group in transfers
                             if set(group['arms']) & set(drawing.HOLDERS)]
            state = nominal[-1]['end']
        for cid in order[len(completed):]:
            chosen = None
            visited = []
            begin, presentation = state, []
            wall_change = bool(completed and cid.split('_')[3] != completed[-1].split('_')[3])
            if self.both_sides and wall_change:
                try:
                    begin, presentation = self.switch_presented_wall(state)
                except ValueError as exc:
                    rejected.append([cid, -1, 'wall_switch', str(exc)])
                    break
            for pose_index, pose in enumerate(self.poses(mode, cid, state)):
                if any(np.max(np.abs(pose - p)) < 1e-8 for p in visited):
                    continue
                visited.append(pose)
                try:
                    holders = self.holder_path(pose, begin)
                except ValueError as exc:
                    rejected.append([cid, pose_index, 'holders', str(exc)])
                    continue
                candidates = self.approach_candidates(cid, pose, holders[-1], begin, budget=budget)
                if not candidates:
                    rejected.append([cid, pose_index, 'approach', 'No reachable collision-free approach in budget'])
                checked_probes = {}
                detour_limit = 2 if self.continuous_feed is not None else 1
                for allow_detour in (False, True):
                    choices = candidates
                    if allow_detour:
                        if self.continuous_feed is not None:
                            choices = [candidate for candidate in candidates if checked_probes.get(id(candidate))]
                        choices = choices[:detour_limit]
                    for approach in choices:
                        if allow_detour and len(holders) > 1 and holders.reference is None:
                            break
                        if self.continuous_feed is not None and id(approach) not in checked_probes:
                            try:
                                checked_probes[id(approach)] = self.make_probe(cid, approach)
                            except ValueError as exc:
                                rejected.append([cid, pose_index, 'probe', str(exc)])
                                checked_probes[id(approach)] = None
                                continue
                        try:
                            transfer = self.connect('transfer_' + cid, begin, holders, approach.clear,
                                                    detour=allow_detour)
                            probe = checked_probes.get(id(approach)) or self.make_probe(cid, approach)
                        except ValueError as exc:
                            rejected.append([cid, pose_index, 'controller', str(exc)])
                            continue
                        chosen = (approach, [*presentation, *transfer], probe)
                        break
                    if chosen:
                        break
                if chosen:
                    break
            if not chosen:
                try:
                    chosen = self.from_recorded_standoff(cid, state, budget)
                except ValueError as exc:
                    rejected.append([cid, -1, 'recorded_standoff', str(exc)])
                    break
            approach, transfer, probe = chosen
            if any(len(group['arms']) > 1 for group in transfer):
                presentations.append(approach.pose.tolist())
            sequence.extend(dict(kind='motion', group=group) for group in transfer)
            transfers.extend(transfer)
            sequence.extend(probe)
            state = approach.clear
            completed.append(cid)
            print(f'{mode}: qualified {cid} ({len(completed)}/{len(order)})', flush=True)
            if progress is not None:
                progress(mode, list(completed), sequence)
        keep_presentation = self.facing_shift_m is not None
        returned = False
        if completed and not keep_presentation:
            try:
                try:
                    if mode == 'archived_turn':
                        return_groups = [self.reverse_transfer(group) for group in reversed(transfers)]
                    else:
                        return_groups = self.connect('return_upright', state, self.holder_path(self.scene.center, state),
                                                     self.scene.start)
                    expected = return_groups[-1]['end'] if return_groups else state
                    if max(abs(expected[j] - self.scene.start[j]) for j in NAMES) > 1e-6:
                        raise ValueError('Direct return does not reproduce the initial joint state')
                except ValueError as exc:
                    rejected.append(['return_upright', -1, 'direct_return', str(exc)])
                    # A corner probe and its retreat close at the same standoff.
                    # Reversing the collision-checked transfers therefore
                    # returns along the exact same swept geometry.
                    return_groups = [self.reverse_transfer(group) for group in reversed(transfers)]
                sequence.extend(dict(kind='motion', group=group) for group in return_groups)
                expected = return_groups[-1]['end'] if return_groups else state
                returned = bool(max(abs(expected[j] - self.scene.start[j]) for j in NAMES) <= 1e-6)
            except ValueError as exc:
                rejected.append(['return_upright', -1, 'controller', str(exc)])
        proof = dict(mode=mode, complete=completed == list(order) and (keep_presentation or returned), corner_ids=completed,
                     requested_order=list(order),
                     upright_return=returned, nominal_duration_s=sum(g['duration_s'] for g in preview_groups(sequence)),
                     holder_transfers=sum(bool(set(group['arms']) & set(drawing.HOLDERS))
                                          for group in preview_groups(sequence)),
                     controller_samples=self.audit_samples - checked_before, ik_calls=self.ik_calls - ik_before,
                     planning_s=time.monotonic() - begun, rejected=rejected, presentation_poses=presentations,
                    resumed_virtual_checkpoint=prefix is not None)
        proof['minimum_neighbor_gap_m'] = min(
            (group['qualification']['minimum_neighbor_gap_m'] for group in preview_groups(sequence)), default=None)
        if self.nominal:
            proof['approach_diagnostics'] = {corner: dict(self.nominal_search_diagnostics.get(corner, {}))
                                             for corner in order}
        return proof, sequence


def preview_model(scene, directory):
    from uwa_cell_tasks.reviewed_carton import preview_model as portable_preview
    path = portable_preview(scene.teacher.problem, directory)
    root = ET.parse(path).getroot()
    link = root.find(f"link[@name='{drawing.WORKER}_tool0']")
    visual = ET.SubElement(link, 'visual', name='corner_contact_feature')
    offset = ' '.join(map(str, scene.tool['tool0_point_m']))
    ET.SubElement(visual, 'origin', xyz=offset)
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'sphere', radius='.003')
    ET.SubElement(ET.SubElement(visual, 'material', name='corner_contact_feature'), 'color', rgba='0 0.9 1 1')
    return ET.tostring(root, encoding='unicode')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recipe', type=Path, help='Use the default recipe for the selected tool unless overridden')
    parser.add_argument('--reference', type=Path, default=DEFAULT_REFERENCE)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scope', choices=('all', 'first', 'facing'), default='all')
    parser.add_argument('--facing-shift-mm', type=float, default=0., help='Translate the held carton rearward once')
    parser.add_argument('--continuous', action='store_true', help='Use the normal directional probe at the four facing targets')
    parser.add_argument('--withdrawal-speed-mm-s', type=float,
                        help='Override the continuous withdrawal feed. Defaults to twice the approach speed.')
    parser.add_argument('--mode', choices=('both', 'archived_turn', 'pose_search'), default='both')
    parser.add_argument('--bind-held-run', type=Path)
    parser.add_argument('--snapshot-file', type=Path)
    parser.add_argument('--carton-observation', type=Path, help='Use a current carton-center observation for this measured hold')
    parser.add_argument('--repeat-from', type=Path)
    tool_options = parser.add_mutually_exclusive_group()
    tool_options.add_argument('--tool-profile', type=Path)
    tool_options.add_argument('--nominal-gripper', action='store_true',
                              help='Preview a first contact using the closed CAD gripper and nominal corners.')
    parser.add_argument('--nominal-finger', choices=('left', 'right', 'both'))
    parser.add_argument('--layout', type=Path)
    parser.add_argument('--supported-preview', action='store_true',
                        help='Plan a model-only upper corner with stationary holders and supports underneath.')
    parser.add_argument('--qualified-route', type=Path, help='Re-evaluate a content-bound offline virtual corner route')
    parser.add_argument('--qualified-route-sha256')
    parser.add_argument('--speed-percent', type=float, default=drawing.START_PERCENT)
    parser.add_argument('--ik-attempts-per-pose', type=int, default=112)
    parser.add_argument('--corner-seed-plan', type=Path, action='append', default=[],
                        help='Reuse static arm positions from a previous plan as IK seeds')
    args = parser.parse_args()
    if args.withdrawal_speed_mm_s is not None and not args.continuous:
        parser.error('--withdrawal-speed-mm-s requires --continuous.')
    if args.repeat_from and (not args.bind_held_run or not args.snapshot_file):
        parser.error('--repeat-from requires the original lift and a motion snapshot')
    if args.ik_attempts_per_pose < 1:
        parser.error('--ik-attempts-per-pose must be positive')
    if bool(args.qualified_route) != bool(args.qualified_route_sha256):
        parser.error('Supply the qualified route and its SHA-256 together')
    if args.qualified_route and (args.scope != 'all' or args.bind_held_run or args.snapshot_file or args.tool_profile):
        parser.error('A qualified route replay requires the archived virtual eight-corner case')
    if args.nominal_gripper and args.scope == 'all' and not args.continuous:
        parser.error('The nominal-gripper pilot requires --scope first or facing.')
    if args.scope == 'facing' and not args.nominal_gripper:
        parser.error('The facing side uses the nominal closed-gripper geometry.')
    if args.facing_shift_mm and (args.scope != 'facing' and not args.continuous or not 0 < args.facing_shift_mm <= 100):
        parser.error('A facing shift must be a rearward translation of at most 100 mm.')
    if args.continuous and (args.scope == 'first' or not args.nominal_gripper):
        parser.error('Continuous corner probing requires the nominal gripper and a wall scope.')
    if args.supported_preview and not (args.nominal_gripper and args.bind_held_run and args.repeat_from):
        parser.error('The supported preview requires a nominal first-corner plan with a measured repeated grip.')
    physical = args.nominal_gripper or args.tool_profile is not None
    if args.recipe is None:
        args.recipe = DEFAULT_NOMINAL_RECIPE if args.nominal_gripper else (
            DEFAULT_PHYSICAL_RECIPE if physical else DEFAULT_RECIPE)
    recipe = read_recipe(args.recipe, physical=physical, nominal=args.nominal_gripper)
    if args.nominal_gripper:
        finger = args.nominal_finger or ('both' if recipe.get('side_contact_radius_m') else 'right')
        tool = dict(kind='closed_gripper', geometry_source='nominal', contact_link=PHYSICAL_LINKS[finger == 'right'])
        if finger == 'both':
            tool['contact_links'] = list(PHYSICAL_LINKS)
    else:
        tool = read_tool(args.tool_profile)
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    scene = build_scene(out, args.reference, tool, args.speed_percent, lift=args.bind_held_run,
                        snapshot=args.snapshot_file, repeat=args.repeat_from,
                        layout_path=args.layout, supported_preview=args.supported_preview)
    if args.carton_observation:
        if not args.snapshot_file:
            parser.error('--carton-observation requires the snapshot from the same held pose.')
        observation = json.loads(args.carton_observation.read_bytes())
        if observation.get('snapshot_sha256') != drawing.sha256_file(args.snapshot_file):
            raise ValueError('The carton observation and the measured hold snapshot differ.')
        bind_carton_observation(scene, observation)
    elif recess := recipe.get('side_wall_recess_m'):
        apply_side_wall_recess(scene, recess)
    continuous_feed = None
    if args.continuous:
        from plan_probe import _distance_floor
        from tactile_probing import SPEED_PRESETS_MM_S

        rectangle = recipe.get('continuous_rectangle_m')
        preset = recipe.get('continuous_speed_preset', 'slow')
        if (not valid_wall_rectangle(rectangle, scene.teacher.dimensions)
                or not isinstance(preset, str) or preset not in SPEED_PRESETS_MM_S):
            parser.error('Continuous corner probing requires a valid wall inset and feed preset.')
        continuous_feed = SPEED_PRESETS_MM_S[preset] / 1000
        _distance_floor(scene.teacher.collision)
        _distance_floor(scene.teacher.held_model)
    corner_seeds = {}
    for path in args.corner_seed_plan:
        reference = json.loads(path.read_text())
        if reference.get('model_identity') != scene.identity or not reference.get('qualified'):
            raise ValueError('The corner IK seed plan must be qualified on the same cell model.')
        for entry in reference['sequence']:
            if entry['kind'] == 'motion':
                phase = entry['group']['phase']
                if phase.startswith('approach_') or phase == 'transfer_to_upright':
                    corner = phase.removeprefix('approach_')
                    corner_seeds.setdefault(corner, []).append(entry['group']['start'])
    planner = CornerPlanner(scene, recipe, drawing.sha256_file(args.recipe), continuous_feed=continuous_feed,
                            facing_shift_m=args.facing_shift_mm / 1000 if args.scope == 'facing' or args.continuous else None,
                            both_sides=args.continuous and args.scope == 'all', corner_seeds=corner_seeds,
                            withdrawal_speed_m_s=None if args.withdrawal_speed_mm_s is None else args.withdrawal_speed_mm_s / 1000)
    order = recipe['corner_order'] if args.scope == 'all' else recipe['corner_order'][:4 if args.scope == 'facing' else 1]
    if args.scope == 'facing' or args.continuous:
        order = [order[index] for index in (1, 3, 2, 0)] + order[4:]
    if planner.both_sides and planner.initial_wall == 'min':
        order = order[4:] + order[:4]
    modes = ('archived_turn', 'pose_search') if args.mode == 'both' else (args.mode,)
    if (args.scope != 'all' or args.continuous) and args.mode == 'both':
        modes = ('pose_search',)
    orders = [order]
    if args.continuous and len(order) >= 4:
        orders.append([order[index] for index in (0, 1, 3, 2)] + order[4:])
    if args.scope == 'first' and tool['kind'] == 'closed_gripper':
        orders = [[corner] for corner in recipe['corner_order'][:4] if corner in tool['corners']]
        if args.supported_preview or recipe.get('side_contact_below_m') is not None:
            orders = [item for item in orders if item[0].endswith('z_max')]
        if not orders:
            raise ValueError('The physical profile needs at least one left-side corner')
    def progress(mode, completed, sequence):
        write_artifact(out / 'progress.json', dict(
            robot_commands_sent=False, executable=False, mode=mode, corner_ids=completed,
            binding=planner.binding, sequence=sequence,
        ))

    def qualify_operation(proof, sequence):
        if planner.physical:
            return proof, sequence
        operation = resolve_pen_operation('seek_contact')
        def check_stationary(boundary, begin, finish):
            label = 'transfer_' + order[boundary] if boundary < min(4, len(order)) else 'return_operation_handoff'
            try:
                return planner.connect_cartesian(label, begin, finish)
            except ValueError:
                groups = planner.connect(label, begin, HeldPath([begin]), finish, detour=False)
                for group in groups:
                    group['qualification']['connector'] = 'joint_line'
                return groups

        try:
            return improve_corner_prefix(
                planner, proof, sequence, operation, names=NAMES, worker_names=WORKER_NAMES,
                check_stationary=check_stationary, ik_budget=min(args.ik_attempts_per_pose, 112),
            )
        except ValueError as error:
            if not proof['complete']:
                raise
            duration = proof['nominal_duration_s']
            report = {key: operation[key] for key in ('asset_id', 'operation', 'asset_revision')}
            report.update(selection='reference_retained', reason=str(error),
                          selected_duration_s=duration, reference_duration_s=duration)
            return dict(proof, operation_planning=report), sequence

    results = []
    if args.qualified_route:
        reference = load_qualified_reference(args.qualified_route, args.qualified_route_sha256, planner, order, NAMES)
        results.append(qualify_operation(*reference))
        write_results(out, planner, args, recipe, tool, scene, results, render=True)
    else:
        for order in orders:
            for mode in modes:
                original = planner.route(mode, order, args.ik_attempts_per_pose, progress)
                # Preserve an already qualified sequence if the extra search
                # is interrupted before the first usable preview is written.
                if args.scope == 'all' and original[0]['complete'] and not any(p['complete'] for p, _ in results):
                    write_results(out, planner, args, recipe, tool, scene, [*results, original], render=True)
                results.append(qualify_operation(*original))
                if args.scope == 'all':
                    write_results(out, planner, args, recipe, tool, scene, results, render=True)
            if (args.scope == 'first' or args.continuous) and any(proof['complete'] for proof, _ in results):
                break
    if args.scope != 'all':
        write_results(out, planner, args, recipe, tool, scene, results, render=True)
    (out / 'progress.json').unlink(missing_ok=True)


def write_artifact(path, payload):
    temp = path.with_suffix('.tmp')
    drawing.write_json(temp, payload)
    temp.replace(path)


def retime_continuous_transfers(sequence, scene):
    from uwa_cell_tasks.directional_probe import envelope

    frames = dict.fromkeys(drawing.HOLDERS, (0., 0., 0.))
    frames[drawing.WORKER] = scene.tool['tool0_point_m']
    limits = scene.limits
    bounds = {arm: envelope(scene.teacher.problem, arm, point, limits['joint_rad_s'], limits['tcp_m_s'])
              for arm, point in frames.items()}
    for entry in sequence:
        if entry['kind'] != 'motion':
            continue
        group = entry['group']
        original = group['trajectories']
        trajectories = original
        scale = 1.
        for _ in range(8):
            extra = max(bounds[arm].time_scale(arm, trajectory['points']) for arm, trajectory in trajectories.items())
            if extra <= 1. + 1e-10:
                break
            scale *= extra
            trajectories = {}
            for arm, trajectory in original.items():
                points = [dict(time=round(point['time'] * scale * 1e9) / 1e9, positions=point['positions'],
                               velocities=(np.asarray(point['velocities']) / scale).tolist(),
                               accelerations=(np.asarray(point['accelerations']) / scale**2).tolist())
                          for point in trajectory['points']]
                trajectories[arm] = dict(trajectory, points=points, duration_s=points[-1]['time'])
        else:
            raise ValueError(f"{group['phase']}: unable to preserve the transfer within the continuous probe limits")
        group.update(trajectories=trajectories, duration_s=max(t['duration_s'] for t in trajectories.values()))


def write_results(out, planner, args, recipe, tool, scene, results, *, render):
    qualified = [(proof, seq) for proof, seq in results if proof['complete']]
    winner, sequence = min(qualified, key=lambda result: result[0]['nominal_duration_s']) if qualified else max(
        results, key=lambda result: len(result[0]['corner_ids']))
    if args.continuous and qualified:
        retime_continuous_transfers(sequence, scene)
        winner['nominal_duration_s'] = sum(group['duration_s'] for group in preview_groups(sequence))
    executable = bool(qualified and not args.supported_preview and (args.scope in ('first', 'facing') or args.continuous) and args.bind_held_run
                      and args.snapshot_file and tool['kind'] == 'closed_gripper')
    groups = list(preview_groups(sequence))
    object_preview = [dict(phase=g['phase'], start=planner.object_pose(g['start']).tolist(),
                           end=planner.object_pose(g['end']).tolist()) for g in groups]
    preview_start = dict(scene.start, **scene.teacher.nominal_jaws)
    corner_from_center = planner.object_pose(scene.start) @ scene.teacher.inv_center
    attachment = dict(arm=drawing.HOLDERS[0], T_tool0_carton=(
        planner.inverse_grasp @ scene.teacher.inv_center).tolist())
    preview_carton = dict(T_world_object=corner_from_center.tolist(), shell_boxes=scene.shell_boxes,
                          attachment=attachment)
    plan = dict(schema_version=1, kind='carton_corner_contact', task='carton_corner_contact',
                scope=args.scope, executable=executable, success=winner['complete'],
                qualified=winner['complete'], corner_ids=winner['corner_ids'],
                robot_commands_sent=False, start={j: scene.start[j] for j in NAMES},
                end=groups[-1]['end'] if groups else {j: scene.start[j] for j in NAMES},
                model_identity=scene.identity, grasp_binding=scene.binding, speed_percent=args.speed_percent,
                recipe_sha256=drawing.sha256_file(args.recipe), tool_profile=tool, limits=scene.limits,
                proof=dict(winner, reference_sha256=scene.reference_sha256),
                probe_settings=recipe['probe'], corner_order=winner['requested_order'], recipe_corner_order=recipe['corner_order'],
                corner_tolerance_m=recipe['corner_tolerance_m'], sequence=sequence,
                duration_s=winner['nominal_duration_s'],
                reason=None if winner['complete'] else
                'No complete controller-checked route in the search budget. See the pose and corner rejections.',
                preview=dict(start=preview_start, robot_description=preview_model(scene, out),
                             carton=preview_carton, duration_s=winner['nominal_duration_s'], carton_poses=object_preview))
    if 'operation_planning' in winner:
        plan['operation_planning'] = winner['operation_planning']
    if planner.tolerance != recipe['corner_tolerance_m']:
        plan['side_contact_radius_m'] = planner.tolerance
    if args.continuous and qualified:
        from uwa_cell_tasks.directional_probe import SCHEMA, validate_probe_plan

        first = next(entry for entry in sequence if entry['kind'] == 'probe')
        plan.update(schema=SCHEMA, task='directional_probe', arm=drawing.WORKER, holders=list(drawing.HOLDERS),
                    axis_world=first['axis_world'], tool0_point_m=tool['tool0_point_m'], shared_wall_axis=True,
                    settings=dict(max_travel_m=recipe['probe']['maximum_travel_m'], speed_m_s=planner.continuous_feed,
                                  withdrawal_speed_m_s=planner.withdrawal_feed,
                                  speed_preset=recipe.get('continuous_speed_preset', 'slow'),
                                  force_threshold_n=recipe['probe']['threshold_n'], repetitions=len(winner['corner_ids'])))
        plan['preview']['groups'] = groups
        validate_probe_plan(plan, scene.teacher.problem)
    write_artifact(out / 'benchmark.json', dict(
        schema_version=1, recipe_sha256=plan['recipe_sha256'], reference_sha256=scene.reference_sha256,
        bounds=scene.limits, corner_order=winner['requested_order'], selected=winner['mode'],
        routes=[proof for proof, _ in results],
    ))
    write_artifact(out / 'plan.json', plan)
    if render:
        write_viewer(out / 'viewer.html', plan, scene)
    print(f'{winner["mode"]}: {len(winner["corner_ids"])}/{len(winner["requested_order"])} corners,'
          f" upright_return={winner['upright_return']}, executable={executable}", flush=True)


if __name__ == '__main__':
    main()
