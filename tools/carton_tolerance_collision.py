"""Conservative separation bounds for the offline carton tolerance experiment.

The bounds address the collision geometry and allowed contacts in the two
archived scenes. They use directional support of whole bodies, so a change
of closest features anywhere in the interval does not invalidate the bound.
"""

from dataclasses import dataclass
from itertools import combinations
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.distance import cdist

from uwa_cell_control.scan_separation import Body
from uwa_cell_control.view_geometry import VisibilityModel, origin
from uwa_cell_motion.common import PAIRS
from uwa_cell_motion.geometry import sphere_aabb

from plan_carton_drawing_1to1 import (FIXED_GRIP_ROTATION_RAD, FIXED_GRIP_TRANSLATION_M,
                                     HOLDERS, MIN_NEIGHBOR_GAP_M)


CARTON_LINK = 'air_demo_carton'
FLOOR_LINK = 'calibration_floor'
FLOOR_Z_M = -0.003
# Pay for floating-point FK, support and subtraction on the meter-scale model.
NUMERICAL_RESERVE_M = 1e-8


def allowed_contact(model, first, second):
    present, rule = model.scene.allowed_collision_matrix.get_entry(first, second)
    return present and rule == 'ALWAYS'


@dataclass(frozen=True)
class Separation:
    reserve: float
    pair: tuple[str, str]


def nearest_simplex_point(points):
    """Return a closest candidate and the face whose affine hull contains it."""
    best = points[[0]]
    nearest = points[0]
    squared = float(nearest @ nearest)
    for count in range(1, min(4, len(points)) + 1):
        for indices in combinations(range(len(points)), count):
            face = points[list(indices)]
            affine = (face[1:] - face[0]).T
            if count == 1:
                candidate = face[0]
            else:
                coefficients, *_ = np.linalg.lstsq(affine, -face[0], rcond=1e-12)
                if min(float(coefficients.min()), 1 - float(coefficients.sum())) < -1e-10:
                    continue
                candidate = face[0] + affine @ coefficients
            distance = float(candidate @ candidate)
            if distance < squared:
                best, nearest, squared = face, candidate, distance
    return best, nearest


class SceneBounds:
    """Lower bounds between each unmasked pair in one archived MoveIt scene."""

    def __init__(self, model, names, dimensions):
        self.fk = VisibilityModel(model.description, ())
        root = ET.fromstring(model.description)
        parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
        joints = {joint.get('name'): joint for joint in parents.values()}
        origins = {name: origin(joint.find('origin')) for name, joint in joints.items()}
        indices = {name: index for index, name in enumerate(names)}
        self.bodies, self.paths, radii = [], [], []
        self.carton_offset = np.eye(4)
        self.carton_offset[:3, 3] = -np.asarray(dimensions) / 2
        self.carton_radius = 0.0

        def path_to(link):
            path = []
            while link != 'world':
                joint = parents[link]
                path.insert(0, joint)
                link = joint.find('parent').get('link')
            return path

        def dependency(joint):
            mimic = joint.find('mimic')
            if mimic is None:
                return joint.get('name'), 1.0
            source, coefficient = dependency(joints[mimic.get('joint')])
            return source, coefficient * float(mimic.get('multiplier', '1'))

        def motion_radii(path, body_radius):
            bound = np.zeros(len(names))
            for i, joint in enumerate(path):
                source, coefficient = dependency(joint)
                if source not in indices:
                    continue
                kind = joint.get('type')
                axis = joint.find('axis')
                scale = max(1.0, np.linalg.norm(np.fromstring(axis.get('xyz'), sep=' '))) if axis is not None else 1.0
                radius = 1.0
                if kind in ('revolute', 'continuous'):
                    radius = body_radius
                    for child in path[i + 1:]:
                        radius += np.linalg.norm(origins[child.get('name')][:3, 3])
                        if child.get('type') == 'prismatic':
                            limits = child.find('limit')
                            radius += max(abs(float(limits.get(key))) for key in ('lower', 'upper'))
                elif kind != 'prismatic':
                    raise ValueError(f'Unsupported moving joint in collision scene: {source}')
                bound[indices[source]] += abs(coefficient) * radius * scale
            return bound

        for link in root.findall('link'):
            label = link.get('name')
            path = path_to(label)
            for index, element in enumerate(link.findall('collision')):
                body = Body('', label, index, element, lambda radius: motion_radii(path, radius))
                self.bodies.append(body)
                self.paths.append(tuple(joint.get('name') for joint in path))
                radii.append(body.radii)
                if label == CARTON_LINK:
                    transform = self.carton_offset @ body.fixed
                    local = body.visual_vertices @ transform[:3, :3].T + transform[:3, 3]
                    self.carton_radius = max(self.carton_radius, float(np.linalg.norm(local, axis=1).max()))

        if not self.bodies:
            raise ValueError('The collision scene has no bodies')
        self.body_radii = np.asarray(radii)
        self.floor = np.asarray([
            index for index, body in enumerate(self.bodies)
            if not allowed_contact(model, body.link, FLOOR_LINK)
        ], dtype=int)
        pairs, pair_radii = [], []
        # A common serial-chain prefix is one rigid transform on both bodies.
        # The canceled joints are ordinary UR joints, never finger mimic sources.
        common_sources = {name: index for name, index in indices.items()
                          if not name.endswith('_knuckle_joint')}
        for left, right in combinations(range(len(self.bodies)), 2):
            first, second = self.bodies[left].link, self.bodies[right].link
            if first == second or allowed_contact(model, first, second):
                continue
            bound = self.body_radii[left] + self.body_radii[right]
            for a, b in zip(self.paths[left], self.paths[right]):
                if a != b:
                    break
                if a in common_sources:
                    bound[common_sources[a]] = 0.0
            pairs.append((left, right))
            pair_radii.append(bound)
        self.carton = np.asarray([body.link == CARTON_LINK for body in self.bodies])
        self.fixed = np.asarray([body.fixed for body in self.bodies])
        self.labels = tuple(body.link for body in self.bodies)
        self.group_labels = list(dict.fromkeys(self.labels))
        group_id = {label: i for i, label in enumerate(self.group_labels)}
        groups = np.array([group_id[label] for label in self.labels])
        self.group_start = np.r_[0, 1 + np.flatnonzero(np.diff(groups))]
        left, right = np.asarray(pairs, dtype=int).reshape((-1, 2)).T
        pair_group = len(self.group_labels) * groups[left] + groups[right]
        order = np.argsort(pair_group, kind='stable')
        self.left, self.right = left[order], right[order]
        self.pair_radii = np.asarray(pair_radii).reshape((len(pairs), len(names)))[order]
        self.carton_pair = self.carton[self.left] | self.carton[self.right]
        pair_start = (np.r_[0, 1 + np.flatnonzero(np.diff(pair_group[order]))]
                      if pairs else np.empty(0, dtype=int))
        self.pair_start = np.r_[pair_start, len(pairs)]
        self.group_left = groups[self.left[pair_start]]
        self.group_right = groups[self.right[pair_start]]
        self.group_radii = np.maximum.reduceat(self.pair_radii, pair_start, axis=0)
        self.group_carton = self.carton_pair[pair_start]
        self.static_group = (~np.any(self.group_radii, axis=1)) & ~self.group_carton
        self.dynamic_groups = np.flatnonzero(~self.static_group)
        self.static_clearance = None
        self.axis_cache = {}
        self.mesh_axes = {}

        # World AABBs are generated in a batch. Mesh and box support is exact
        # on transformed full-geometry vertices (including the hull boundary).
        self.vertex_bodies = np.asarray([i for i, b in enumerate(self.bodies)
                                         if b.kind in ('mesh', 'box')], dtype=int)
        points = [self.bodies[i].vertices for i in self.vertex_bodies]
        self.vertices = np.concatenate(points) if points else np.empty((0, 3))
        self.vertex_offsets = np.cumsum([len(group) for group in points], dtype=int)
        if points:
            self.vertex_offsets -= np.asarray([len(group) for group in points])
        self.vertex_owner = np.repeat(self.vertex_bodies, [len(group) for group in points]).astype(int)
        self.spheres = np.asarray([i for i, b in enumerate(self.bodies) if b.kind == 'sphere'], dtype=int)
        self.sphere_radii = np.asarray([self.bodies[i].radius for i in self.spheres])
        self.cylinders = np.asarray([i for i, b in enumerate(self.bodies) if b.kind == 'cylinder'], dtype=int)
        self.cylinder_radii = np.asarray([self.bodies[i].radius for i in self.cylinders])
        self.cylinder_lengths = np.asarray([self.bodies[i].half_length for i in self.cylinders])

    def _aabbs(self, transforms):
        rotations = transforms[:, :3, :3]
        centers = transforms[:, :3, 3]
        minima, maxima = centers.copy(), centers.copy()
        vertex_world = (np.einsum('nij,nj->ni', rotations[self.vertex_owner], self.vertices)
                        + centers[self.vertex_owner])
        minima[self.vertex_bodies] = np.minimum.reduceat(vertex_world, self.vertex_offsets, axis=0)
        maxima[self.vertex_bodies] = np.maximum.reduceat(vertex_world, self.vertex_offsets, axis=0)
        minima[self.spheres] -= self.sphere_radii[:, None]
        maxima[self.spheres] += self.sphere_radii[:, None]
        cylinder_rotations = rotations[self.cylinders]
        extent = (self.cylinder_radii[:, None] * np.linalg.norm(cylinder_rotations[:, :, :2], axis=2)
                  + self.cylinder_lengths[:, None] * np.abs(cylinder_rotations[:, :, 2]))
        minima[self.cylinders] -= extent
        maxima[self.cylinders] += extent
        return minima, maxima

    def _projected_gap(self, left, right, frames, transforms, reserve, length_axis):
        first = transforms[left, :3, :3].T
        second = transforms[right, :3, :3].T
        shift = transforms[left, :3, 3] - transforms[right, :3, 3]

        def largest_gap(directions):
            norm = np.linalg.norm(directions, axis=1)
            nonzero = norm > 1e-10
            directions = directions[nonzero] / norm[nonzero, None]
            lo1, hi1 = self.bodies[left].support(frames, directions)
            lo2, hi2 = self.bodies[right].support(frames, directions)
            gaps = np.maximum(lo1 - hi2, lo2 - hi1)
            if length_axis is not None:
                gaps -= np.abs(np.einsum('ij,j->i', directions, length_axis))
            best = int(np.argmax(gaps))
            return float(gaps[best]), directions[best]

        cached = self.axis_cache.get((left, right))
        if cached is not None:
            gap, _ = largest_gap((cached @ first)[None, :])
            if gap > reserve:
                return gap
        directions = np.vstack((first, second, shift, np.cross(first[:, None], second).reshape(-1, 3)))
        gap, axis = largest_gap(directions)
        if gap <= reserve:
            mesh_directions = []
            for index, basis in ((left, first), (right, second)):
                if self.bodies[index].kind != 'mesh':
                    continue
                if index not in self.mesh_axes:
                    try:
                        normals = ConvexHull(self.bodies[index].vertices).equations[:, :3]
                    except QhullError:
                        normals = np.empty((0, 3))
                    self.mesh_axes[index] = np.unique(np.round(normals, decimals=7), axis=0)
                if len(self.mesh_axes[index]):
                    mesh_directions.append(self.mesh_axes[index] @ basis)
            if mesh_directions:
                candidate, candidate_axis = largest_gap(np.concatenate(mesh_directions))
                if candidate > gap:
                    gap, axis = candidate, candidate_axis
        if gap <= reserve:
            for direction in self._refined_directions(left, right, transforms, axis, length_axis):
                candidate, candidate_axis = largest_gap(direction[None, :])
                if candidate > gap:
                    gap, axis = candidate, candidate_axis
                if gap > reserve:
                    break
        self.axis_cache[left, right] = axis @ first.T
        return gap

    def _refined_directions(self, left, right, transforms, initial, length_axis):
        """Search Minkowski support directions, then let the caller verify them."""
        def extreme(index, direction):
            body = self.bodies[index]
            transform = transforms[index]
            local = transform[:3, :3].T @ direction
            if body.kind in ('mesh', 'box'):
                point = body.vertices[int(np.argmax(body.vertices @ local))]
            elif body.kind == 'sphere':
                point = body.radius * local / np.linalg.norm(local)
            else:
                radial = float(np.linalg.norm(local[:2]))
                point = np.r_[local[:2] * (body.radius / radial) if radial else [0., 0.],
                              np.copysign(body.half_length, local[2])]
            return transform[:3, :3] @ point + transform[:3, 3]

        def support(direction):
            point = extreme(left, direction) - extreme(right, -direction)
            if length_axis is not None and direction @ length_axis != 0:
                point += np.copysign(1., direction @ length_axis) * length_axis
            return point

        simplex = support(initial)[None, :]
        closest = simplex[0]
        for _ in range(12):
            norm = float(np.linalg.norm(closest))
            if norm < 1e-10:
                return
            direction = closest / norm
            yield direction
            point = support(-direction)
            if norm - point @ direction < NUMERICAL_RESERVE_M:
                return
            simplex, closest = nearest_simplex_point(np.vstack((simplex, point)))

    def evaluate(self, positions, excursion, carton_pose, translation, rotation, length_shift, length_radius):
        frames = self.fk.frames(positions)
        if self.carton_radius:
            frames[CARTON_LINK] = carton_pose @ self.carton_offset
        transforms = np.asarray([frames[label] for label in self.labels]) @ self.fixed
        minima, maxima = self._aabbs(transforms)

        length_change = (abs(length_shift) + length_radius) / 2
        carton_budget = translation + min(2.0, rotation) * (self.carton_radius + length_change)
        # Length changes move model points parallel to the local X direction.
        # Counting the whole length variation in a face-normal Y/Z clearance
        # would hide stable separations near the pen and the held side walls.
        length_axis = carton_pose[:3, 0] * length_change
        minima[self.carton] -= np.abs(length_axis)
        maxima[self.carton] += np.abs(length_axis)
        floor_budget = np.einsum('ij,j->i', self.body_radii[self.floor], excursion)
        floor_budget[self.carton[self.floor]] += carton_budget
        floor_gap = minima[self.floor, 2] - FLOOR_Z_M - floor_budget
        weakest = Separation(float('inf'), ('', ''))
        if len(floor_gap):
            floor_idx = int(np.argmin(floor_gap))
            weakest = Separation(float(floor_gap[floor_idx]), (self.labels[self.floor[floor_idx]], FLOOR_LINK))

        if self.static_clearance is None:
            self.static_clearance = self._link_pair_bound(
                np.flatnonzero(self.static_group), minima, maxima, frames, transforms,
                excursion, carton_budget, length_axis,
            )
        dynamic = self._link_pair_bound(
            self.dynamic_groups, minima, maxima, frames, transforms, excursion, carton_budget, length_axis,
        )
        weakest = min((weakest, self.static_clearance, dynamic), key=lambda bound: bound.reserve)
        return Separation(weakest.reserve - NUMERICAL_RESERVE_M, weakest.pair)

    def _link_pair_bound(self, groups, minima, maxima, frames, transforms, excursion, carton_budget, length_axis):
        weakest = Separation(float('inf'), ('', ''))
        group_min = np.minimum.reduceat(minima, self.group_start, axis=0)
        group_max = np.maximum.reduceat(maxima, self.group_start, axis=0)
        group_reserve = np.einsum('ij,j->i', self.group_radii[groups], excursion)
        group_reserve[self.group_carton[groups]] += carton_budget
        left_group, right_group = self.group_left[groups], self.group_right[groups]
        gaps = np.maximum(0, np.maximum(group_min[left_group] - group_max[right_group],
                                       group_min[right_group] - group_max[left_group]))
        group_clearance = np.linalg.norm(gaps, axis=1) - group_reserve
        clear = np.flatnonzero(group_clearance > NUMERICAL_RESERVE_M)
        if len(clear):
            index = int(clear[np.argmin(group_clearance[clear])])
            if group_clearance[index] < weakest.reserve:
                pair = self.group_labels[left_group[index]], self.group_labels[right_group[index]]
                weakest = Separation(float(group_clearance[index]), pair)

        pending = groups[group_clearance <= NUMERICAL_RESERVE_M]
        if len(pending):
            indices = np.concatenate([np.arange(self.pair_start[i], self.pair_start[i+1]) for i in pending])
            left, right = self.left[indices], self.right[indices]
            reserves = np.einsum('ij,j->i', self.pair_radii[indices], excursion)
            reserves[self.carton_pair[indices]] += carton_budget
            gaps = np.maximum(0, np.maximum(minima[left] - maxima[right], minima[right] - maxima[left]))
            clearance = np.linalg.norm(gaps, axis=1) - reserves
            for local in np.flatnonzero(clearance <= NUMERICAL_RESERVE_M):
                clearance[local] = self._projected_gap(
                    left[local], right[local], frames, transforms, reserves[local] + NUMERICAL_RESERVE_M,
                    length_axis if self.carton_pair[indices[local]] else None,
                ) - reserves[local]
            local = int(np.argmin(clearance))
            if clearance[local] < weakest.reserve:
                weakest = Separation(float(clearance[local]), (self.labels[left[local]], self.labels[right[local]]))
        return weakest


class CartonCollisionBounds:
    """Time-and-parameter bounds, with the legacy 40 mm neighbor envelope."""

    def __init__(self, teacher):
        self.teacher = teacher
        self.spheres = teacher.problem.spheres
        self.names = tuple(name for names in teacher.problem.names.values() for name in names)
        self.scenes = (
            SceneBounds(teacher.problem.collision, self.names, teacher.dimensions),
            SceneBounds(teacher.held_model, self.names, teacher.dimensions),
        )
        self.pad_witnesses = None

    def _end_wall_pads(self):
        held = self.scenes[1]
        frames = held.fk.frames(self.teacher.nominal_jaws)
        walls = {}
        for body in held.bodies:
            if body.link != CARTON_LINK or body.kind != 'mesh' or len(body.vertices) != 8:
                continue
            transform = held.carton_offset @ body.fixed
            local = body.vertices @ transform[:3, :3].T + transform[:3, 3]
            if any(len(np.unique(local[:, axis])) != 2 for axis in range(3)):
                continue
            low, high = local.min(axis=0), local.max(axis=0)
            half_length = self.teacher.dimensions[0] / 2
            for sign in (-1, 1):
                extreme = high[0] if sign > 0 else low[0]
                if abs(extreme - sign * half_length) < 1e-7 and high[0] - low[0] < half_length / 2:
                    # The inward-extruded rectangular base strip spans the
                    # supporting material before the upper wall cutout.
                    area = float(np.prod(high[1:] - low[1:]))
                    if sign not in walls or area > walls[sign][0]:
                        walls[sign] = area, low[1:], high[1:]
        if set(walls) != {-1, 1}:
            raise ValueError('The modeled carton lacks the two rectangular end-wall support strips')

        pads = []
        for arm in HOLDERS:
            grasp = self.teacher.offsets[arm]
            sign = 1 if grasp[0, 3] > 0 else -1
            _, low, high = walls[sign]
            axis_frame = np.linalg.inv(frames[f'{arm}_tool0'])
            for side in ('left', 'right'):
                tip = f'{arm}_robotiq_85_{side}_finger_tip_link'
                candidates = [body for body in held.bodies if body.link == tip and body.kind == 'mesh']
                if len(candidates) != 1:
                    raise ValueError(f'Missing articulated pad mesh for {tip}')
                body = candidates[0]
                # Match fingertip_contact_primitives' near-inner pad band,
                # using only actual mesh vertices as candidate witnesses.
                x = body.vertices[:, 0] * (1 if side == 'right' else -1)
                vertices = body.vertices[x >= x.max() - .002]
                tool_from_pad = axis_frame @ frames[tip] @ body.fixed
                tool_points = vertices @ tool_from_pad[:3, :3].T + tool_from_pad[:3, 3]
                points = tool_points @ grasp[:3, :3].T + grasp[:3, 3]
                closure = FIXED_GRIP_TRANSLATION_M + FIXED_GRIP_ROTATION_RAD * np.linalg.norm(tool_points, axis=1)
                pads.append((tip, arm, sign, low, high, points[:, 1:], closure))
        return pads

    def contact_zone(self, grip_interval):
        """Verify pad witness points stay on the end-wall strips in Y/Z.

        The archived contact matrix retains the fingertip/carton exemptions.
        Each witness establishes tangential alignment in the model. Normal
        contact and load depend on the measured physical grasp.
        """
        grip = np.asarray(grip_interval, dtype=float)
        if grip.shape != (2,) or not np.isfinite(grip).all() or grip[0] > grip[1]:
            raise ValueError('Invalid tangential grip interval')
        if self.pad_witnesses is None:
            self.pad_witnesses = self._end_wall_pads()

        worst = Separation(float('inf'), ('', ''))
        detail = {}
        for tip, arm, sign, low, high, points, closure in self.pad_witnesses:
            lower = points + ([grip[0], 0.] if arm == HOLDERS[0] else [0., 0.])
            upper = points + ([grip[1], 0.] if arm == HOLDERS[0] else [0., 0.])
            edge_distance = np.min(np.minimum(lower - low, high - upper), axis=1)
            index = int(np.argmax(edge_distance - closure))
            reserve = float(edge_distance[index] - closure[index] - NUMERICAL_RESERVE_M)
            if reserve < worst.reserve:
                worst = Separation(reserve, (tip, f'carton_x_side_{sign:+d}'))
                detail = dict(pad_point_nominal_yz_m=points[index].tolist(),
                              wall_strip_yz_m=[low.tolist(), high.tolist()],
                              closure_allowance_m=float(closure[index]))
        return dict(proven=worst.reserve > 0, kind='modeled_pad_tangential_zone',
                    reserve_m=worst.reserve, pair=list(worst.pair), **detail)

    def _neighbors(self, positions, joint_radius):
        centers, _ = self.spheres.planning_world(positions)
        radii = {
            arm: self.spheres.radii[arm] + self.spheres.motion_radii[arm] @ np.asarray(
                [joint_radius.get(name, 0.0) for name in self.spheres.names[arm]])
            for arm in centers
        }
        bounds = {arm: sphere_aabb(centers[arm], radii[arm]) for arm in centers}
        weakest = Separation(float('inf'), ('', ''))
        for a, b in PAIRS:
            lo_a, hi_a = bounds[a]
            lo_b, hi_b = bounds[b]
            gap = float(np.linalg.norm(np.maximum(0, np.maximum(lo_a - hi_b, lo_b - hi_a))))
            if gap <= MIN_NEIGHBOR_GAP_M + NUMERICAL_RESERVE_M:
                distances = cdist(centers[a], centers[b])
                gap = float(np.min(distances - radii[a][:, None] - radii[b][None, :]))
            if gap < weakest.reserve:
                weakest = Separation(gap, (a, b))
        return Separation(weakest.reserve - MIN_NEIGHBOR_GAP_M - NUMERICAL_RESERVE_M, weakest.pair)

    def evaluate(self, positions, joint_radius, carton_pose, carton_translation_m, carton_rotation_rad,
                 length_shift_m=0.0, length_radius_m=0.0):
        """Evaluate a sufficient bound, returning `proven=False` if inconclusive."""
        if set(joint_radius) - set(self.names):
            raise ValueError('Unknown joint in carton collision excursion')
        carton_pose = np.asarray(carton_pose, dtype=float)
        excursion = np.asarray([joint_radius.get(name, 0.0) for name in self.names])
        budgets = np.asarray([carton_translation_m, carton_rotation_rad, length_radius_m])
        if (not np.isfinite(excursion).all() or np.any(excursion < 0)
                or not np.isfinite(budgets).all() or np.any(budgets < 0)
                or not np.isfinite(length_shift_m) or carton_pose.shape != (4, 4)
                or not np.isfinite(carton_pose).all()):
            raise ValueError('Invalid carton collision excursion')
        rotation = carton_pose[:3, :3]
        if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9, rtol=0)
                or np.linalg.det(rotation) <= 0 or not np.array_equal(carton_pose[3], [0., 0., 0., 1.])):
            raise ValueError('Expected a rigid carton pose')
        neighbor = self._neighbors(positions, joint_radius)
        checks = [('neighbor_arms', neighbor)]
        if neighbor.reserve > 0:
            for scene_index, scene in enumerate(self.scenes):
                state = positions if scene_index == 0 else dict(positions, **self.teacher.nominal_jaws)
                checks.append(('collision_geometry', scene.evaluate(
                    state, excursion, carton_pose, carton_translation_m, carton_rotation_rad,
                    length_shift_m, length_radius_m,
                )))
        kind, bound = min(checks, key=lambda check: check[1].reserve)
        return dict(proven=bound.reserve > 0, kind=kind, reserve_m=bound.reserve, pair=list(bound.pair))
