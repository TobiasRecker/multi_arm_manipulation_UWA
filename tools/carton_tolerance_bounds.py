"""Bounds on a Cartesian carton task and its tensor Bernstein joint polynomials.

The last two axes are controller time (Bernstein control index) and joint.
Leading axes are length and grip corner indices. Their interpolation is linear
in each parameter. All checks enclose this particular controller family.
"""

from functools import lru_cache
from math import comb

import numpy as np
from scipy.spatial.transform import Rotation


# Pad floating polynomial and kinematics operations. The interval scheduler
# keeps subdivision depth bounded. This is a model-space numerical allowance.
_FLOAT_PAD = 128 * np.finfo(float).eps
_GEOMETRY_PAD = 1e-12


def split_controls(controls, axis=-2):
    """Restrict a Bernstein tensor to the first and second half of one axis."""
    row = np.moveaxis(controls, axis, 0)
    left, right = [row[0]], [row[-1]]
    while len(row) > 1:
        row = .5 * row[:-1] + .5 * row[1:]
        left.append(row[0])
        right.append(row[-1])
    return (np.moveaxis(np.stack(left), 0, axis),
            np.moveaxis(np.stack(right[::-1]), 0, axis))


@lru_cache(maxsize=8)
def _center_weights(degree):
    return np.array([comb(degree, i) / 2**degree for i in range(degree + 1)])


def point_at(controls):
    """Joint-space midpoint of a time interval and its parameter box."""
    row = _center_weights(controls.shape[-2] - 1) @ controls
    return row.reshape(-1, row.shape[-1]).mean(axis=0)


def _polynomial_ranges(controls, dt):
    if (controls.shape[-2] != 6 or not np.isfinite(controls).all()
            or not np.isfinite(dt) or dt <= 0.):
        raise ValueError('Expected finite quintic controls and positive duration')
    degree = controls.shape[-2] - 1
    reduction = tuple(range(controls.ndim - 1))
    padding = _FLOAT_PAD * (1 + np.max(abs(controls), axis=reduction))
    low = np.min(controls, axis=reduction) - padding
    high = np.max(controls, axis=reduction) + padding
    derivatives, maxima = [], []
    for order in range(3):
        rate = (degree - order) / dt
        controls = rate * np.diff(controls, axis=-2)
        padding = 2 * rate * padding + _FLOAT_PAD
        derivatives.append(controls)
        maxima.append(np.max(abs(controls), axis=reduction) + padding)
    return low, high, derivatives, maxima


def bound_controls(controls, dt):
    """Return position lower/upper and absolute velocity/acceleration bounds."""
    low, high, _, (vmax, amax, _) = _polynomial_ranges(controls, dt)
    return low, high, vmax, amax


def _max_vector_norm(points):
    return float(np.max(np.linalg.norm(points, axis=-1)))


class _Chain:
    def __init__(self, joints, names):
        self.joints = tuple(joints)
        if any(kind not in ('fixed', 'revolute', 'continuous') for _, kind, _, _ in joints):
            raise ValueError('Unsupported nonrevolute motion in carton arm chain')
        if any(abs(np.linalg.norm(axis) - 1.) > 1e-12 for _, kind, _, axis in joints if kind != 'fixed'):
            raise ValueError('Carton bound requires unit revolute axes')
        indices = {name: i for i, name in enumerate(names)}
        self.indices = [indices[name] for name, kind, _, _ in joints
                        if kind in ('revolute', 'continuous')]
        if len(self.indices) != 6 or len(set(self.indices)) != 6:
            raise ValueError('Carton bounds require six independent revolute joints per arm')
        self.fixed_distances = np.array([np.linalg.norm(fixed[:3, 3]) for _, _, fixed, _ in joints])
        active = np.array([kind in ('revolute', 'continuous') for _, kind, _, _ in joints])
        self.prefix = np.cumsum(active) - active
        self.radii = np.cumsum(self.fixed_distances[::-1])[::-1][active] - self.fixed_distances[active]

    def evaluate(self, q, offset):
        transform = np.eye(4)
        axes, origins = [], []
        index = 0
        for _, kind, fixed, axis in self.joints:
            transform = transform @ fixed
            if kind in ('revolute', 'continuous'):
                axes.append(transform[:3, :3] @ axis)
                origins.append(transform[:3, 3].copy())
                transform[:3, :3] = transform[:3, :3] @ Rotation.from_rotvec(axis * q[index]).as_matrix()
                index += 1
        axes = np.asarray(axes)
        rotation = transform[:3, :3]
        position = transform[:3, 3] + rotation @ offset
        jacobian = np.cross(axes, position - origins).T
        return position, rotation, jacobian, axes

    def variation(self, joint_delta, local_offset_radius):
        """Bounds on norms of each translational and rotational Jacobian column change."""
        radii = self.radii + local_offset_radius + _GEOMETRY_PAD
        ahead = np.r_[0., np.cumsum(joint_delta[:-1])]
        trailing = np.cumsum((radii * joint_delta)[::-1])[::-1]
        # World-axis changes use preceding joints. The local joint-to-tip
        # lever changes with preceding rotations and downstream offsets.
        return 2 * radii * ahead + trailing + _GEOMETRY_PAD, ahead + _GEOMETRY_PAD

    def linear_pose(self, controls, offsets):
        """Linear FK coefficients plus a Taylor error over their entire hull."""
        middle = point_at(controls)
        delta = controls - middle
        offsets = np.broadcast_to(offsets, controls.shape[:2] + (4, 4))
        shifts = offsets[..., :3, 3]
        shift_center = shifts.mean(axis=(0, 1))
        shift_delta = shifts - shift_center
        rotation_offset = offsets[0, 0, :3, :3]
        if not np.allclose(offsets[..., :3, :3], rotation_offset, atol=1e-13, rtol=0):
            raise ValueError('Carton corridor offsets require one fixed orientation')
        position, rotation, jacobian, axes = self.evaluate(middle, shift_center)
        linear_position = position + delta @ jacobian.T + (shift_delta @ rotation.T)[..., None, :]
        rotation = rotation @ rotation_offset
        jacobian_r = np.cross(axes[:, None, :], rotation.T[None, ...]).transpose(0, 2, 1)
        linear_rotation = rotation + np.tensordot(delta, jacobian_r, axes=([-1], [0]))

        # A fixed translation is rotated only by preceding revolute axes.
        # On the straight line from the expansion center to any (q, offset),
        # the rotation product's second derivative has operator norm at most
        # the square of the sum of the absolute active joint increments.
        # The offset itself is affine, adding the mixed rotation/offset term.
        joint_delta = np.max(abs(delta), axis=(0, 1, 2)) + _FLOAT_PAD
        partial_sum = np.r_[0., np.cumsum(joint_delta)]
        angle = partial_sum[-1]
        t_error = .5 * (self.fixed_distances @ partial_sum[self.prefix]**2
                        + np.linalg.norm(shift_center) * angle**2)
        t_error += _max_vector_norm(shift_delta) * angle
        rotation_error = .5 * np.sqrt(3.) * angle**2
        return (linear_position, linear_rotation, t_error + _GEOMETRY_PAD,
                rotation_error + _GEOMETRY_PAD)


def _pose_distance(first, second):
    t = _max_vector_norm(first[0] - second[0]) + first[2] + second[2]
    r = _max_vector_norm((first[1] - second[1]).reshape(-1, 9)) + first[3] + second[3]
    # Frobenius distance for two rotation matrices is 2 sqrt(2) sin(angle/2).
    angle = 2 * np.arcsin(min(1., r / np.sqrt(8.)))
    return float(t), float(angle)


def _nominal_mark_error(linear, object_pose, face, stroke, pen_length, circle_radius):
    """Bound the virtual reference mark error continuously on the fixed face."""
    origin, rotation, position_error, attitude_error = linear
    points = origin + pen_length * rotation[..., :, 2]
    residual = position_error + pen_length * attitude_error
    local = (points - object_pose[:3, 3]) @ object_pose[:3, :3]
    if stroke is not None:
        start, stop = np.asarray(stroke)
        direction = stop - start
        fractions = np.clip((local - start) @ direction / (direction @ direction), 0., 1.)
        return _max_vector_norm(local - (start + fractions[..., None] * direction)) + residual

    axis, _, position = face
    normal = float(np.max(abs(local[..., axis] - position)))
    planar = np.delete(local, axis, axis=-1)
    middle = planar.reshape(-1, 2).mean(axis=0)
    norm = np.linalg.norm(middle)
    inner = max(0., float(np.min(planar @ (middle / norm)))) if norm > 0 else 0.
    outer = _max_vector_norm(planar)
    return max(normal, circle_radius - inner, outer - circle_radius) + residual


def _marker_clearance(linear, nominal_pose, half_dimensions, translation, rotation,
                      pen_length, pen_radius):
    """Lower bound on signed carton distance minus virtual marker radius."""
    position, attitude, position_error, attitude_error = linear
    basis = nominal_pose[:3, :3]
    origin = (position - nominal_pose[:3, 3]) @ basis
    direction = attitude[..., :, 2] @ basis
    taper_length = max(.006, 2 * pen_radius)

    def endpoint(dist):
        local = origin + dist * direction
        remainder = position_error + dist * attitude_error
        remainder += translation + rotation * (_max_vector_norm(local) + remainder)
        radius = pen_radius * min(1., (pen_length - dist) / taper_length)
        lo = np.min(local, axis=(0, 1, 2)) - half_dimensions
        hi = -np.max(local, axis=(0, 1, 2)) - half_dimensions
        return np.r_[lo, hi] - radius - remainder - _GEOMETRY_PAD

    # The marker model has two affine radius segments. For a fixed supporting
    # face position minus radius is affine along each piece, so endpoints
    # suffice. Subdivide a piece only where the best supporting face changes.
    def sector(start, stop, a, b, depth):
        clearance = float(np.max(np.minimum(a, b)))
        if clearance >= -2e-4 or depth >= 3:
            return clearance
        middle = (start + stop) / 2
        m = endpoint(middle)
        return min(sector(start, middle, a, m, depth + 1),
                   sector(middle, stop, m, b, depth + 1))

    cuts = (.18, pen_length - taper_length, pen_length)
    bounds = [endpoint(value) for value in cuts]
    return min(sector(a, b, bounds[i], bounds[i + 1], 0)
               for i, (a, b) in enumerate(zip(cuts[:-1], cuts[1:])))


class KinematicBounds:
    """Continuous model-space speed, fixed-grip and tracking bounds."""

    def __init__(self, problem, names, retarget, envelope, limits):
        from carton_drawing_limits import JERK_RAD_S3
        from plan_carton_drawing_1to1 import (CIRCLE_RADIUS_M, FIXED_GRIP_ROTATION_RAD,
                                              FIXED_GRIP_TRANSLATION_M, HOLDERS, PEN_LENGTH_M,
                                              PEN_RADIUS_M, WORKER)

        self.holders, self.worker = HOLDERS, WORKER
        self.fixed_position = FIXED_GRIP_TRANSLATION_M
        self.fixed_angle = FIXED_GRIP_ROTATION_RAD
        self.pen_length, self.pen_radius, self.circle_radius = PEN_LENGTH_M, PEN_RADIUS_M, CIRCLE_RADIUS_M
        self.reference_dimensions = retarget.dimensions(0.)
        self.names, self.retarget = tuple(names), retarget
        self.limits = dict(limits, jerk_rad_s3=JERK_RAD_S3)
        self.chains = {arm: _Chain(chain.joints, names) for arm, chain in problem.chains.items()}
        self.names_by_arm = {arm: tuple(names[i] for i in chain.indices) for arm, chain in self.chains.items()}
        self.joint_bounds = np.array([problem.collision.bounds[name] for name in names]).T
        self.tcps = []
        for arm, tcps in envelope.chains.items():
            for tcp in tcps:
                joints = []
                for xyz, rotation, name, axis in tcp.chain:
                    fixed = np.eye(4)
                    fixed[:3, 3], fixed[:3, :3] = xyz, rotation
                    joints.append((name, 'revolute' if name else 'fixed', fixed, axis))
                self.tcps.append((arm, _Chain(joints, names), tcp.offset))
        self.nominal_offsets = {arm: np.linalg.inv(offset) for arm, offset in retarget.grasp_offsets(0., 0.).items()}
        first = self.holders[0]
        self.carton_radii = self.chains[first].radii + np.linalg.norm(self.nominal_offsets[first][:3, 3]) + .015
        self._offsets = lru_cache(maxsize=512)(self._offset_corners)

    def _offset_corners(self, length, grip):
        result = {arm: np.empty((2, 2, 4, 4)) for arm in self.holders}
        for row, dl in enumerate(length):
            for column, dg in enumerate(grip):
                for arm, offset in self.retarget.grasp_offsets(dl, dg).items():
                    result[arm][row, column] = np.linalg.inv(offset)
        return result

    def reference_carton_excursion(self, reference):
        first = self.holders[0]
        primary = self.chains[first]
        controls = reference[None, None, :, primary.indices]
        points, rotations, remainder, rotation_remainder = primary.linear_pose(
            controls, self.nominal_offsets[first],
        )
        rotation_rows = rotations.reshape(*rotations.shape[:-2], 9)
        translation = _max_vector_norm(points - point_at(points)) + remainder
        rotation = _max_vector_norm(rotation_rows - point_at(rotation_rows)) + rotation_remainder
        return float(translation), float(2 * np.arcsin(min(1., rotation / np.sqrt(8.))))

    def check(self, candidate, reference, length_interval, grip_interval, dt, phase, mark=None,
              *, reference_translation=None):
        """Return upper bounds, any unresolved constraints, and carton pose bounds.

        For the admitted family the worker follows the nominal controller, and
        a centered length change leaves the processed Y/Z planes and their
        metric center-relative paths unchanged. The offset maps are affine.
        """
        low, high, derivatives, (vmax, amax, jmax) = _polynomial_ranges(candidate, dt)
        midpoint = point_at(candidate)
        motion = np.maximum(midpoint - low, high - midpoint)
        checks = {}

        def record(label, value, limit, item=None):
            checks[label] = dict(bound=float(value), limit=float(limit), item=item)

        difference = np.maximum(high - self.joint_bounds[1], self.joint_bounds[0] - low)
        worst = int(np.argmax(difference))
        record('joint_position_excess_rad', difference[worst], 0., self.names[worst])
        for key, values in (('joint_rad_s', vmax), ('acceleration_rad_s2', amax), ('jerk_rad_s3', jmax)):
            worst = int(np.argmax(values))
            record(key, values[worst], self.limits[key], self.names[worst])

        tcp_bounds = []
        for arm, chain, offset in self.tcps:
            idx = chain.indices
            local_vmax = vmax[idx]
            coarse = float((chain.radii + np.linalg.norm(offset) + _GEOMETRY_PAD) @ local_vmax)
            if coarse > self.limits['tcp_m_s']:
                _, _, jacobian, _ = chain.evaluate(midpoint[idx], offset)
                columns, _ = chain.variation(motion[idx], np.linalg.norm(offset))
                velocity = derivatives[0][..., idx]
                speed = _max_vector_norm(velocity @ jacobian.T)
                rounding = local_vmax - np.max(abs(velocity), axis=(0, 1, 2))
                coarse = min(coarse, speed + columns @ local_vmax
                             + np.linalg.norm(jacobian, axis=0) @ rounding + _GEOMETRY_PAD)
            tcp_bounds.append((coarse, arm))
        peak_tcp, limiting_arm = max(tcp_bounds)
        record('tcp_m_s', peak_tcp, self.limits['tcp_m_s'], limiting_arm)

        candidate_offsets = self._offsets(tuple(length_interval), tuple(grip_interval))
        poses = {}
        for arm in self.holders:
            chain = self.chains[arm]
            idx = chain.indices
            poses[arm] = chain.linear_pose(candidate[..., idx], candidate_offsets[arm])
            _, _, jacobian, axes = chain.evaluate(midpoint[idx], np.zeros(3))
            j_scale = .3  # Meters per radian for the regularity test.
            singular = np.min(np.linalg.svd(np.vstack([jacobian, j_scale * axes.T]), compute_uv=False))
            column_t, column_r = chain.variation(motion[idx], 0.)
            # Frobenius perturbation bound is an upper bound on spectral norm.
            change = np.linalg.norm(np.r_[column_t, j_scale * column_r]) + _GEOMETRY_PAD
            record('ik_jacobian_change_' + arm, change, singular - _GEOMETRY_PAD, arm)

        first, second = self.holders
        primary = self.chains[first]
        ref_first = np.broadcast_to(reference, candidate.shape)[..., primary.indices]
        nominal = primary.linear_pose(ref_first, self.nominal_offsets[first])
        if reference_translation is not None:
            nominal = (nominal[0] + reference_translation, *nominal[1:])
        carton_position, carton_rotation = _pose_distance(poses[first], nominal)
        record('carton_position_m', carton_position, self.fixed_position, first)
        record('carton_rotation_rad', carton_rotation, self.fixed_angle, first)

        # Match the planner's closure limit at the second actual Tool0. An
        # orientation error expressed at the carton origin moves that Tool0
        # by up to the farthest inverse-grip translation times the angle.
        closure_position, closure_orientation = _pose_distance(poses[first], poses[second])
        grip_lever = _max_vector_norm(candidate_offsets[second][..., :3, 3])
        record('grip_closure_m', closure_position + grip_lever * closure_orientation,
               self.fixed_position, second)
        record('grip_closure_rad', closure_orientation, self.fixed_angle, second)

        if mark is None:
            from plan_carton_drawing_1to1 import drawing_mark

            mark = drawing_mark(phase, self.reference_dimensions)
        face, stroke = mark
        if face is not None and reference_translation is not None:
            raise ValueError('A translated drawing phase needs a separately adapted tool path')
        nominal_pose = np.eye(4)
        ref_offset = self.nominal_offsets[first][:3, 3]
        nominal_center, nominal_rotation, _, _ = primary.evaluate(point_at(ref_first), ref_offset)
        if reference_translation is not None:
            nominal_center += point_at(reference_translation)
        nominal_pose[:3, 3] = nominal_center
        nominal_pose[:3, :3] = nominal_rotation @ self.nominal_offsets[first][:3, :3]
        nominal_motion = _max_vector_norm(nominal[0] - nominal_center) + nominal[2]
        nominal_turn = _max_vector_norm((nominal[1] - nominal_pose[:3, :3]).reshape(-1, 9)) + nominal[3]
        total_shift = carton_position + nominal_motion
        # The triangle bound is also an upper bound on the relative rotation's
        # matrix operator distance. The nominal term is its Frobenius norm.
        total_rotation = carton_rotation + nominal_turn
        tool_offset_error = total_shift + total_rotation * np.linalg.norm(self.reference_dimensions) / 2
        arm = self.chains[self.worker]
        worker_controls = candidate[..., arm.indices]
        marker = arm.linear_pose(worker_controls, np.eye(4))
        max_dimensions = self.retarget.dimensions(max(length_interval))
        clearance = _marker_clearance(marker, nominal_pose, max_dimensions / 2, total_shift,
                                      total_rotation, self.pen_length, self.pen_radius)
        record('virtual_marker_penetration_m', -clearance, 2e-4, self.worker)
        if face is not None:
            from uwa_cell_tasks.box_drawing import SURFACES

            old_worker = np.broadcast_to(reference, candidate.shape)[..., arm.indices]
            if not np.array_equal(old_worker, worker_controls):
                raise ValueError('Expected the unchanged worker controller for centered carton length')
            axis, sign = SURFACES[face]
            if axis == 0:
                raise ValueError('Virtual mark proof needs an unchanged face')
            mark_face = axis, sign, sign * self.reference_dimensions[axis] / 2
            mark_error = _nominal_mark_error(marker, nominal_pose, mark_face,
                                             stroke, self.pen_length, self.circle_radius)
            # Every admissible mark lies on the nominal carton, so use its
            # circumradius plus the actual reference virtual mark error.
            lever = np.linalg.norm(self.reference_dimensions) / 2 + np.sqrt(2.) * mark_error
            record('virtual_mark_error_m', mark_error + total_shift + total_rotation * (lever + total_shift),
                   2.5e-4, self.worker)

        cart_points, cart_rotations, cart_remainder, cart_rotation_remainder = poses[first]
        center_motion = _max_vector_norm(cart_points - point_at(cart_points)) + cart_remainder
        rotations = cart_rotations.reshape(*cart_rotations.shape[:-2], 9)
        rotation_motion = _max_vector_norm(rotations - point_at(rotations)) + cart_rotation_remainder
        center_rotation = 2 * np.arcsin(min(1., rotation_motion / np.sqrt(8.)))
        unresolved = [name for name, entry in checks.items() if entry['bound'] >= entry['limit']]
        issues = [dict(constraint=name, **checks[name]) for name in unresolved]
        return dict(passed=not unresolved, checks=checks, unresolved=unresolved,
                    issues=issues, phase=phase, carton_position_m=carton_position,
                    carton_midpoint_excursion=(float(center_motion), float(center_rotation)),
                    carton_rotation_rad=carton_rotation, tool_offset_error_m=float(tool_offset_error))
