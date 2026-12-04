"""Instantiate the checked carton drawing controller for an offline tolerance study."""

import numpy as np
from scipy.spatial.transform import Rotation

from plan_carton_drawing_1to1 import HOLDERS, ROBOT_IDS, joint_names, phase_controller_arrays


class _ArmKinematics:
    """Batched geometric Jacobians for the existing six-joint Tool0 chain."""

    def __init__(self, chain, names):
        self.fixed = []
        self.axes = []
        movable_names = []
        transform = np.eye(4)
        for name, kind, origin, axis in chain.joints:
            transform = transform @ origin
            if kind == 'fixed':
                continue
            if kind not in ('revolute', 'continuous'):
                raise ValueError(f'{name}: unsupported Tool0 joint type {kind}')
            self.fixed.append(transform)
            self.axes.append(axis)
            movable_names.append(name)
            transform = np.eye(4)
        if movable_names != list(names):
            raise ValueError('Tool0 joint chain does not match the controller order')
        self.tool = transform

    def evaluate(self, positions):
        transform = np.broadcast_to(np.eye(4), (len(positions), 4, 4)).copy()
        axes = np.empty((len(positions), len(self.axes), 3))
        origins = np.empty_like(axes)
        for index, (fixed, axis) in enumerate(zip(self.fixed, self.axes, strict=True)):
            transform = transform @ fixed
            origins[:, index] = transform[:, :3, 3]
            axes[:, index] = transform[:, :3, :3] @ axis
            local_rotation = Rotation.from_rotvec(positions[:, index, None] * axis).as_matrix()
            transform[:, :3, :3] = transform[:, :3, :3] @ local_rotation
        transform = transform @ self.tool
        lever = transform[:, None, :3, 3] - origins
        jacobian = np.concatenate((np.cross(axes, lever), axes), axis=2).transpose(0, 2, 1)
        return transform, jacobian, origins, axes

    @staticmethod
    def bias_acceleration(evaluation, velocity):
        """Return J-dot times q-dot using the velocities of joint axes and origins."""
        transform, jacobian, origins, axes = evaluation
        angular_contribution = axes * velocity[:, :, None]
        upstream_angular = np.cumsum(angular_contribution, axis=1) - angular_contribution
        axis_rate = np.cross(upstream_angular, axes)
        tip_velocity = (jacobian @ velocity[:, :, None])[:, :3, 0]
        origin_rate = np.zeros_like(origins)
        for index in range(1, origins.shape[1]):
            lever = origins[:, index:index + 1] - origins[:, :index]
            origin_rate[:, index] = np.cross(angular_contribution[:, :index], lever).sum(axis=1)
        lever = transform[:, None, :3, 3] - origins
        linear_rate = np.cross(axis_rate, lever) + np.cross(axes, tip_velocity[:, None] - origin_rate)
        columns = np.concatenate((linear_rate, axis_rate), axis=2)
        return np.sum(columns * velocity[:, :, None], axis=1)

    def solve(self, reference, target):
        """Locally solve each target from the archived joint knot, without branch search."""
        positions = reference.copy()
        for _ in range(16):
            evaluation = self.evaluate(positions)
            actual, jacobian, _, _ = evaluation
            angular = Rotation.from_matrix(
                target[:, :3, :3] @ actual[:, :3, :3].transpose(0, 2, 1)
            ).as_rotvec()
            residual = np.column_stack((target[:, :3, 3] - actual[:, :3, 3], angular))
            active = np.max(np.abs(residual), axis=1) > 2e-11
            if not np.any(active):
                return positions, evaluation
            delta = np.linalg.solve(jacobian[active], residual[active, :, None])[:, :, 0]
            scale = np.minimum(1.0, 0.08 / np.maximum(np.max(np.abs(delta), axis=1), 1e-12))
            positions[active] += scale[:, None] * delta
            if not np.isfinite(positions).all() or np.max(np.abs(positions - reference)) > 0.25:
                raise ValueError('local IK correction exceeds its joint neighborhood')
        raise ValueError('local IK did not converge at every controller knot')


class CartonToleranceRetarget:
    """Bind the centered longitudinal size and tangential held-grip test parameters."""

    def __init__(self, problem, reference_proof):
        self.by_arm = {arm: list(joint_names(arm)) for arm in ROBOT_IDS}
        self.names = [name for arm in ROBOT_IDS for name in self.by_arm[arm]]
        self.columns = {arm: [self.names.index(name) for name in names]
                        for arm, names in self.by_arm.items()}
        self.kinematics = {arm: _ArmKinematics(problem.chains[arm], self.by_arm[arm]) for arm in HOLDERS}
        self.nominal_offsets = {
            arm: np.asarray(reference_proof['grasp_offsets'][arm], dtype=float) for arm in HOLDERS
        }
        self.nominal_dimensions = np.asarray(reference_proof['measured_carton']['dimensions_nominal_m'], dtype=float)
        self.nominal_outer = np.asarray(reference_proof['measured_carton']['collision_outer_m'], dtype=float)
        if (any(pose.shape != (4, 4) or not np.isfinite(pose).all() for pose in self.nominal_offsets.values())
                or any(size.shape != (3,) or not np.isfinite(size).all() or np.any(size <= 0)
                       for size in (self.nominal_dimensions, self.nominal_outer))):
            raise ValueError('Invalid nominal held-carton geometry')
        self.from_first_holder = np.linalg.inv(self.nominal_offsets[HOLDERS[0]])

    def dimensions(self, delta_length_m):
        size = self.nominal_dimensions + [delta_length_m, 0.0, 0.0]
        if not np.isfinite(size).all() or np.any(size <= 0):
            raise ValueError('Carton variant requires finite positive dimensions')
        return size

    def outer_dimensions(self, delta_length_m):
        self.dimensions(delta_length_m)
        return self.nominal_outer + [delta_length_m, 0.0, 0.0]

    def grasp_offsets(self, delta_length_m, delta_grip_y_m):
        self.dimensions(delta_length_m)
        if not np.isfinite(delta_grip_y_m):
            raise ValueError('Tangential grip variation must be finite')
        offsets = {arm: offset.copy() for arm, offset in self.nominal_offsets.items()}
        offsets['right_front'][:3, 3] += [-delta_length_m / 2.0, delta_grip_y_m, 0.0]
        offsets['right_rear'][0, 3] += delta_length_m / 2.0
        return offsets

    def prepare_phase(self, phase):
        return _PreparedPhase(self, phase)

    def retarget_phase(self, phase, delta_length_m, delta_grip_y_m):
        prepared = self.prepare_phase(phase)
        return prepared.phase_from_values(prepared.values(delta_length_m, delta_grip_y_m))


class _PreparedPhase:
    """Shared controller timing, nominal states and object motion for one phase."""

    def __init__(self, retarget, phase):
        self.retarget = retarget
        self.phase = phase
        self.names = retarget.names
        seconds, self.nominal_values = phase_controller_arrays(phase, self.names)
        # Match the archived controller's ROS nanosecond time representation.
        self.times = np.round(seconds * 1e9) / 1e9
        if np.any(np.diff(self.times) <= 0):
            raise ValueError(f"{phase['id']}: controller knots coincide at nanosecond resolution")
        holder_columns = retarget.columns[HOLDERS[0]] + retarget.columns[HOLDERS[1]]
        holder_values = self.nominal_values[:, :, holder_columns]
        self.stationary = bool(np.max(np.abs(holder_values[:, 0] - holder_values[0, 0])) <= 1e-12
                               and np.max(np.abs(holder_values[:, 1:])) <= 1e-10)
        self.rows = slice(0, 1) if self.stationary else slice(None)
        first = HOLDERS[0]
        first_values = self.nominal_values[self.rows][:, :, retarget.columns[first]]
        model = retarget.kinematics[first]
        evaluation = model.evaluate(first_values[:, 0])
        first_pose, jacobian, _, _ = evaluation
        self.first_pose = first_pose
        self.nominal_object_poses = first_pose @ retarget.from_first_holder
        self.twist = (jacobian @ first_values[:, 1, :, None])[:, :, 0]
        self.twist_rate = ((jacobian @ first_values[:, 2, :, None])[:, :, 0]
                           + model.bias_acceleration(evaluation, first_values[:, 1]))

    def values(self, delta_length_m, delta_grip_y_m, *, world_translation=None):
        """Retarget the held carton, optionally translating it along a smooth shared path.

        The translation contains position, velocity and acceleration in world
        axes at the original controller knots. Phase boundaries are at rest.
        """
        offsets = self.retarget.grasp_offsets(delta_length_m, delta_grip_y_m)
        values = self.nominal_values.copy()
        if world_translation is None and delta_length_m == 0 and delta_grip_y_m == 0:
            return values
        object_poses = self.nominal_object_poses
        first_pose = self.first_pose
        twist_world, twist_rate_world = self.twist, self.twist_rate
        if world_translation is not None:
            if self.stationary:
                raise ValueError('Apply the local translation to a holder transfer phase')
            translation = np.asarray(world_translation, dtype=float)
            if (translation.shape != (len(self.times), 3, 3) or not np.isfinite(translation).all()
                    or np.any(translation[[0, -1]] != 0.0)):
                raise ValueError('Expected finite world translation with zero boundary position, rate and acceleration')
            object_poses = object_poses.copy()
            first_pose = first_pose.copy()
            twist_world, twist_rate_world = twist_world.copy(), twist_rate_world.copy()
            object_poses[:, :3, 3] += translation[:, 0]
            first_pose[:, :3, 3] += translation[:, 0]
            twist_world[:, :3] += translation[:, 1]
            twist_rate_world[:, :3] += translation[:, 2]
        # Centered X-only shape variation leaves the three Y/Z feature frames
        # fixed. Existing metric tool paths and parked-arm commands still apply.
        angular = twist_world[:, 3:]
        angular_rate = twist_rate_world[:, 3:]
        for arm in HOLDERS:
            columns = self.retarget.columns[arm]
            target = object_poses @ offsets[arm]
            lever = target[:, :3, 3] - first_pose[:, :3, 3]
            shift_rate = np.cross(angular, lever)
            twist = np.column_stack((twist_world[:, :3] + shift_rate, angular))
            linear_rate = twist_rate_world[:, :3] + np.cross(angular_rate, lever) + np.cross(angular, shift_rate)
            twist_rate = np.column_stack((linear_rate, angular_rate))
            model = self.retarget.kinematics[arm]
            try:
                position, evaluation = model.solve(self.nominal_values[self.rows, 0][:, columns], target)
                jacobian = evaluation[1]
                velocity = np.linalg.solve(jacobian, twist[:, :, None])[:, :, 0]
                acceleration = np.linalg.solve(
                    jacobian, (twist_rate - model.bias_acceleration(evaluation, velocity))[:, :, None]
                )[:, :, 0]
            except (ValueError, np.linalg.LinAlgError) as error:
                raise ValueError(f"{self.phase['id']} {arm}: {error}") from error
            values[:, 0, columns] = position
            values[:, 1, columns] = velocity
            values[:, 2, columns] = acceleration
            values[0, 1:, columns] = 0.0
            values[-1, 1:, columns] = 0.0
        if not np.isfinite(values).all():
            raise ValueError(f"{self.phase['id']}: nonfinite retargeted controller values")
        return values

    def phase_from_values(self, values):
        """Serialize q, q-dot and q-double-dot, excluding the old phase's audit evidence."""
        values = np.asarray(values, dtype=float)
        if (values.shape != self.nominal_values.shape or not np.isfinite(values).all()
                or np.max(np.abs(values[[0, -1], 1:])) > 1e-12):
            raise ValueError(f"{self.phase['id']}: invalid adapted controller points")
        keys = ('positions', 'velocities', 'accelerations')
        trajectories = {}
        for arm, names in self.retarget.by_arm.items():
            columns = self.retarget.columns[arm]
            trajectories[arm] = dict(
                joint_names=names,
                duration_s=float(self.times[-1]),
                points=[dict(time=float(time), **dict(zip(keys, row.tolist(), strict=True)))
                        for time, row in zip(self.times, values[:, :, columns], strict=True)],
            )
        return dict(
            id=self.phase['id'], duration_s=float(self.times[-1]),
            start=dict(self.phase['start'], **dict(zip(self.names, values[0, 0].tolist(), strict=True))),
            end=dict(self.phase['end'], **dict(zip(self.names, values[-1, 0].tolist(), strict=True))),
            trajectories=trajectories,
        )
