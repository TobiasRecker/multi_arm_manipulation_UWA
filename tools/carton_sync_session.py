"""Task-owned MATCH controllers for one reviewed carton rotation."""

from pathlib import Path
import time

from controller_manager_msgs.srv import (
    ConfigureController, ListControllers, LoadController, SwitchController, UnloadController,
)
from geometry_msgs.msg import PoseStamped, TwistStamped
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import numpy as np
import yaml

from carton_sync_tracking import (ARMS, Reference, WORKER, cartesian_targets, equilibrium_command,
                                  pilot_controller_parameters, pose_message, projected_tcp_standoff)
from match_cooperative_handling.rigid_object import pose_error
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.common import joint_names


CONTROLLER = 'carton_sync_pilot_controller'
CONTROLLER_TYPE = 'mur_control/IntegratedCartesianAdmittanceController'
JTC_TYPE = 'uwa_cell_protection/PausableJointTrajectoryController'


class CartonSyncSession:
    def __init__(self, client, description, raw, limits):
        self.client = client
        self.reference = Reference(raw)
        self.limits = limits
        self.jtc = ('joint_trajectory_controller' if client.mode == 'mock' else 'scaled_joint_trajectory_controller')
        self.namespaces = {arm: client.problem.profiles[arm]['namespace'] for arm in ARMS}
        self.chains = {arm: Chain(description, arm + '_base_link', arm + '_tool0') for arm in ARMS}
        self.names = {arm: joint_names(arm) for arm in ARMS}
        self.equilibria = {}
        self.states = {}
        self.publishers = {}
        for arm, namespace in self.namespaces.items():
            controller = f'{namespace}/{CONTROLLER}'
            self.publishers[arm] = client.create_publisher(TwistStamped, controller + '/equilibrium_twist_cmd', 10)
            client.create_subscription(PoseStamped, controller + '/equilibrium_pose',
                                       lambda message, key=arm: self.receive_pose(key, message), 10)
            client.create_subscription(JointState, namespace + '/joint_states',
                                       lambda message, key=arm: self.receive_joints(key, message),
                                       qos_profile_sensor_data)

    def receive_pose(self, arm, message):
        if message.header.frame_id == arm + '_base_link':
            try:
                self.equilibria[arm] = pose_message(message)
            except ValueError:
                return

    def receive_joints(self, arm, message):
        positions = dict(zip(message.name, message.position))
        if all(name in positions and np.isfinite(positions[name]) for name in self.names[arm]):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if stamp > self.states.get(arm, (0.,))[0]:
                self.states[arm] = (stamp, {name: positions[name] for name in self.names[arm]})

    def manager(self, arm, service, endpoint, request):
        return self.client.service(service, f'{self.namespaces[arm]}/controller_manager/{endpoint}', request)

    def controllers(self, arm):
        reply = self.manager(arm, ListControllers, 'list_controllers', ListControllers.Request())
        return {row.name: row for row in reply.controller}

    def load_profile(self, arm, name, directory, expected):
        param_file = Path(directory) / (arm + '-carton-sync-controller.yaml')
        param_file.write_text(yaml.safe_dump({name: {'ros__parameters': expected}}, sort_keys=True))
        write = SetParametersAtomically.Request(parameters=[
            Parameter(CONTROLLER + '.type', value=CONTROLLER_TYPE).to_parameter_msg(),
            Parameter(CONTROLLER + '.params_file', value=[str(param_file)]).to_parameter_msg()])
        answer = self.manager(arm, SetParametersAtomically, 'set_parameters_atomically', write)
        if not answer.result.successful:
            raise RuntimeError(f'{arm}: task controller parameters were rejected: {answer.result.reason}')
        if not self.manager(arm, LoadController, 'load_controller', LoadController.Request(name=CONTROLLER)).ok:
            raise RuntimeError(f'{arm}: task controller failed to load.')

    def configure_profile(self, arm):
        request = ConfigureController.Request(name=CONTROLLER)
        if not self.manager(arm, ConfigureController, 'configure_controller', request).ok:
            raise RuntimeError(f'{arm}: task controller configuration failed.')

    def profile(self, name, expected):
        response = self.client.service(GetParameters, name + '/get_parameters', GetParameters.Request(names=list(expected)))
        return {key: parameter_value_to_python(value) for key, value in zip(expected, response.values, strict=True)}

    def prepare(self, directory):
        """Load and verify the inactive task profile via the standard controller manager services."""
        parameters = {}
        for arm, namespace in self.namespaces.items():
            configured = self.controllers(arm)
            initial = configured.get(self.jtc)
            if initial is None or initial.type != JTC_TYPE:
                raise ValueError(f'{arm}: the normal pausable joint controller is not loaded.')
            name = f'{namespace}/{CONTROLLER}'
            base = arm + '_base_link'
            expected = dict(robot_name=namespace.strip('/').split('/')[0], arm=arm, prefix=arm + '_',
                            joints=list(self.names[arm]), command_joints=list(self.names[arm]), base_link=base,
                            tip_link=arm + '_tool0', debug_base_frame=base, command_frame=base,
                            equilibrium_frame=arm + '_carton_sync_equilibrium',
                            target_frame=arm + '_carton_sync_target', **pilot_controller_parameters(arm, self.limits))
            existing = configured.get(CONTROLLER)
            if existing is None:
                self.load_profile(arm, name, directory, expected)
            elif existing.type != CONTROLLER_TYPE:
                raise ValueError(f'{arm}: the existing task controller has incompatible type.')
            elif existing.state == 'active':
                deactivate_req = SwitchController.Request(
                    activate_controllers=[self.jtc] if initial.state != 'active' else [],
                    deactivate_controllers=[CONTROLLER],
                    strictness=SwitchController.Request.BEST_EFFORT, activate_asap=True)
                deactivate_req.timeout.sec = 1
                if not self.manager(arm, SwitchController, 'switch_controller', deactivate_req).ok:
                    raise RuntimeError(f'{arm}: failed to deactivate existing task controller.')
            elif initial.state != 'active':
                activate_req = SwitchController.Request(
                    activate_controllers=[self.jtc],
                    strictness=SwitchController.Request.BEST_EFFORT, activate_asap=True)
                activate_req.timeout.sec = 1
                if not self.manager(arm, SwitchController, 'switch_controller', activate_req).ok:
                    raise RuntimeError(f'{arm}: failed to reactivate joint trajectory controller.')
            if existing is None or existing.state == 'unconfigured':
                self.configure_profile(arm)
            actual = self.profile(name, expected)
            if existing is not None and actual != expected:
                # MATCH reads its motion limits at initialization. Reload only
                # the task controller while the joint controller owns the arm.
                current = self.controllers(arm)
                owner, task = current.get(self.jtc), current.get(CONTROLLER)
                if (owner is None or owner.state != 'active' or task is None
                        or task.type != CONTROLLER_TYPE or task.state != 'inactive'):
                    raise RuntimeError(f'{arm}: cannot reload the task profile while joint control is unavailable.')
                request = UnloadController.Request(name=CONTROLLER)
                if not self.manager(arm, UnloadController, 'unload_controller', request).ok:
                    raise RuntimeError(f'{arm}: stale task controller could not be unloaded.')
                self.load_profile(arm, name, directory, expected)
                self.configure_profile(arm)
                actual = self.profile(name, expected)
            if actual != expected:
                raise ValueError(f'{arm}: task controller profile differs from the reviewed configuration.')
            parameters[arm] = actual
        return parameters

    def protection_generation(self, expected=None):
        state = self.client.protection_status or {}
        generation = state.get('generation')
        if generation is None or state.get('paused') is not False or (expected is not None and generation != expected):
            raise RuntimeError('The common stop ended this Cartesian sequence. Prepare a new reviewed start.')
        return generation

    def switch(self, active, inactive, generation, switched, *, arms=ARMS):
        for arm in arms:
            self.client.health()
            self.protection_generation(generation)
            request = SwitchController.Request(activate_controllers=[active], deactivate_controllers=[inactive],
                                               strictness=SwitchController.Request.STRICT, activate_asap=True)
            request.timeout.sec = 1
            response = self.manager(arm, SwitchController, 'switch_controller', request)
            if not response.ok:
                raise RuntimeError(f'{arm}: the task controller handoff was rejected: {response.message}')
            switched.append(arm)
            self.protection_generation(generation)

    def command(self, arm, twist):
        message = TwistStamped()
        message.header.stamp = self.client.get_clock().now().to_msg()
        message.header.frame_id = arm + '_base_link'
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = map(float, twist[:3])
        message.twist.angular.x, message.twist.angular.y, message.twist.angular.z = map(float, twist[3:])
        self.publishers[arm].publish(message)

    def follow(self, generation, result, *, on_phase=None):
        """Publish one finite common reference. Feedback error is recorded for the operator."""
        self.client.wait(lambda: all(arm in self.states and arm in self.equilibria for arm in ARMS), timeout=3.)
        self.protection_generation(generation)
        start = time.monotonic() + .5
        length = float(self.reference.times[-1])
        previous, consumed = None, {}
        next_command = 0.
        tracking = result['tracking'] = dict(samples=0, maximum_tcp_position_error_m=0.,
                                             maximum_holder_position_spread_m=0.)
        try:
            while time.monotonic() < start + length + .25:
                self.client.spin_once(timeout_sec=.002)
                self.protection_generation(generation)
                now = time.monotonic()
                if now < next_command or any(self.states[arm][0] <= consumed.get(arm, 0.) for arm in ARMS):
                    continue
                consumed = {arm: self.states[arm][0] for arm in ARMS}
                latest = (min(consumed.values()), {name: value for arm in ARMS
                          for name, value in self.states[arm][1].items()})
                earlier, previous = previous, latest
                if earlier is None or latest[0] <= earlier[0]:
                    continue
                targets, pair, desired = cartesian_targets(self.reference, self.chains, now - start, earlier, latest)
                for arm in ARMS:
                    self.command(arm, equilibrium_command(self.equilibria[arm], *targets[arm], self.limits))
                next_command = now + .01
                if on_phase is not None:
                    on_phase(now - start, desired)
                if 0. <= now - start <= length:
                    actual = self.reference.bases[WORKER] @ self.chains[WORKER].forward(latest[1])
                    projected = projected_tcp_standoff(self.reference, now - start, desired, actual)
                    tracking['minimum_projected_tcp_offset_m'] = min(
                        tracking.get('minimum_projected_tcp_offset_m', projected), projected)
                    tracking['samples'] += 1
                    tracking['maximum_tcp_position_error_m'] = max(tracking['maximum_tcp_position_error_m'],
                                                                   pose_error(actual, desired)[0])
                    tracking['maximum_holder_position_spread_m'] = max(tracking['maximum_holder_position_spread_m'],
                                                                      pose_error(*pair)[0])
        finally:
            for arm in ARMS:
                self.command(arm, np.zeros(6))
        if tracking['samples'] < 2:
            raise RuntimeError('No complete synchronized reference was observed.')
