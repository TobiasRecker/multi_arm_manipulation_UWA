#!/usr/bin/env python3
"""Replay a reviewed carton reference in isolated ros2_control mock hardware."""

import argparse
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly, CubicHermiteSpline
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation
import yaml

# The Library runs tools from the checkout between ROS overlay builds.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'uwa_cell_motion'))

from match_cooperative_handling.rigid_object import pose_error, rigid
from match_ur_hardware.profiles import load_profiles
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_gazebo.configuration import render_description
from uwa_cell_motion.common import default_layout_path, joint_names, load_layout
from uwa_cell_motion.object_following import grasp_target, mean_pose, pose_twist, predict_pose

REPO = Path(__file__).resolve().parents[1]
WORKER = 'left_rear'
HOLDERS = ('right_front', 'right_rear')
ARMS = (WORKER, *HOLDERS)
DOMAIN = '96'
RATE_HZ = 100
DELAY_S = .06
HOLDER_PHASE_SHIFT_S = .35
WRENCH_AXES = ('force.x', 'force.y', 'force.z', 'torque.x', 'torque.y', 'torque.z')
WRENCH_NAME = 'mock_carton_fts'
WRENCH_N = 5.
ADMITTANCE_M_N = .0006
JTC, WRENCH, ZERO, POSITIVE = 'holder_trajectory', 'synthetic_wrench', 'follower_zero', 'follower_compliant'
LIMITS = dict(max_linear_velocity=.03, max_angular_velocity=.10, max_joint_velocity=.1,
              max_joint_acceleration=.2, max_joint_jerk=.5)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def reference_path(path):
    proof_path = path.parent / 'proof.json'
    proof = json.loads(proof_path.read_text())
    if proof.get('success') is not True or proof.get('executable') is not False:
        raise ValueError('Mock requires a successful non-executable offline proof')
    if proof.get('mock_reference_file') != 'mock_reference.json':
        raise ValueError('Offline proof does not name the supported mock reference')
    reference = proof_path.with_name('mock_reference.json')
    if reference.resolve().parent != proof_path.resolve().parent:
        raise ValueError('Mock reference must be inside the offline proof directory')
    actual = sha256(reference)
    if actual != proof.get('mock_reference_sha256'):
        raise ValueError('Mock reference digest differs from the offline proof')
    return reference, actual


def array(value, shape, label):
    result = np.asarray(value, float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError(f'{label} must be finite with shape {shape}')
    return result


class Reference:
    def __init__(self, raw):
        self.times = np.asarray(raw['times_s'], float)
        if (self.times.ndim != 1 or len(self.times) < 3 or not np.isfinite(self.times).all()
                or self.times[0] != 0. or np.any(np.diff(self.times) <= 0.)):
            raise ValueError('Mock trajectory requires increasing times from zero')
        if self.times[-1] > 840.:
            raise ValueError('Mock reference exceeds the two-replay Library time budget')
        count = len(self.times)
        self.initial = {arm: array(raw['initial_joints_rad'][arm], (6,), arm) for arm in ARMS}
        self.positions = {
            arm: array(raw['right_joints_rad'][arm], (count, 6), arm + ' positions') for arm in HOLDERS}
        self.velocities = {
            arm: array(raw['right_velocity_rad_s'][arm], (count, 6), arm + ' velocities') for arm in HOLDERS}
        self.accelerations = {
            arm: array(raw['right_acceleration_rad_s2'][arm], (count, 6), arm + ' accelerations')
            for arm in HOLDERS}
        self.interpolation = BPoly.from_derivatives(self.times, np.stack([
            np.concatenate([values[arm] for arm in HOLDERS], axis=1)
            for values in (self.positions, self.velocities, self.accelerations)], axis=1))
        self.velocity = self.interpolation.derivative()
        self.offsets = {arm: rigid(raw['object_from_tcp'][arm]) for arm in ARMS}
        self.from_tcp = {arm: np.linalg.inv(self.offsets[arm]) for arm in HOLDERS}
        self.bases = {arm: rigid(raw['world_from_base'][arm]) for arm in ARMS}
        self.worker_base = np.linalg.inv(self.bases[WORKER])
        self.axis = array(raw['left_approach_axis_tcp'], (3,), 'tool-axis')
        if not np.isclose(np.linalg.norm(self.axis), 1.):
            raise ValueError('The approach axis needs unit norm')
        distances = array(raw['left_offset_m'], (count,), 'axial offsets')
        rates = array(raw['left_offset_rate_m_s'], (count,), 'axial rates')
        self.distance = CubicHermiteSpline(self.times, distances, rates)
        if any(not np.allclose(self.positions[arm][0], self.initial[arm], atol=1e-9, rtol=0)
               for arm in HOLDERS):
            raise ValueError('Holder trajectories do not begin at the mock initialization')

    def holder_state(self, phase):
        positions = self.interpolation(np.clip(phase, 0., self.times[-1]))
        return dict(zip((name for arm in HOLDERS for name in joint_names(arm)), positions))


def fixture(chains):
    initial = {arm: np.array([.2, -1.3, 1.5, -1.9, -1.3, .3]) for arm in ARMS}
    times = np.linspace(0., 10., 201)
    u = 2. * np.pi * times / times[-1]
    radians = .06
    q, dq, ddq = (np.zeros((len(times), 6)) for _ in range(3))
    q[:, 0] = radians * .5 * (1. - np.cos(u))
    dq[:, 0] = radians * .5 * np.sin(u) * (2 * np.pi / times[-1])
    ddq[:, 0] = radians * .5 * np.cos(u) * (2 * np.pi / times[-1]) ** 2
    offsets = {arm: chains[arm].forward(dict(zip(joint_names(arm), initial[arm]))) for arm in ARMS}
    axis = np.array([0., 0., 1.])
    initial_gap, approach = .04, .015
    offsets[WORKER][:3, 3] += offsets[WORKER][:3, :3] @ axis * initial_gap
    return Reference(dict(
        times_s=times, initial_joints_rad=initial, right_joints_rad={arm: q + initial[arm] for arm in HOLDERS},
        right_velocity_rad_s={arm: dq for arm in HOLDERS},
        right_acceleration_rad_s2={arm: ddq for arm in HOLDERS},
        object_from_tcp=offsets, world_from_base={arm: np.eye(4) for arm in ARMS},
        left_approach_axis_tcp=axis, left_offset_m=initial_gap - approach * .5 * (1. - np.cos(u)),
        left_offset_rate_m_s=-approach * .5 * np.sin(u) * (2 * np.pi / times[-1])))


def arm_description(path, source=None):
    if source is None:
        inventory = load_profiles(REPO / 'config/hardware_inventory.yaml')
        layout = load_layout(default_layout_path())
        for arm, profile in inventory.items():
            layout['robots'][arm]['kinematics_file'] = profile['kinematics_file']
        source = render_description(layout, path, image_sensors=False)[0]
    root = ET.fromstring(source)
    parents = {joint.find('child').get('link'): joint for joint in root.findall('joint')}
    model = ET.Element('robot', name='isolated_carton_mock')
    ET.SubElement(model, 'link', name='mock_world')
    for arm in ARMS:
        base = arm + '_base_link'
        ET.SubElement(model, 'link', name=base)
        mount = ET.SubElement(model, 'joint', name=arm + '_mock_mount', type='fixed')
        ET.SubElement(mount, 'parent', link='mock_world')
        ET.SubElement(mount, 'child', link=base)
        link = arm + '_tool0'
        while link != base:
            ET.SubElement(model, 'link', name=link)
            model.append(parents[link])
            link = parents[link].find('parent').get('link')
    return model


def interface(parent, category, name, initial=None):
    node = ET.SubElement(parent, category + '_interface', name=name)
    if initial is not None:
        ET.SubElement(node, 'param', name='initial_value').text = str(initial)


def mock_description(model, reference):
    system = ET.SubElement(model, 'ros2_control', name='isolated_mock', type='system')
    hardware = ET.SubElement(system, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'mock_components/GenericSystem'
    for name in ('calculate_dynamics', 'mock_sensor_commands'):
        ET.SubElement(hardware, 'param', name=name).text = 'true'
    for arm in ARMS:
        for name, value in zip(joint_names(arm), reference.initial[arm]):
            joint = ET.SubElement(system, 'joint', name=name)
            interface(joint, 'command', 'velocity' if arm == WORKER else 'position')
            interface(joint, 'state', 'position', value)
            interface(joint, 'state', 'velocity', 0.)
    sensor = ET.SubElement(system, 'sensor', name=WRENCH_NAME)
    for name in WRENCH_AXES:
        interface(sensor, 'state', name, 0.)
    return ET.tostring(model, encoding='unicode')


def controller_configuration(namespace, path):
    manager = dict(update_rate=RATE_HZ, use_sim_time=False,
                   enforce_command_limits=False, lock_memory=False)
    data = {namespace + '/controller_manager': {'ros__parameters': manager}}

    def controller(name, kind, **parameters):
        manager[name] = {'type': kind, 'params_file': str(path)}
        data[namespace + '/' + name] = {'ros__parameters': parameters or {'use_sim_time': False}}

    controller('joint_state_broadcaster', 'joint_state_broadcaster/JointStateBroadcaster',
               use_local_topics=True)
    controller(JTC, 'joint_trajectory_controller/JointTrajectoryController',
               joints=[name for arm in HOLDERS for name in joint_names(arm)],
               command_interfaces=['position'], state_interfaces=['position', 'velocity'],
               constraints={'stopped_velocity_tolerance': .2, 'goal_time': 0.})
    controller(WRENCH, 'forward_command_controller/MultiInterfaceForwardCommandController',
               joint=WRENCH_NAME, interface_names=list(WRENCH_AXES))
    for name, gain in ((ZERO, 0.), (POSITIVE, ADMITTANCE_M_N)):
        base = WORKER + '_base_link'
        controller(name, 'mur_control/IntegratedCartesianAdmittanceController',
                   robot_name=namespace.strip('/'), arm=WORKER, prefix=WORKER + '_',
                   base_link=base, tip_link=WORKER + '_tool0', debug_base_frame=base, command_frame=base,
                   equilibrium_frame=name + '_eq', target_frame=name + '_target',
                   inverse_mode='jparse', joints=joint_names(WORKER), command_joints=joint_names(WORKER),
                   use_ft_sensor=True, require_wrench=True, ft_sensor_name=WRENCH_NAME,
                   wrench_in_tcp_frame=False, wrench_bias_duration=.4, wrench_filter_alpha=.08,
                   admittance=[gain] * 3 + [0.] * 3, wrench_twist_gain=[0.] * 6,
                   immediate_zero_on_zero_command=False, reset_equilibrium_on_zero_command=False,
                   **LIMITS)
    path.write_text(yaml.safe_dump(data))


def metrics(values):
    values = np.asarray(values, float)
    return dict(rmse=float(np.sqrt(np.mean(values ** 2))),
                p95=float(np.percentile(np.abs(values), 95)), max=float(np.max(np.abs(values))))


def limited(vector, norm):
    return vector * min(1., norm / max(np.linalg.norm(vector), 1e-12))


def pose_message(msg):
    value = msg.pose
    result = np.eye(4)
    result[:3, 3] = (value.position.x, value.position.y, value.position.z)
    q = value.orientation
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    return result


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def run_experiment(directory, reference, chains, description, report, *, compensated):
    # Keep ROS imports below the isolation settings in main().
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.duration import Duration
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TwistStamped, WrenchStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray, String
    from trajectory_msgs.msg import JointTrajectoryPoint
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ConfigureController, ListHardwareComponents, LoadController, SwitchController
    from rcl_interfaces.srv import GetParameters

    namespace = '/uwa_carton_sync_mock_' + uuid.uuid4().hex[:12]
    method = 'compensated' if compensated else 'time_only'
    report['environment'].setdefault('namespaces', {})[method] = namespace
    arguments = directory / 'mock-controllers.yaml'
    controller_configuration(namespace, arguments)
    states = deque(maxlen=80)
    equilibria, targets, forces = {}, {}, {}
    rclpy.init(args=[])
    node = rclpy.create_node('carton_sync_probe', namespace=namespace)
    names = {arm: joint_names(arm) for arm in ARMS}
    all_names = [name for arm in ARMS for name in names[arm]]

    def on_state(msg):
        positions = dict(zip(msg.name, msg.position))
        timestamp = stamp_seconds(msg.header.stamp)
        if all(name in positions and np.isfinite(positions[name]) for name in all_names):
            if not states or timestamp > states[-1][0]:
                states.append((timestamp, positions))

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    robot_description = node.create_publisher(String, 'robot_description', qos)
    node.create_subscription(JointState, 'joint_state_broadcaster/joint_states', on_state, qos_profile_sensor_data)
    wrench_input = node.create_publisher(Float64MultiArray, WRENCH + '/commands', 10)
    controls = {}
    for controller in (ZERO, POSITIVE):
        controls[controller] = node.create_publisher(TwistStamped, controller + '/equilibrium_twist_cmd', 10)
        node.create_subscription(PoseStamped, controller + '/equilibrium_pose',
                                 lambda msg, key=controller: equilibria.update({key: pose_message(msg)}), 10)
        node.create_subscription(PoseStamped, controller + '/target_pose',
                                 lambda msg, key=controller: targets.update({key: pose_message(msg)}), 10)
        node.create_subscription(WrenchStamped, controller + '/filtered_wrench',
                                 lambda msg, key=controller: forces.update({key: msg.wrench.force.x}), 10)

    def spin_until(predicate, timeout, activity):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > end:
                raise RuntimeError('ROS Mock timed out while ' + activity)
            rclpy.spin_once(node, timeout_sec=.01)

    def service(kind, path, request):
        client = node.create_client(kind, path)
        try:
            if not client.wait_for_service(timeout_sec=8.):
                raise RuntimeError('ROS Mock service unavailable: ' + path)
            future = client.call_async(request)
            spin_until(future.done, 8., path)
            response = future.result()
            if getattr(response, 'ok', True) is not True:
                raise RuntimeError('ROS Mock service rejected request: ' + path)
            return response
        finally:
            node.destroy_client(client)

    def manager_service(kind, path, request):
        return service(kind, 'controller_manager/' + path, request)

    def switch(active, inactive=()):
        manager_service(SwitchController, 'switch_controller', SwitchController.Request(
            activate_controllers=list(active), deactivate_controllers=list(inactive),
            strictness=SwitchController.Request.STRICT))

    def command(controller, twist):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = WORKER + '_base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = map(float, twist[:3])
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = map(float, twist[3:])
        controls[controller].publish(msg)

    def set_force(force):
        wrench_input.publish(Float64MultiArray(data=[force, 0., 0., 0., 0., 0.]))

    def forward(arm, state):
        return chains[arm].forward(state)

    def dwell(seconds, controller, force):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            set_force(force)
            command(controller, np.zeros(6))
            next_command = min(end, time.monotonic() + .02)
            spin_until(lambda: time.monotonic() >= next_command, .1, 'sampling the mock dwell')

    def compliance(controller, gain):
        params = service(GetParameters, controller + '/get_parameters',
                         GetParameters.Request(names=['admittance', 'use_ft_sensor', 'require_wrench']))
        measured_gains = list(params.values[0].double_array_value)
        if (measured_gains != [gain] * 3 + [0.] * 3
                or not all(p.bool_value for p in params.values[1:])):
            raise RuntimeError('Active MATCH profile differs from the mock test configuration')
        dwell(.65, controller, 0.)
        baseline = forward(WORKER, states[-1][1])[:3, 3]
        dwell(3.2, controller, WRENCH_N)
        pose = forward(WORKER, states[-1][1])[:3, 3]
        response = dict(effective_gain_m_n=measured_gains[0], injected_force_n=WRENCH_N,
                        filtered_force_n=float(forces[controller]),
                        equilibrium_target_shift_m=float(targets[controller][0, 3] - equilibria[controller][0, 3]),
                        actual_tool0_shift_m=float(pose[0] - baseline[0]))
        if abs(response['filtered_force_n'] - WRENCH_N) > .2:
            raise RuntimeError('Synthetic wrench did not reach the MATCH F/T state interface')
        dwell(2.5 if gain else .2, controller, 0.)
        return response

    def object_poses(state):
        return [reference.bases[arm] @ forward(arm, state) @ reference.from_tcp[arm] for arm in HOLDERS]

    def replay():
        action = ActionClient(node, FollowJointTrajectory, JTC + '/follow_joint_trajectory')
        if not action.wait_for_server(timeout_sec=6.):
            raise RuntimeError('Mock holder trajectory action unavailable')
        result = FollowJointTrajectory.Goal()
        start = node.get_clock().now() + Duration(seconds=.75)
        result.trajectory.header.stamp = (start + Duration(seconds=HOLDER_PHASE_SHIFT_S)).to_msg()
        result.trajectory.joint_names = [name for arm in HOLDERS for name in names[arm]]
        for index, stamp in enumerate(reference.times):
            result.trajectory.points.append(JointTrajectoryPoint(
                positions=np.concatenate([reference.positions[arm][index] for arm in HOLDERS]).tolist(),
                velocities=np.concatenate([reference.velocities[arm][index] for arm in HOLDERS]).tolist(),
                accelerations=np.concatenate([reference.accelerations[arm][index] for arm in HOLDERS]).tolist(),
                time_from_start=Duration(seconds=float(stamp)).to_msg()))
        start_time = start.nanoseconds * 1e-9
        ready = action.send_goal_async(result)
        spin_until(ready.done, 3., 'sending the right holder trajectories')
        handle = ready.result()
        if not handle.accepted:
            raise RuntimeError('Mock holder reference was rejected')
        outcome = handle.get_result_async()
        trace, delays = [], []
        error_pos, error_angle, error_axial, error_lateral = [], [], [], []
        closure_pos, closure_angle = [], []
        delayed_error, predicted_error, phase_error = [], [], []
        previous, peak_joint = None, 0.
        begin = time.monotonic()
        while time.monotonic() - begin <= reference.times[-1] + 4.:
            rclpy.spin_once(node, timeout_sec=.01)
            if len(states) < 12 or states[-1] is previous:
                continue
            latest = previous = states[-1]
            delayed_index = next((i for i in range(len(states) - 2, 0, -1)
                                  if states[i][0] <= latest[0] - DELAY_S), None)
            if delayed_index is None:
                continue
            first, second = states[delayed_index - 1], states[delayed_index]
            sensor_interval = second[0] - first[0]
            interval = latest[0] - second[0]
            if not 0. < sensor_interval <= .04 or interval > .12:
                continue
            prior = mean_pose(object_poses(first[1]))
            lagged = mean_pose(object_poses(second[1]))
            twist = pose_twist(prior, lagged, sensor_interval)
            predicted = predict_pose(lagged, twist, interval)
            phase = float(np.clip(latest[0] - start_time, 0., reference.times[-1]))
            gap = float(reference.distance(phase))
            rate = float(reference.distance(phase, 1))
            if compensated:
                object_pose, object_twist = predicted, twist
            else:
                object_pose = mean_pose(object_poses(reference.holder_state(phase)))
                previous_pose = mean_pose(object_poses(reference.holder_state(phase - .005)))
                object_twist = pose_twist(previous_pose, object_pose, .005)
            nominal, feed = grasp_target(object_pose, reference.offsets[WORKER], reference.axis,
                                         gap, rate, object_twist)
            nominal_base = reference.worker_base @ nominal
            equilibrium = equilibria[POSITIVE]
            linear_error = nominal_base[:3, 3] - equilibrium[:3, 3]
            rotation_error = Rotation.from_matrix(nominal_base[:3, :3] @ equilibrium[:3, :3].T).as_rotvec()
            basis = reference.worker_base[:3, :3]
            command(POSITIVE, np.r_[limited(basis @ feed[:3] + 2. * linear_error, LIMITS['max_linear_velocity']),
                                    limited(basis @ feed[3:] + 2. * rotation_error, LIMITS['max_angular_velocity'])])
            if latest[0] < start_time:
                continue
            pair = object_poses(latest[1])
            measured_object = mean_pose(pair)
            desired, _ = grasp_target(measured_object, reference.offsets[WORKER],
                                      reference.axis, gap, rate, np.zeros(6))
            delayed_target, _ = grasp_target(lagged, reference.offsets[WORKER], reference.axis,
                                             gap, rate, np.zeros(6))
            predicted_target, _ = grasp_target(predicted, reference.offsets[WORKER], reference.axis,
                                               gap, rate, np.zeros(6))
            measured = reference.bases[WORKER] @ forward(WORKER, latest[1])
            position, angle = pose_error(measured, desired)
            deviation = desired[:3, 3] - measured[:3, 3]
            axis = desired[:3, :3] @ reference.axis
            axial = float(deviation @ axis)
            lateral = float(np.linalg.norm(deviation - axial * axis))
            closure_position, closure_rotation = pose_error(*pair)
            predicted_position, _ = pose_error(predicted_target, desired)
            delayed_position, _ = pose_error(delayed_target, desired)
            error_pos.append(position)
            error_angle.append(angle)
            error_axial.append(axial)
            error_lateral.append(lateral)
            closure_pos.append(closure_position)
            closure_angle.append(closure_rotation)
            predicted_error.append(predicted_position)
            delayed_error.append(delayed_position)
            delays.append(interval)
            prior_state = states[-2]
            sample_dt = latest[0] - prior_state[0]
            if sample_dt > 0:
                peak_joint = max(peak_joint, max(abs(latest[1][name] - prior_state[1][name])
                                                 for name in all_names) / sample_dt)
            if not trace or phase - trace[-1]['time_s'] >= .05:
                holder_phase = max(0., phase - HOLDER_PHASE_SHIFT_S)
                observed = np.asarray([latest[1][name] for arm in HOLDERS for name in names[arm]])
                measured_phase = None
                if np.linalg.norm(reference.velocity(holder_phase)) > .002:
                    match = minimize_scalar(lambda t: np.linalg.norm(reference.interpolation(t) - observed),
                                            bounds=(max(0., holder_phase - .15),
                                                    min(reference.times[-1], holder_phase + .15)),
                                            method='bounded')
                    measured_phase = float(match.x)
                    phase_error.append(phase - measured_phase)
                trace.append(dict(time_s=phase, left_offset_m=gap, actual_offset_m=gap + axial,
                                  desired_tcp_world_m=desired[:3, 3].tolist(),
                                  actual_tcp_world_m=measured[:3, 3].tolist(),
                                  holder_object_position_spread_m=closure_position,
                                  lateral_error_m=lateral, orientation_error_rad=angle,
                                  measured_holder_phase_s=measured_phase))
            if outcome.done() and latest[0] >= start_time + reference.times[-1] + .2:
                break
        if not outcome.done() or outcome.result().result.error_code != 0 or not trace:
            raise RuntimeError('Mock holder JTC did not finish the measured replay')
        if len(error_pos) < 2 or trace[-1]['time_s'] < reference.times[-1] - .15:
            raise RuntimeError('Incomplete timestamped Mock trajectory')
        return dict(
            arm_count=len(ARMS), samples=len(error_pos), duration_s=float(reference.times[-1]),
            peak_joint_speed_rad_s=peak_joint, tcp_position_error_m=metrics(error_pos),
            tcp_orientation_error_rad=metrics(error_angle), axial_offset_error_m=metrics(error_axial),
            lateral_offset_error_m=metrics(error_lateral), imposed_holder_phase_shift_s=HOLDER_PHASE_SHIFT_S,
            measured_holder_phase_lag_s=metrics(phase_error) if phase_error else None,
            holder_object_position_spread_m=metrics(closure_pos), holder_object_orientation_spread_rad=metrics(closure_angle),
            delay_compensation=dict(injected_delay_s=DELAY_S, sample_age_s=metrics(delays),
                                    uncompensated_tcp_position_error_m=metrics(delayed_error),
                                    predicted_tcp_position_error_m=metrics(predicted_error)),
            trace=trace)

    log_path = directory / 'manager.log'
    try:
        with log_path.open('w') as log:
            process = subprocess.Popen(
                ['ros2', 'run', 'controller_manager', 'ros2_control_node', '--ros-args',
                 '--params-file', str(arguments), '-r', '__ns:=' + namespace],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                robot_description.publish(String(data=description))
                components = manager_service(ListHardwareComponents, 'list_hardware_components',
                                             ListHardwareComponents.Request()).component
                if len(components) != 1 or components[0].plugin_name != 'mock_components/GenericSystem':
                    raise RuntimeError('Run exclusively with a dedicated GenericSystem manager')
                all_controllers = ('joint_state_broadcaster', WRENCH, JTC, ZERO, POSITIVE)
                for name in all_controllers:
                    manager_service(LoadController, 'load_controller', LoadController.Request(name=name))
                    manager_service(ConfigureController, 'configure_controller', ConfigureController.Request(name=name))
                switch(all_controllers[:-1])
                spin_until(lambda: len(states) > 12 and ZERO in equilibria and wrench_input.get_subscription_count() > 0,
                           5., 'initializing mock sensors and joints')
                expected_entry, _ = grasp_target(mean_pose(object_poses(states[-1][1])), reference.offsets[WORKER],
                                                  reference.axis, float(reference.distance(0.)), 0., np.zeros(6))
                entry_error = pose_error(expected_entry, reference.bases[WORKER] @ forward(WORKER, states[-1][1]))
                if entry_error[0] > .002 or entry_error[1] > .03:
                    raise RuntimeError(f'Mock reference does not begin at the reviewed stand-off: {entry_error}')
                if compensated:
                    zero = compliance(ZERO, 0.)
                switch((POSITIVE,), (ZERO,))
                if compensated:
                    positive = compliance(POSITIVE, ADMITTANCE_M_N)
                    report['compliance'] = dict(zero=zero, positive=positive, stationary_external_wrench=True)
                    if (abs(zero['actual_tool0_shift_m']) > .00025
                            or positive['actual_tool0_shift_m'] < .0005
                            or abs(positive['equilibrium_target_shift_m'] - WRENCH_N * ADMITTANCE_M_N) > .0002):
                        raise RuntimeError('Measured mock compliance response differs from its effective gains')
                else:
                    dwell(.65, POSITIVE, 0.)
                return replay()
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(4.)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
    except Exception:
        report['manager_log_tail'] = log_path.read_text(errors='replace')[-9000:]
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--plan', type=Path)
    inputs.add_argument('--self-test', action='store_true', help='Run an artificial synchronization reference')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.plan and args.output in {args.plan.resolve(), *(args.plan.parent.resolve() / name for name in
            ('mock_reference.json', 'proof.json', 'controller.json'))}:
        parser.error('Output must be distinct from the offline plan and its proof')
    for name in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_SUPER_CLIENT',
                 'CYCLONEDDS_URI', 'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(name, None)
    os.environ.update(ROS_DOMAIN_ID=DOMAIN, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    os.environ.pop('ROS_LOCALHOST_ONLY', None)

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt('ROS Mock interrupted')

    signal.signal(signal.SIGTERM, interrupt)
    report = dict(schema_version=1, success=False, fixture=bool(args.self_test), environment=dict(
        backend='ros2_control/GenericSystem', ros_domain_id=int(DOMAIN), hardware_started=False,
        left_controller='mur_control/IntegratedCartesianAdmittanceController',
        left_command_limits=LIMITS),
        limitations=[
            'GenericSystem kinematics and synthetic stationary wrench, without finger contact or physical load.',
            'One Mock JTC drives both holders with an imposed phase shift against the common approach schedule.',
            'Feedback comparison uses Mock joint-state timestamps with an imposed sensing delay.',
            'Measurements characterize the Mock controller replay. Hardware trajectory approval is separate.',
        ])
    with tempfile.TemporaryDirectory(prefix='uwa-carton-sync-mock-') as temp:
        directory = Path(temp)
        os.environ['ROS_LOG_DIR'] = str(directory / 'ros-logs')
        try:
            if args.plan:
                path, digest = reference_path(args.plan.resolve())
                report['mock_reference_sha256'] = digest
                raw = json.loads(path.read_text())
                model_file = path.with_name('robot.urdf')
                if (raw.get('tcp_frame') != 'tool0' or raw.get('model_urdf') != model_file.name
                        or sha256(model_file) != raw.get('model_urdf_sha256')):
                    raise ValueError('Calibrated Mock model differs from the offline reference')
                report['model_urdf_sha256'] = raw['model_urdf_sha256']
                source = model_file.read_text()
            else:
                source = None
            model = arm_description(directory, source)
            text = ET.tostring(model, encoding='unicode')
            chains = {arm: Chain(text, arm + '_base_link', arm + '_tool0') for arm in ARMS}
            reference = fixture(chains) if args.self_test else Reference(raw)
            description = mock_description(model, reference)
            for method, compensated in (('replay', True), ('time_only_baseline', False)):
                isolated = directory / method
                isolated.mkdir()
                report[method] = run_experiment(isolated, reference, chains, description, report,
                                                compensated=compensated)
            baseline = report['time_only_baseline']
            replay = report['replay']
            report['comparison'] = dict(
                tcp_position_rmse_improvement_m=baseline['tcp_position_error_m']['rmse'] - replay['tcp_position_error_m']['rmse'],
                tcp_orientation_rmse_improvement_rad=baseline['tcp_orientation_error_rad']['rmse'] - replay['tcp_orientation_error_rad']['rmse'],
                mock_tracking_corridor_m=.005, mock_tracking_corridor_rad=np.deg2rad(2.))
            if (report['comparison']['tcp_position_rmse_improvement_m'] <= 0.
                    or replay['tcp_position_error_m']['max'] > report['comparison']['mock_tracking_corridor_m']
                    or replay['tcp_orientation_error_rad']['max'] > report['comparison']['mock_tracking_corridor_rad']):
                raise RuntimeError('Mock synchronization did not improve the baseline within the tracking corridor')
            report['success'] = True
        except (Exception, KeyboardInterrupt) as error:
            report['error'] = str(error) or 'ROS Mock interrupted'
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(f"ROS Mock {'completed' if report['success'] else 'failed: ' + report['error']}. {args.output}")
    return 0 if report['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
