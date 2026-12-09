#!/usr/bin/env python3
"""Exercise actual probe plugin with synthetic joints and force, on LOCALHOST domain 67."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

os.environ['ROS_DOMAIN_ID'] = '67'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import ConfigureController, LoadController, SwitchController
from geometry_msgs.msg import Vector3
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID
from uwa_cell_protection.srv import GetProbeStatus, PrepareProbe
import yaml


ARM = 'mock_'
JOINTS = [f'{ARM}joint_{n}' for n in range(6)]
NAMESPACE = '/uwa_mock_directional_probe'
CONTROLLER = NAMESPACE + '/joint_trajectory_controller'
FORCE = ('tcp_fts_sensor', {'force.x': 0., 'force.y': 0., 'force.z': 0.})
STAMP = ('rtde_sample', {'device_timestamp': 0.})
ORIENTATION = ('tcp_pose', {'orientation.x': 0., 'orientation.y': 0.,
                            'orientation.z': 0., 'orientation.w': 1.})


def description():
    links = '<link name="base"/>' + ''.join(f'<link name="link_{n}"/>' for n in range(6))
    joints = ''.join(f'<joint name="{j}" type="revolute"><parent link="{parent}"/>'
                     f'<child link="link_{n}"/><axis xyz="0 0 1"/>'
                     '<limit lower="-3" upper="3" effort="10" velocity="0.1"/></joint>'
                     for n, j in enumerate(JOINTS)
                     for parent in [f'link_{n-1}' if n else 'base'])
    control = ''.join(f'<joint name="{j}"><command_interface name="position"/>'
                      '<state_interface name="position"/><state_interface name="velocity"/></joint>'
                      for j in JOINTS)
    for component, fields in (FORCE, STAMP, ORIENTATION):
        states = ''.join(f'<state_interface name="{key}"><param name="initial_value">{value}</param>'
                         '</state_interface>' for key, value in fields.items())
        control += f'<sensor name="{ARM}{component}">{states}</sensor>'
    return ('<robot name="probe_mock">' + links + joints +
            '<ros2_control name="mock" type="system"><hardware>'
            '<plugin>mock_components/GenericSystem</plugin>'
            '<param name="calculate_dynamics">true</param>'
            '<param name="mock_sensor_commands">true</param></hardware>' + control +
            '</ros2_control></robot>')


def configuration(path):
    manager = {'update_rate': 100,
               'joint_trajectory_controller': {'type': 'uwa_cell_protection/PausableJointTrajectoryController'}}
    params = {NAMESPACE + '/controller_manager': {'ros__parameters': manager},
              CONTROLLER: {'ros__parameters': {'probe_prefix': ARM, 'joints': JOINTS,
                  'command_interfaces': ['position'], 'state_interfaces': ['position', 'velocity'],
                  'allow_trajectory_replacement': False,
                  'constraints': {'stopped_velocity_tolerance': .01, 'goal_time': 2.0}}}}
    for name, (component, fields) in (('test_force', FORCE), ('test_stamp', STAMP)):
        manager[name] = {'type': 'forward_command_controller/MultiInterfaceForwardCommandController'}
        params[NAMESPACE + '/' + name] = {'ros__parameters': {'joint': ARM + component,
                                                             'interface_names': list(fields)}}
    for name in ('joint_trajectory_controller', 'test_force', 'test_stamp'):
        manager[name]['params_file'] = str(path)
    path.write_text(yaml.safe_dump(params))


def run(node):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    robot = node.create_publisher(String, NAMESPACE + '/robot_description', qos)
    force = node.create_publisher(Float64MultiArray, NAMESPACE + '/test_force/commands', 10)
    stamp = node.create_publisher(Float64MultiArray, NAMESPACE + '/test_stamp/commands', 10)
    pause = node.create_publisher(String, CONTROLLER + '/pause_command', qos)
    positions, pause_status = [], []
    def read_position(msg):
        if msg.feedback.positions:
            positions.append(msg.feedback.positions[0])

    node.create_subscription(JointTrajectoryControllerState, CONTROLLER + '/controller_state',
                             read_position, 10)
    node.create_subscription(String, CONTROLLER + '/pause_status',
                             lambda msg: pause_status.append(json.loads(msg.data)), qos)
    active_clock = True
    device_stamp = 0.0

    def tick():
        nonlocal device_stamp
        if active_clock:
            device_stamp += .01
            stamp.publish(Float64MultiArray(data=[device_stamp]))

    node.create_timer(.01, tick)

    def until(predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise AssertionError(f'Timeout, pause={pause_status[-1:]}, position={positions[-1:]}')
            rclpy.spin_once(node, timeout_sec=.01)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        until(lambda: time.monotonic() >= deadline)

    def response(client, request):
        assert client.wait_for_service(timeout_sec=8), client.srv_name
        future = client.call_async(request)
        until(future.done)
        return future.result()

    def manager_call(service, name, request):
        client = node.create_client(service, NAMESPACE + '/controller_manager/' + name)
        assert response(client, request).ok, name
        node.destroy_client(client)

    robot.publish(String(data=description()))
    names = ['joint_trajectory_controller', 'test_stamp', 'test_force']
    for name in names:
        manager_call(LoadController, 'load_controller', LoadController.Request(name=name))
        manager_call(ConfigureController, 'configure_controller', ConfigureController.Request(name=name))
    manager_call(SwitchController, 'switch_controller', SwitchController.Request(
        activate_controllers=names, strictness=2))
    action = ActionClient(node, FollowJointTrajectory, CONTROLLER + '/follow_joint_trajectory')
    prepare = node.create_client(PrepareProbe, CONTROLLER + '/prepare_probe')
    report = node.create_client(GetProbeStatus, CONTROLLER + '/get_probe_status')
    assert action.wait_for_server(timeout_sec=5.)
    assert not response(report, GetProbeStatus.Request(goal_id=UUID())).success

    def status(goal_id):
        return response(report, GetProbeStatus.Request(goal_id=goal_id))

    def start(start_position, end, duration, lead=.2, quintic=False):
        identity = UUID(uuid=list(uuid.uuid4().bytes))
        armed = response(prepare, PrepareProbe.Request(goal_id=identity,
                         direction_base=Vector3(x=1.), force_threshold_n=4.))
        assert armed.success, armed.message
        until(lambda: status(identity).state == 'ready')
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = JOINTS
        request.trajectory.header.stamp = (node.get_clock().now() + Duration(seconds=lead)).to_msg()
        request.trajectory.points = [JointTrajectoryPoint(positions=[q] * 6,
                                     time_from_start=Duration(seconds=t).to_msg())
                                     for t, q in ((0., start_position), (duration, end))]
        if quintic:
            for point in request.trajectory.points:
                point.velocities = [0.] * 6
                point.accelerations = [0.] * 6
        future = action.send_goal_async(request, goal_uuid=identity)
        until(future.done)
        handle = future.result()
        assert handle.accepted
        return identity, handle

    def publish_pause(generation, stopped):
        pause.publish(String(data=json.dumps({'generation': generation, 'paused': stopped})))
        until(lambda: pause_status and pause_status[-1]['generation'] == generation)

    identity, handle = start(0., .3, 4.)
    result = handle.get_result_async()
    until(lambda: positions and positions[-1] > .03)
    active_clock = False
    force.publish(Float64MultiArray(data=[-6., 0., 0.]))
    spin(.15)
    position_without_packets = positions[-1]
    spin(.15)
    assert positions[-1] == position_without_packets and status(identity).state == 'running'
    active_clock = True
    until(lambda: status(identity).state == 'braking')
    publish_pause(1, True)
    until(result.done)
    contact = status(identity)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED and contact.state == 'force_limit', contact
    assert contact.trigger_force_n == 6. and contact.peak_force_n == 6.
    assert contact.trigger_device_timestamp == contact.brake_started_device_timestamp
    assert contact.stopped_device_timestamp > contact.trigger_device_timestamp
    assert 0.03 < contact.trigger_positions[0] <= contact.stopped_positions[0] < .3
    assert contact.trigger_phase_s < contact.stopped_command_phase_s < 4.0
    assert math.isclose(contact.stopped_command_phase_s * .3 / 4., contact.stopped_command_positions[0],
                        abs_tol=1e-7)
    stopped = positions[-1]
    publish_pause(2, False)
    spin(.3)
    assert positions[-1] == stopped

    force.publish(Float64MultiArray(data=[0., 0., 0.]))
    spin(.1)
    identity, handle = start(stopped, stopped + .04, 1.0, lead=1.0)
    result = handle.get_result_async()
    force.publish(Float64MultiArray(data=[-6., 0., 0.]))
    until(result.done)
    prestart = status(identity)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED and prestart.state == 'force_limit'
    assert prestart.stopped_command_phase_s == 0.0
    spin(1.1)
    assert math.isclose(positions[-1], stopped, abs_tol=1e-7)

    force.publish(Float64MultiArray(data=[0., 0., 0.]))
    spin(.1)
    identity, handle = start(stopped, stopped + .05, 4.0, quintic=True)
    result = handle.get_result_async()
    until(lambda: positions[-1] > stopped + .0125)
    force.publish(Float64MultiArray(data=[-6., 0., 0.]))
    until(result.done)
    contact = status(identity)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED and contact.state == 'force_limit'
    assert 0.0 < contact.stopped_command_phase_s - contact.trigger_phase_s < .20
    stopped = contact.stopped_command_positions[0]

    force.publish(Float64MultiArray(data=[0., 0., 0.]))
    spin(.1)
    identity, handle = start(stopped, stopped + .04, 1.0)
    result = handle.get_result_async()
    until(result.done)
    until(lambda: status(identity).state == 'travel_exhausted')
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert status(identity).stopped_command_phase_s == 1.0
    assert math.isclose(positions[-1], stopped + .04, abs_tol=1e-7)

    identity, handle = start(positions[-1], positions[-1] + .15, 2.0)
    result = handle.get_result_async()
    spin(.5)
    canceled = handle.cancel_goal_async()
    until(canceled.done)
    until(result.done)
    assert result.result().status == GoalStatus.STATUS_CANCELED and status(identity).state == 'canceled'

    identity, handle = start(positions[-1], positions[-1] + .15, 2.0)
    result = handle.get_result_async()
    spin(.5)
    device_stamp = -1.0
    until(result.done)
    assert result.result().status == GoalStatus.STATUS_ABORTED
    assert status(identity).state == 'measurement_unavailable'

    identity = UUID(uuid=list(uuid.uuid4().bytes))
    request = PrepareProbe.Request(goal_id=identity, direction_base=Vector3(x=1.), force_threshold_n=4.)
    assert response(prepare, request).success
    manager_call(SwitchController, 'switch_controller', SwitchController.Request(
        deactivate_controllers=['joint_trajectory_controller'], strictness=2))
    assert status(identity).state == 'controller_error'
    request.goal_id = UUID(uuid=list(uuid.uuid4().bytes))
    assert not response(prepare, request).success
    print('Probe controller passed fresh-force, frozen-path, pause/resume, travel, cancel and invalid RTDE checks')


def main():
    rclpy.init()
    node = rclpy.create_node('directional_probe_mock')
    with tempfile.TemporaryDirectory(prefix='uwa-probe-mock-') as directory:
        path = Path(directory)
        config = path / 'controllers.yaml'
        configuration(config)
        with (path / 'manager.log').open('w+') as log:
            manager = subprocess.Popen(['ros2', 'run', 'controller_manager', 'ros2_control_node',
                '--ros-args', '--params-file', str(config), '-r', '__ns:=' + NAMESPACE],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                run(node)
            except BaseException:
                log.flush()
                print((path / 'manager.log').read_text()[-16000:])
                raise
            finally:
                os.killpg(manager.pid, signal.SIGINT)
                try:
                    manager.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(manager.pid, signal.SIGKILL)
                    manager.wait()
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
