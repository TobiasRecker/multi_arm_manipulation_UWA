"""Read-only view of stereo depth and measured joints in the real UWA cell."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from uwa_cell_description.configuration import (
    ROBOT_IDS, default_layout_path, gripper_joint, load_layout, render_cell_urdf,
)


NAMESPACE = '/uwa_cell/live_distance_field'


def preview_description(layout):
    with TemporaryDirectory(prefix='uwa-live-distance-field-') as directory:
        root = ET.fromstring(render_cell_urdf(layout, directory))
    for element in root.findall('gazebo') + root.findall('ros2_control'):
        root.remove(element)

    # The existing N100 topic reports six arm joints. Keep the fixed gripper bodies.
    finger_joints = {gripper_joint(arm) for arm in ROBOT_IDS}
    joints = root.findall('joint')
    removed_links = {joint.find('child').get('link') for joint in joints
                     if joint.get('name') in finger_joints or joint.find('mimic') is not None}
    while True:
        descendants = {joint.find('child').get('link') for joint in joints
                       if joint.find('parent').get('link') in removed_links}
        if descendants <= removed_links:
            break
        removed_links.update(descendants)
    for joint in joints:
        if joint.find('child').get('link') in removed_links:
            root.remove(joint)
    for link in root.findall('link'):
        if link.get('name') in removed_links:
            root.remove(link)
    return ET.tostring(root, encoding='unicode')


def setup(context):
    layout_path = LaunchConfiguration('layout').perform(context)
    description = preview_description(load_layout(layout_path))
    package_share = Path(get_package_share_directory('uwa_cell_visualization'))
    oak_share = Path(get_package_share_directory('oak_camera_calibration'))
    viewer = Node(package='uwa_cell_visualization', executable='live_distance_field',
                  namespace=NAMESPACE, output='screen', parameters=[{
                      'worker_path': str(oak_share / 'tools/oak_live_depth_worker.py'),
                      'local_python': LaunchConfiguration('local_python'),
                      'ssh_config': LaunchConfiguration('ssh_config'),
                      'layout_path': layout_path,
                      'slice_z': ParameterValue(LaunchConfiguration('slice_z'), value_type=float),
                      'ir_oak4': ParameterValue(LaunchConfiguration('ir_oak4'), value_type=float),
                      'ir_usb': ParameterValue(LaunchConfiguration('ir_usb'), value_type=float),
                      'temporal_frames': ParameterValue(LaunchConfiguration('temporal_frames'), value_type=int),
                  }])
    arm_state = Node(package='uwa_cell_visualization', executable='live_arm_state',
                     namespace=NAMESPACE, output='screen',
                     parameters=[{'ssh_config': LaunchConfiguration('ssh_config')}])
    state_publisher = Node(package='robot_state_publisher', executable='robot_state_publisher',
                           namespace=NAMESPACE, output='screen', parameters=[{
                               'robot_description': ParameterValue(description, value_type=str),
                               'publish_frequency': 20.0,
                           }])
    shutdown = [EmitEvent(event=Shutdown(reason='Live distance field session ended'))]
    actions = [RegisterEventHandler(OnProcessExit(target_action=viewer, on_exit=shutdown)),
               viewer, arm_state, state_publisher]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        rviz = Node(package='rviz2', executable='rviz2', name='uwa_live_distance_field_rviz',
                    arguments=['-d', str(package_share / 'rviz/distance_field.rviz')], output='screen',
                    # Native RViz must not load GTK modules inherited from the editor snap.
                    additional_env={key: '' for key in ('GTK_PATH', 'GTK_EXE_PREFIX',
                                                        'GTK_IM_MODULE_FILE', 'GIO_MODULE_DIR',
                                                        'GSETTINGS_SCHEMA_DIR', 'GTK_MODULES')})
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=rviz, on_exit=shutdown)), rviz])
    return actions


def generate_launch_description():
    workspace = Path(os.environ.get('UWA_WS', Path.home() / 'UWA_ws'))
    return LaunchDescription([
        DeclareLaunchArgument('layout', default_value=str(default_layout_path())),
        DeclareLaunchArgument('slice_z', default_value='1.06', description='Slice height in world metres'),
        DeclareLaunchArgument('ir_oak4', default_value='0.35', description='Ethernet dot projector (0 to 1)'),
        DeclareLaunchArgument('ir_usb', default_value='0.35', description='USB dot projector (0 to 1)'),
        DeclareLaunchArgument('temporal_frames', default_value='3', choices=['1', '3'],
                              description='Temporal median window in frames (1 disables filtering)'),
        DeclareLaunchArgument('local_python', default_value=str(workspace / '.venvs/oak4/bin/python')),
        DeclareLaunchArgument('ssh_config', default_value=str(workspace / 'setup/n100/ssh_config')),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '65'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        OpaqueFunction(function=setup),
    ])
