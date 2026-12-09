import importlib.util
import io
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from uwa_cell_description.configuration import ROBOT_IDS, joint_names, load_layout
from uwa_cell_visualization.live_arm_state import measured_joints
from uwa_cell_visualization.live_distance_inputs import CameraInput, camera_calibration


def test_receive_uses_frame_intrinsics_and_depth_to_rgb_transform():
    world_from_rgb = np.eye(4)
    world_from_rgb[1, 3] = 2.0
    rgb_from_depth = np.eye(4)
    rgb_from_depth[0, 3] = 0.037
    k = [[400., 0., 1.], [0., 400., 0.5], [0., 0., 1.]]
    depth = np.array([[0, 1005], [840, 1600]], dtype='<u2')
    header = dict(type='depth', device_id='oak', width=2, height=2, sequence=23,
                  device_time_s=10.5, k=k, rgb_from_depth=rgb_from_depth.tolist(), bytes=depth.nbytes)
    camera = CameraInput('test', [], 'oak', world_from_rgb)
    camera._read(io.BytesIO(json.dumps(header).encode() + b'\n' + depth.tobytes()))
    snapshot = camera.snapshot()
    assert snapshot.state == 'LIVE'
    assert snapshot.frame.sequence == 23
    np.testing.assert_array_equal(snapshot.frame.depth_mm, depth)
    np.testing.assert_allclose(snapshot.frame.k, k)
    np.testing.assert_allclose(snapshot.frame.world_from_depth, world_from_rgb @ rgb_from_depth)

    header['device_id'] = 'another camera'
    with pytest.raises(ValueError, match='unexpected camera'):
        camera._read(io.BytesIO(json.dumps(header).encode() + b'\n'))


@pytest.mark.parametrize(('window', 'expected'), [(1, 1030), (3, 1000)])
def test_receive_filters_unique_frames_and_preserves_ir_status(window, expected):
    camera = CameraInput('test', [], 'oak', np.eye(4), temporal_frames=window)
    wire = io.BytesIO()
    wire.write(b'{"type":"ir","intensity":0.35,"detail":""}\n')
    for sequence, values in enumerate([[1000, 1000], [1000, 1000], [1030, 0]]):
        depth = np.asarray([values], dtype='<u2')
        header = dict(type='depth', device_id='oak', width=2, height=1, sequence=sequence,
                      device_time_s=sequence / 10.0, k=np.eye(3).tolist(),
                      rgb_from_depth=np.eye(4).tolist(), bytes=depth.nbytes)
        wire.write(json.dumps(header).encode() + b'\n' + depth.tobytes())
    wire.seek(0)
    camera._read(wire)
    snapshot = camera.snapshot()
    assert snapshot.ir_intensity == 0.35 and not snapshot.ir_detail
    np.testing.assert_array_equal(snapshot.frame.depth_mm, [[expected, 0]])


def test_arm_state_publishes_only_measured_fresh_joint_groups():
    live, old, invalid, missing = ROBOT_IDS
    records = {live: {'age_s': 0.1, 'q': [0.2] * 6}, old: {'age_s': 0.95, 'q': [0.1] * 6},
               invalid: {'age_s': 0.0, 'q': [0.1] * 5 + [float('nan')]}}
    names, positions, unavailable = measured_joints(records, transport_age=0.1)
    assert names == joint_names(live)
    assert positions == [0.2] * 6
    assert unavailable == [old, invalid, missing]


def test_preview_uses_calibrated_cell_with_only_measured_movable_joints():
    launch_file = Path(__file__).resolve().parents[1] / 'launch/distance_field.launch.py'
    spec = importlib.util.spec_from_file_location('distance_field_launch', launch_file)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    layout = load_layout()
    robot = ET.fromstring(launch.preview_description(layout))
    links = {link.get('name') for link in robot.findall('link')}
    joints = robot.findall('joint')
    assert {joint.get('name') for joint in joints if joint.get('type') != 'fixed'} == {
        name for arm in ROBOT_IDS for name in joint_names(arm)}
    assert all(joint.find(role).get('link') in links for joint in joints for role in ('parent', 'child'))
    assert robot.find('gazebo') is None and robot.find('ros2_control') is None
    poses = camera_calibration(layout)
    assert set(poses) == {'oak4', 'oak_usb'}
    assert poses['oak4'][1][0, 3] == pytest.approx(0.8267, abs=0.001)
