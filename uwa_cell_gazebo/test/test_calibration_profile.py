"""Measured optics, nominal world anchors, and consistent consumer kinematics."""
from copy import deepcopy
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from uwa_cell_gazebo.calibration_profile import load_profile
from uwa_cell_description.configuration import default_layout_path, write_layout_reference
from uwa_cell_gazebo.configuration import load_layout, nominal_layout_path, render_description
from uwa_cell_gazebo.charuco_views import Chain


def test_user_fixed_base_bindings_include_left_front_without_changing_optics(tmp_path):
    layout = load_layout()
    profile = layout['calibration']
    assert profile['base_binding_policy']['authorized_by'] == 'user'
    assert profile['base_binding_policy']['revisit_only_on_observed_issue'] is True
    description = render_description(layout, tmp_path)[0]
    for rid in ('left_front', 'left_rear', 'right_front', 'right_rear'):
        arm = profile['robots'][rid]
        assert arm['quality_status']['base_binding'] == 'fixed_user_accepted'
        np.testing.assert_allclose(Chain(description, rid+'_base_link',
            rid+'_measured_board_frame').forward({}), arm['base_binding']['T_base_board'], atol=1e-12)
    assert 'fit' not in profile['robots']['left_front']
    source = json.loads((Path(profile['file']).parent / 'left_front_base_binding_source.json').read_text())
    assert source['passed'] is False  # Historical measurement remains unchanged.


def test_default_model_renders_measured_world_anchors_and_preserves_housing(tmp_path):
    nominal = load_layout(nominal_layout_path())
    measured = load_layout()
    raw = render_description(nominal, tmp_path)[0]
    calibrated = render_description(measured, tmp_path)[0]
    geometry = measured['physical_geometry']
    for section, suffix in (('T_world_base', '_base_link'), ('T_world_board', '_charuco'),
                            ('T_world_table_top', '_table_top')):
        for name, pose in geometry[section].items():
            np.testing.assert_allclose(Chain(calibrated, 'world', name+suffix).forward({}), pose, atol=1e-10)
    bases = geometry['T_world_base']
    distance = np.linalg.norm(np.asarray(bases['right_rear'])[:3, 3] - np.asarray(bases['right_front'])[:3, 3])
    assert distance == pytest.approx(1.400215, abs=1e-6)
    snapshot = tmp_path/'snapshot.yaml'
    write_layout_reference(default_layout_path(), snapshot)
    assert load_layout(snapshot) == measured
    for rid in nominal['robots']:
        assert nominal['robots'][rid]['initial_positions'] == measured['robots'][rid]['initial_positions']
        for suffix in ('wrist_camera_link', 'robotiq_85_base_link'):
            np.testing.assert_allclose(Chain(raw, rid+'_tool0', rid+'_'+suffix).forward({}),
                                       Chain(calibrated, rid+'_tool0', rid+'_'+suffix).forward({}))
    for rid in ('left_rear', 'right_rear', 'right_front'):
        arm = measured['calibration']['robots'][rid]
        np.testing.assert_allclose(Chain(calibrated, rid+'_tool0',
            rid+'_wrist_camera_optical_frame').forward({}), arm['fit']['T_tool0_camera'], atol=1e-12)
        np.testing.assert_allclose(Chain(calibrated, rid+'_base_link',
            rid+'_measured_board_frame').forward({}), arm['base_binding']['T_base_board'], atol=1e-12)
    front = measured['calibration']['robots']['right_front']
    assert front['quality_status']['handeye'] == 'operator_accepted_below_threshold'
    assert front['fit']['passed'] is False


def test_camera_support_collision_matches_mount_and_stays_below_camera(tmp_path):
    from uwa_cell_gazebo.overview import camera_config, camera_keys, support_collision

    layout = load_layout()
    model, _ = render_description(layout, tmp_path, image_sensors=False)
    root = ET.fromstring(model)
    for camera in camera_keys(layout):
        name = camera + '_support_collision'
        centre = Chain(model, 'world', name).forward({})[:3, 3]
        cylinder = root.find(f"link[@name='{name}']/collision/geometry/cylinder")
        _, radius, _ = support_collision(layout, camera)
        assert float(cylinder.get('radius')) == pytest.approx(radius + .04)
        assert camera_config(layout, camera)['xyz'][2] - centre[2] - float(cylinder.get('length')) / 2 >= .025 - 1e-9


def test_intrinsics_and_sensor_frame_match_measured_optical_frame(tmp_path):
    layout = load_layout()
    description = render_description(layout, tmp_path)[0]
    root = ET.fromstring(description)
    from scipy.spatial.transform import Rotation
    for rid in ('left_rear', 'right_front', 'right_rear'):
        arm = layout['calibration']['robots'][rid]
        sensor = root.find(f"gazebo[@reference='{rid}_wrist_camera_link']/sensor")
        camera = sensor.find('camera')
        k = np.asarray(arm['camera']['camera_matrix'])
        intrinsics = camera.find('lens/intrinsics')
        assert float(intrinsics.findtext('fx')) == k[0, 0]
        assert float(intrinsics.findtext('cy')) == k[1, 2]
        assert [float(camera.findtext('distortion/'+name)) for name in
                ('k1', 'k2', 'p1', 'p2', 'k3')] == arm['camera']['distortion']
        optical = Chain(description, rid+'_wrist_camera_link', rid+'_wrist_camera_optical_frame').forward({})
        pose = np.fromstring(sensor.findtext('pose'), sep=' ')
        gz_rotation = Rotation.from_euler('xyz', pose[3:]).as_matrix()
        np.testing.assert_allclose(pose[:3], optical[:3, 3], atol=1e-12)
        np.testing.assert_allclose(gz_rotation[:, 0], optical[:3, 2], atol=1e-12)
        np.testing.assert_allclose(gz_rotation[:, 1], -optical[:3, 0], atol=1e-12)


def test_corruption_and_failed_front_handeye_cannot_be_activated(tmp_path):
    layout = load_layout()
    source = Path(layout['calibration']['file']).parent
    shutil.copytree(source, tmp_path/'profile')
    path = tmp_path/'profile/profile.json'
    data = json.loads(path.read_text())
    data['robots']['right_front']['operator_acceptance'].pop('handeye')
    data['robots']['right_front']['handeye'] = data['robots']['right_front']['rejected_handeye']
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match='failed independent validation'):
        load_profile(path)
    path.write_bytes((source/'profile.json').read_bytes())
    target = tmp_path/'profile/right_rear_kinematics.yaml'
    target.write_text(target.read_text()+'\n# changed\n')
    with pytest.raises(ValueError, match='checksum mismatch'):
        load_profile(path)


def test_model_snapshot_roundtrip_and_image_mode_mismatch(tmp_path):
    layout = load_layout()
    render_description(layout, tmp_path)
    again = load_layout(tmp_path/'layout.yaml')
    assert again['calibration']['sha256'] == layout['calibration']['sha256']
    assert again['robots'] == layout['robots']
    from uwa_cell_gazebo.calibration_profile import apply_layout
    changed = deepcopy(layout)
    changed['robots']['right_rear']['tools']['camera_width'] = 1280
    with pytest.raises(ValueError, match='image mode'):
        apply_layout(changed, layout['calibration'])
