"""Unit tests for 1:1 Sim-to-Real carton drawing extensions."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from uwa_cell_tasks.box_drawing import DrawingModel
from uwa_cell_tasks.core import configuration
from uwa_cell_tasks.operating import velocity_limits
from uwa_cell_tasks.scene import (
    add_virtual_marker_visual,
    append_obstacle_boxes,
    dynamic_sdf,
    right_table_mount_obstacles,
)

REPO = Path(__file__).resolve().parents[2]


def _minimal_right_table_urdf():
    return """<robot name="test_cell">
      <link name="world"/>
      <link name="right_table_plate">
        <collision><geometry><box size="0.8849108473712121 1.7899605789423458 0.05"/></geometry></collision>
      </link>
      <joint name="world_to_plate" type="fixed">
        <parent link="world"/><child link="right_table_plate"/>
        <origin xyz="0.4941 0.0255 0.875" rpy="0.00665 -0.00373 0.00062"/>
      </joint>
      <link name="left_rear_tool0"/>
      <joint name="world_to_tool" type="fixed">
        <parent link="world"/><child link="left_rear_tool0"/>
      </joint>
    </robot>"""


def test_right_table_mount_obstacles_and_append():
    urdf = _minimal_right_table_urdf()
    obs = right_table_mount_obstacles(urdf)
    assert [o['name'] for o in obs] == [
        'task_obstacle_right_table_clamp_and_board',
        'task_obstacle_right_table_tube',
    ]
    clamp, tube = obs
    assert clamp['lo_m'][0] < 0.86 and clamp['hi_m'][0] > 0.96
    assert clamp['lo_m'][1] < -0.20 and clamp['hi_m'][1] > 0.25
    assert tube['hi_m'][2] > 2.15
    assert len(clamp['asset_sha256']) == 64

    updated = append_obstacle_boxes(urdf, obs, inertial=True)
    root = ET.fromstring(updated)
    for name in (clamp['name'], tube['name']):
        link = root.find(f"link[@name='{name}']")
        assert link is not None
        assert link.find('collision/geometry/box') is not None
        assert link.find('inertial/mass') is not None


def test_1to1_config_and_operating_velocity_limits():
    cfg_path = REPO / 'uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml'
    recipe_path = REPO / 'setup/tasks/house_drill_home_20261120_01/fixed-drawing-recipe.json'
    cfg = configuration(cfg_path, drawing_recipe=recipe_path)
    assert cfg['measured_carton'] is True
    assert cfg['worker_arm'] == 'left_rear'
    assert cfg['pen_model'] == 'pen_grasp_v1'
    assert np.isclose(cfg['pen_length_m'], 0.2835)
    assert cfg['include_right_table_mount_collision'] is True
    assert cfg['object_anchor']['frame'] == 'right_table_top'

    names = [
        'right_front_shoulder_pan_joint',
        'left_rear_shoulder_pan_joint',
        'left_front_shoulder_pan_joint',
        'left_rear_robotiq_85_left_knuckle_joint',
    ]
    caps = velocity_limits(names, cfg)
    assert np.allclose(caps, [1.0, 1.0, 0.05, 0.05])


def test_pen_grasp_v1_visual_and_scaled_sdf(tmp_path):
    urdf = _minimal_right_table_urdf()
    vis_xml = add_virtual_marker_visual(
        urdf, worker_arm='left_rear', pen_model='pen_grasp_v1', pen_length_m=0.2835
    )
    root = ET.fromstring(vis_xml)
    link = root.find("link[@name='left_rear_tool0']")
    assert link.find("visual[@name='pen_adapter_1']") is not None
    assert link.find("visual[@name='pen_adapter_2']") is not None
    tip = link.find("visual[@name='virtual_marker_tip']/origin")
    z_tip_center = float(tip.get('xyz').split()[2])
    assert np.isclose(z_tip_center + 0.003, 0.2835)

    mesh_file = tmp_path / 'carton.dae'
    mesh_file.write_text('<COLLADA/>')
    shape_stl = tmp_path / 'part.stl'
    shape_stl.write_bytes(b'test')
    instance = {'T_world_object': np.eye(4), 'mesh_file': mesh_file}
    shapes = [{
        'vertices': [[0, 0, 0], [0.44, 0, 0], [0, 0.345, 0], [0, 0, 0.18]],
        'triangles': [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]],
        'uri': shape_stl.as_uri(),
        'analytic_box': False,
    }]
    sdf = dynamic_sdf(
        instance, shapes, {'mass_kg': 0.5, 'friction': 0.6},
        visual_scale=[1.089, 1.008, 1.102], visual_offset=(0.0, -0.00125, 0.0),
    )
    sdf_root = ET.fromstring(sdf)
    vis = sdf_root.find(".//visual[@name='photo_texture']")
    assert vis.find('pose') is not None
    assert vis.find('geometry/mesh/scale').text == '1.089 1.008 1.102'


def test_drawing_model_tool0_length():
    dm = DrawingModel.__new__(DrawingModel)
    dm.pen_length = 0.2835
    tip = np.eye(4)
    tip[2, 3] = 1.0
    tool0 = dm.tool0_target(tip)
    assert np.isclose(tool0[2, 3], 1.0 - 0.2835)
