"""Gazebo adapters for the shared description configuration."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

from uwa_cell_description.configuration import (
    ROBOT_IDS, JOINT_SUFFIXES, TOOLS_KEYS, SCAN_DEFAULTS, default_layout_path,
    nominal_layout_path, number, vector, load_layout, joint_names, gripper_joint,
    controller_names, controller_parameters,
)


def without_image_sensors(description):
    """Keep all physical/visual bodies and joints; omit image rendering only."""
    root=ET.fromstring(description)
    for parent in root.iter():
        for child in list(parent):
            kind=child.get('type','')
            if child.tag=='sensor' and ('camera' in kind or kind in ('depth','rgbd')):parent.remove(child)
    return ET.tostring(root,encoding='unicode')


def add_camera_support_collisions(description, layout, inflation):
    """Include the same fixed supports in Gazebo and offline collision models."""
    from .overview import camera_keys, support_collision

    root = ET.fromstring(description)
    for camera in camera_keys(layout):
        centre, radius, length = support_collision(layout, camera)
        radius += inflation
        name = f'{camera}_support_collision'
        link = ET.SubElement(root, 'link', name=name)
        geometry = ET.SubElement(ET.SubElement(link, 'collision'), 'geometry')
        ET.SubElement(geometry, 'cylinder', radius=str(radius), length=str(length))
        # Gazebo discards world-fixed links with no inertia during URDF import.
        # The link remains fixed to the world, so this mass is never simulated as a load.
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value='1')
        transverse = (3 * radius**2 + length**2) / 12
        ET.SubElement(inertial, 'inertia', ixx=str(transverse), iyy=str(transverse),
                      izz=str(radius**2 / 2), ixy='0', ixz='0', iyz='0')
        joint = ET.SubElement(root, 'joint', name=f'{name}_joint', type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, centre)))
    return ET.tostring(root, encoding='unicode')


def render_description(layout, directory, *, image_sensors=True):
    """Generate only temporary launch artifacts, never edit the source layout."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    directory = Path(directory)
    layout = deepcopy(layout)
    if layout['charuco']['enabled']:
        from .charuco import prepare_assets
        prepare_assets(layout['charuco'], directory / 'charuco')
    layout_file, controllers_file = directory / 'layout.yaml', directory / 'controllers.yaml'
    layout_file.write_text(yaml.safe_dump(layout))
    controllers_file.write_text(yaml.safe_dump(controller_parameters(layout)))
    xacro_file = Path(get_package_share_directory('uwa_cell_description')) / 'urdf/cell.urdf.xacro'
    description = xacro.process_file(str(xacro_file), mappings={
        'layout': str(layout_file), 'controllers_file': str(controllers_file),
    }).toxml()
    from uwa_cell_description.calibration_profile import apply_description
    description = apply_description(description, layout)
    inflation = layout.get('physical_geometry', {}).get('camera_support_radial_inflation_m')
    if inflation is not None:
        description = add_camera_support_collisions(description, layout, inflation)
    if not image_sensors:description=without_image_sensors(description)
    return description, controllers_file
