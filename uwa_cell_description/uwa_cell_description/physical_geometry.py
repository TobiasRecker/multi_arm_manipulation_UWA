"""Load one measured geometry candidate for the shared offline cell renderer."""

from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from .calibration_profile import rigid


def load_reference(path):
    path = Path(path).resolve()
    source = path.read_bytes()
    geometry = json.loads(source)
    if geometry.get('schema_version') != 1 or geometry.get('status') != 'offline_candidate':
        raise ValueError('Expected an explicit hardware geometry candidate')
    definition = (path.parent / geometry['board_definition']['path']).resolve(strict=True)
    raw = definition.read_bytes()
    if sha256(raw).hexdigest() != geometry['board_definition']['sha256']:
        raise ValueError('The PRO-board definition changed since the geometry was generated')
    charuco = yaml.safe_load(raw)['charuco']
    if charuco.get('legacy_pattern') or charuco.get('marker_border_bits') != 1:
        raise ValueError('The shared renderer requires the standard PRO marker pattern')
    for key in ('generation_id', 'legacy_pattern', 'marker_border_bits', 'printed_surface_above_table_m'):
        charuco.pop(key)
    for side in ('left', 'right'):
        charuco['boards'][side].pop('board_id')
    geometry['source_sha256'] = sha256(source).hexdigest()
    return geometry, charuco


def translated(x, y, z):
    matrix = np.eye(4)
    matrix[:3, 3] = (x, y, z)
    return matrix


def apply_layout(layout):
    """Express the measured world poses in the existing table-local layout."""
    geometry = layout['physical_geometry']
    robot_ids = set(layout['robots'])
    sides = {'left', 'right'}
    if (set(geometry['T_world_base']) != robot_ids or set(geometry['T_world_board']) != sides
            or set(geometry['T_world_table_top']) != sides or 'calibration' not in layout):
        raise ValueError('Measured layout must define both tables and all four bases')
    top = {side: rigid(matrix) for side, matrix in geometry['T_world_table_top'].items()}
    charuco = layout['charuco']
    mount_board = translated(-charuco['squares_x'] * charuco['square_length'] / 2,
                             charuco['squares_y'] * charuco['square_length'] / 2, 0)
    mount_board[1, 1] = mount_board[2, 2] = -1
    for side, table_top in top.items():
        table = layout['tables'][side]
        base = table_top @ translated(0, 0, -table['height'])
        table.update(xyz=base[:3, 3].tolist(), rpy=rpy(base))
        mount = rigid(geometry['T_world_board'][side]) @ np.linalg.inv(mount_board)
        local = np.linalg.solve(table_top, mount)
        roll, pitch, yaw = rpy(local)
        if max(abs(roll), abs(pitch)) > 1e-8:
            raise ValueError(f'{side}: the measured board is not parallel to its tabletop')
        charuco['boards'][side].update(center_xyz=local[:3, 3].tolist(), yaw=yaw)

    for arm, robot in layout['robots'].items():
        table = robot['table']
        world_base = rigid(geometry['T_world_base'][arm])
        mount = np.linalg.solve(top[table], world_base)
        width, length = (layout['tables'][table][key] for key in ('width', 'length'))
        if abs(mount[0, 3]) > width / 2 or abs(mount[1, 3]) > length / 2:
            raise ValueError(f'{arm}: measured mounting centre is outside its tabletop')
        robot.update(mount_xyz=mount[:3, 3].tolist(), mount_rpy=rpy(mount))
        reference = layout['calibration']['robots'][arm]['base_binding']
        reference['T_base_board'] = np.linalg.solve(world_base, rigid(geometry['T_world_board'][table])).tolist()


def rpy(matrix):
    return Rotation.from_matrix(matrix[:3, :3]).as_euler('xyz').tolist()
