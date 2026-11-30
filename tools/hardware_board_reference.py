"""Physical PRO-board definitions, separate from nominal/historical layouts."""
import hashlib
import json
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
LAYOUT = REPO / 'uwa_cell_description/config/hardware_charuco_pro_v1.yaml'
BASE_BINDINGS = LAYOUT.parent / 'calibration/pro_boards_20261130/base_bindings.json'


def board_config():
    return yaml.safe_load(LAYOUT.read_text())['charuco']


def marker_ids(side):
    config = board_config()
    first = config['boards'][side]['marker_start']
    return set(range(first, first + config['squares_x'] * config['squares_y'] // 2))


def require_current_bindings():
    """Do not assign old board-frame transforms to the replacement patterns."""
    bindings = json.loads(BASE_BINDINGS.read_text())
    digest = hashlib.sha256(LAYOUT.read_bytes()).hexdigest()
    if (bindings.get('status') != 'registered'
            or bindings.get('board_definition_sha256') != digest
            or set(bindings.get('robots', {})) != {'left_front', 'left_rear', 'right_front', 'right_rear'}):
        raise ValueError('PRO boards detected: transfer the new board origins to the adopted robot/cell '
                         'reference before publishing or using a camera calibration.')
    return bindings
