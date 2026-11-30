"""Replacement-board geometry and reference identity, no camera/robot I/O."""
import importlib.util
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools'))
import hardware_board_reference as hardware
import carton_camera_session as session


def detector_module():
    path = REPO.parent / 'oak_camera_calibration/tools/oak4_charuco.py'
    spec = importlib.util.spec_from_file_location('pro_board_search', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_regular_frozen_search_matches_print_master_and_has_no_old_base_transforms():
    search = detector_module()
    frozen = search.freeze_config(REPO.parents[1])
    master = json.loads((REPO / 'config/print_designs/charuco_professional_v1.json').read_text())
    assert frozen['boards']['dictionary'] == master['dictionary']
    assert frozen['boards']['printed_surface_above_table_m'] == .003
    assert frozen['base_bindings']['status'] == 'pending_reference_transfer'
    assert frozen['base_bindings']['robots'] == {}
    from uwa_cell_control.board_capture import reference_board
    captured = reference_board({'charuco': frozen['boards']}, 'right')
    assert captured['board_id'] == 'uwa_table_right_pro_v1'
    assert captured['printed_surface_above_table_m'] == .003
    assert captured['marker_ids'] == list(range(50, 85))
    for side, printed in zip(('left', 'right'), master['boards']):
        board = search.Board(frozen['boards'], side)
        assert board.marker_ids == printed['marker_ids']
        assert np.isclose(board.board.getSquareLength(), printed['square_mm'] / 1000)
        assert np.isclose(board.board.getMarkerLength(), printed['marker_mm'] / 1000)
        image = board.board.generateImage((2000, 1400))
        image = cv2.copyMakeBorder(image, 80, 80, 80, 80, cv2.BORDER_CONSTANT, value=255)
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        found = board.observe(image)
        assert (found['marker_count'], found['charuco_count']) == (35, 54)
        other = search.Board(frozen['boards'], 'right' if side == 'left' else 'left')
        assert other.observe(image)['marker_count'] == 0


def test_existing_nominal_and_historical_base_reference_preserved():
    nominal = yaml.safe_load((REPO / 'uwa_cell_description/config/cell_layout.yaml').read_text())
    assert nominal['charuco']['dictionary'] == 'DICT_4X4_100'
    assert nominal['charuco']['square_length'] == .04
    with pytest.raises(ValueError, match='transfer the new board origins'):
        hardware.require_current_bindings()
    # Publication must fail before interpreting any capture as robot-bound.
    with pytest.raises(ValueError, match='transfer the new board origins'):
        session.create_session(Path('/unused'), Path('/unused'), requested_at=None)


def test_reference_accepts_full_new_right_id_range_and_rejects_foreign_ids():
    fit = dict(status='POSE_CANDIDATE', image_check_passed=True, held_out_rms_px=.2,
               fit_marker_ids=list(range(70, 83)), check_marker_ids=[83, 84])
    assert session.right_board_fit_ok(fit)
    fit['check_marker_ids'] = [84, 100]
    assert not session.right_board_fit_ok(fit)
