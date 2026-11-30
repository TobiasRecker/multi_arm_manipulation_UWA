"""Replacement-board geometry and reference identity, no camera/robot I/O."""
import importlib.util
import hashlib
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


def test_regular_frozen_search_matches_print_master_and_registered_new_frames():
    search = detector_module()
    frozen = search.freeze_config(REPO.parents[1])
    master = json.loads((REPO / 'config/print_designs/charuco_professional_v1.json').read_text())
    assert frozen['boards']['dictionary'] == master['dictionary']
    assert frozen['boards']['printed_surface_above_table_m'] == .003
    bindings = frozen['base_bindings']
    assert bindings['status'] == 'registered'
    assert bindings['board_definition_sha256'] == hashlib.sha256(hardware.LAYOUT.read_bytes()).hexdigest()
    assert set(bindings['robots']) == {'left_front', 'left_rear', 'right_front', 'right_rear'}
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
    current = hardware.require_current_bindings()
    original = REPO / 'uwa_cell_description/config/calibration/hardware_20261118_base_fixed_v1/base_bindings.json'
    assert hashlib.sha256(original.read_bytes()).hexdigest() == current['adopted_reference_sha256']
    adopted = json.loads(original.read_text())
    for side in ('left', 'right'):
        front, rear = side + '_front', side + '_rear'
        def pair(bindings):
            a = np.asarray(bindings['robots'][front]['T_base_board'])
            b = np.asarray(bindings['robots'][rear]['T_base_board'])
            return a @ np.linalg.inv(b)
        np.testing.assert_allclose(pair(current), pair(adopted), atol=1e-12, rtol=0)
        assert not np.allclose(current['robots'][rear]['T_base_board'], adopted['robots'][rear]['T_base_board'])


@pytest.mark.parametrize('invalid', ['pending', 'wrong_definition', 'missing_arm'])
def test_unregistered_or_mismatched_reference_blocks_publication(monkeypatch, tmp_path, invalid):
    bindings = hardware.require_current_bindings()
    if invalid == 'pending':
        bindings.update(status='pending_reference_transfer', robots={})
    elif invalid == 'wrong_definition':
        bindings['board_definition_sha256'] = '0' * 64
    else:
        del bindings['robots']['left_front']
    path = tmp_path / 'base_bindings.json'
    path.write_text(json.dumps(bindings))
    monkeypatch.setattr(hardware, 'BASE_BINDINGS', path)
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


def test_carton_camera_transform_uses_each_registered_pro_board_binding():
    current = hardware.require_current_bindings()['robots']
    camera_board = np.array([[0., -1., 0., .31], [1., 0., 0., .22],
                             [0., 0., 1., 1.4], [0., 0., 0., 1.]])
    cameras = hardware.right_board_camera_by_arm(camera_board)
    assert set(cameras) == {'right_front', 'right_rear'}
    for arm, base_camera in cameras.items():
        np.testing.assert_allclose(base_camera @ camera_board, current[arm]['T_base_board'], atol=1e-12)
