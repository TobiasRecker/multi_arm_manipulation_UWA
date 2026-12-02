"""Synthetic controls for the offline projected-rim experiment."""
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools'))
from carton_projection_shadow import _controls, score_rim


@pytest.fixture
def carton():
    corners = np.array([[180, 150], [620, 215], [540, 510], [130, 425]], dtype=np.int32)
    image = np.full((650, 800, 3), 180, dtype=np.uint8)
    cv2.fillConvexPoly(image, corners, (65, 99, 142))
    return image, corners


def test_projected_rim_supported_in_three_separate_regions(carton):
    image, corners = carton
    evidence = score_rim(image, corners)
    assert evidence['status'] == 'confirmed'
    assert all(side['supported'] for side in evidence['sides'])
    assert score_rim(image, corners[::-1])['status'] == 'confirmed'


def test_shifted_projection_and_opaque_cover_stay_uncertain(carton):
    image, corners = carton
    assert set(_controls(image, corners).values()) == {'uncertain'}


@pytest.mark.parametrize('corners', [
    [[-1, 20], [210, 80], [210, 220], [130, 150]],
    [[20, 20], [20, 20], [210, 220], [130, 150]],
    [[20, 20], [210, 220], [210, 80], [130, 150]],
])
def test_clipped_or_degenerate_rim_stays_uncertain(carton, corners):
    image, _ = carton
    assert score_rim(image, corners)['status'] == 'uncertain'


def test_no_edge_support_is_uncertain(carton):
    image, corners = carton
    assert score_rim(np.full_like(image, 120), corners)['status'] == 'uncertain'
