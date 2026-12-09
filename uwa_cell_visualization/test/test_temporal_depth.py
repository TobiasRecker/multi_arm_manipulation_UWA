import numpy as np
import pytest

from uwa_cell_visualization.temporal_depth import TemporalDepthFilter


def test_stable_pixels_use_three_frame_median_and_keep_units():
    depth_filter = TemporalDepthFilter()
    image = np.array([[1000, 1210, 65530]], dtype=np.uint16)
    depth_filter.apply(image, 1, 10.0)
    depth_filter.apply(np.array([[1020, 1200, 65535]], dtype=np.uint16), 2, 10.1)
    current = np.array([[1060, 1160, 65533]], dtype=np.uint16)
    result = depth_filter.apply(current, 3, 10.2)
    np.testing.assert_array_equal(result, [[1020, 1200, 65533]])
    np.testing.assert_array_equal(current, [[1060, 1160, 65533]])
    assert result.dtype == np.uint16


def test_new_surface_occlusion_and_reappearance_use_current_depth():
    depth_filter = TemporalDepthFilter()
    depth_filter.apply(np.array([[1000, 1000, 1000]], dtype=np.uint16), 1, 10.0)
    depth_filter.apply(np.array([[1010, 1000, 1100]], dtype=np.uint16), 2, 10.1)
    visible = depth_filter.apply(np.array([[700, 0, 1040]], dtype=np.uint16), 3, 10.2)
    np.testing.assert_array_equal(visible, [[700, 0, 1040]])
    after_occlusion = depth_filter.apply(np.array([[710, 1060, 820]], dtype=np.uint16), 4, 10.3)
    np.testing.assert_array_equal(after_occlusion, [[710, 1060, 820]])


def test_duplicate_frame_does_not_change_median_weights():
    depth_filter = TemporalDepthFilter()
    still = np.full((1, 1), 1000, dtype=np.uint16)
    shifted = np.full((1, 1), 1040, dtype=np.uint16)
    depth_filter.apply(still, 1, 10.0)
    depth_filter.apply(still, 2, 10.1)
    np.testing.assert_array_equal(depth_filter.apply(shifted, 2, 10.15), still)
    np.testing.assert_array_equal(depth_filter.apply(shifted, 3, 10.2), still)


@pytest.mark.parametrize(('sequence', 'time_s'), [(3, 10.6), (0, 10.2), (3, 9.9)])
def test_gap_and_stream_restart_drop_history(sequence, time_s):
    depth_filter = TemporalDepthFilter()
    still = np.full((1, 1), 1000, dtype=np.uint16)
    shifted = np.full((1, 1), 1040, dtype=np.uint16)
    depth_filter.apply(still, 1, 10.0)
    depth_filter.apply(still, 2, 10.1)
    np.testing.assert_array_equal(depth_filter.apply(shifted, sequence, time_s), shifted)


def test_disabled_filter_returns_unmodified_input():
    depth_filter = TemporalDepthFilter(frames=1)
    depth_filter.apply(np.full((1, 1), 1000, dtype=np.uint16), 1, 10.0)
    depth_filter.apply(np.full((1, 1), 1000, dtype=np.uint16), 2, 10.1)
    image = np.full((1, 1), 1040, dtype=np.uint16)
    assert depth_filter.apply(image, 3, 10.2) is image
