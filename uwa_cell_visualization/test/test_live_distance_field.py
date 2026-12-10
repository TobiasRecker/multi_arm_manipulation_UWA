from types import SimpleNamespace

import numpy as np
import pytest
from geometry_msgs.msg import Point
from rclpy.serialization import serialize_message
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from uwa_cell_visualization.distance_field_core import FREE, OCCUPIED, UNKNOWN
from uwa_cell_visualization.live_distance_field import (
    NO_DISTANCE_STYLE,
    OCCUPIED_STYLE,
    UNKNOWN_STYLE,
    camera_timing,
    make_slice_markers,
    sweep_height,
)


def test_rviz_slice_displays_unknown_and_missing_distance_with_separate_colors():
    section = SimpleNamespace(state=np.array([[FREE, FREE, OCCUPIED, UNKNOWN]]),
                              distance_m=np.array([[0.18, np.nan, 0.0, np.nan]]))
    points = [Point(x=float(index), z=1.06) for index in range(4)]
    slice_msg = make_slice_markers(Header(frame_id='world'), section, points, 0.04)

    assert slice_msg.markers[2].points == [points[0]]
    occupied = slice_msg.markers[OCCUPIED_STYLE]
    missing_distance = slice_msg.markers[NO_DISTANCE_STYLE]
    unknown = slice_msg.markers[UNKNOWN_STYLE]
    assert occupied.points == [points[2]]
    assert missing_distance.points == [points[1]]
    assert unknown.points == [points[3]]
    assert missing_distance.color != unknown.color
    assert slice_msg.markers[1].action == Marker.DELETE
    assert serialize_message(slice_msg)


def test_stream_expires_on_local_receipt_age_and_busy_frames_remain_excluded():
    frame = SimpleNamespace(received_monotonic_s=10.0, device_time_s=72000.0)
    snapshot = SimpleNamespace(frame=frame, state='STREAMING')
    assert camera_timing(snapshot, 10.25) == ('LIVE', 0.25)
    assert camera_timing(snapshot, 10.75) == ('STALE', 0.75)
    snapshot.state = 'BUSY'
    assert camera_timing(snapshot, 10.25) == ('BUSY', 0.25)
    snapshot.frame = None
    assert camera_timing(snapshot, 10.25) == ('BUSY', None)


def test_slice_sweep_gently_reverses_at_both_ends_every_eight_seconds():
    heights = [sweep_height(.9, 2.1, t, 8.) for t in (0, 2, 4, 6, 8, 10)]
    assert heights == pytest.approx([.9, 1.5, 2.1, 1.5, .9, 1.5])
    assert sweep_height(.9, 2.1, .05, 8.) - .9 < .002
    assert 2.1 - sweep_height(.9, 2.1, 3.95, 8.) < .002
