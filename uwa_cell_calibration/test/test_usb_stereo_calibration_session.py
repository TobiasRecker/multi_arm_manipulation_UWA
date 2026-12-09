import json

import cv2
import numpy as np
import pytest

from uwa_cell_calibration.usb_stereo_calibration_session import PairStream, save_pair


def test_stream_reassembles_split_headers_and_binary_payloads():
    stream = PairStream()
    header = {'type': 'preview', 'left_bytes': 4, 'right_bytes': 3}
    status = {'type': 'status', 'state': 'ready', 'detail': 'Ready'}
    wire = json.dumps(header).encode() + b'\nab\ncef\x00' + json.dumps(status).encode() + b'\n'
    results = []
    for byte in wire:
        results.extend(stream.feed(bytes([byte])))
    assert results == [(header, b'ab\nc', b'ef\x00'), (status, b'', b'')]


def test_native_pair_saved_as_complete_directory_and_unsynchronized_pair_rejected(tmp_path):
    pixels = np.zeros((800, 1280), dtype=np.uint8)
    pixels[:30, :30] = 205
    left = cv2.imencode('.png', pixels)[1].tobytes()
    right = cv2.imencode('.png', pixels.T[::-1].T)[1].tobytes()
    header = {'device_id': '18443010314F3B1300', 'rectified': False,
              'left_timestamp_s': 5.000, 'right_timestamp_s': 5.001}
    destination = save_pair(tmp_path, 1, header, left, right)
    assert (destination / 'left.png').read_bytes() == left
    assert (destination / 'right.png').read_bytes() == right
    metadata = json.loads((destination / 'metadata.json').read_text())
    assert metadata['native_size'] == [1280, 800]
    assert metadata['left_socket'] == 'CAM_B'
    assert metadata['right_socket'] == 'CAM_C'
    assert metadata['skew_ms'] == pytest.approx(1.0)
    with pytest.raises(ValueError, match='synchronized|skew'):
        save_pair(tmp_path, 2, dict(header, right_timestamp_s=5.02), left, right)
    assert list(tmp_path.iterdir()) == [destination]
