"""Read local and SSH camera frames without loading DepthAI into the ROS process."""
from collections import deque
from dataclasses import dataclass
import json
import os
from pathlib import Path
import shlex
import subprocess
import threading
import time

import numpy as np
import cv2

from uwa_cell_description.calibration_profile import rigid
from uwa_cell_description.configuration import load_layout
from .temporal_depth import TemporalDepthFilter
from .usb_stereo_depth import PAIR_BYTES, UsbStereoDepth


FRAME_LIFETIME_S = 0.5
MAX_DEPTH_BYTES = 1280 * 800 * 2


def n100_command(ssh_config, remote_command):
    return ['ssh', '-T', '-F', str(ssh_config), '-o', 'BatchMode=yes',
            '-o', 'ConnectTimeout=5', 'uwa-n100-robot-lan', remote_command]


class StreamProcess:
    """Keep stdin open during acquisition and let EOF close the remote worker."""

    def __init__(self, command, read, on_error):
        self.command = command
        self.read = read
        self.on_error = on_error
        self._process = None
        self._closing = threading.Event()
        self._stderr = deque(maxlen=6)
        self._threads = []

    def start(self):
        try:
            self._process = subprocess.Popen(
                self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, start_new_session=True)
        except OSError as exc:
            self.on_error(str(exc))
            return
        self._threads = [threading.Thread(target=target, daemon=True)
                         for target in (self._drain_stderr, self._read)]
        for thread in self._threads:
            thread.start()

    def _drain_stderr(self):
        for line in self._process.stderr:
            if line.strip():
                self._stderr.append(line.decode(errors='replace').strip()[-300:])

    def _read(self):
        try:
            self.read(self._process.stdout)
        except (OSError, ValueError, KeyError, TypeError, cv2.error) as exc:
            if not self._closing.is_set():
                self.on_error(str(exc))
                self._process.stdin.close()
            return
        if not self._closing.is_set():
            self._threads[0].join(timeout=0.5)
            detail = self._stderr[-1] if self._stderr else 'Stream ended'
            self.on_error(detail)

    def close(self):
        self._closing.set()
        if self._process is None:
            return
        self._process.stdin.close()
        for stop, seconds in ((None, 3), (self._process.terminate, 2), (self._process.kill, 2)):
            if stop is not None:
                stop()
            try:
                self._process.wait(timeout=seconds)
                break
            except subprocess.TimeoutExpired:
                continue
        for thread in self._threads:
            thread.join(timeout=1)
        self._process.stdout.close()
        self._process.stderr.close()


@dataclass(frozen=True)
class DepthFrame:
    depth_mm: np.ndarray
    k: np.ndarray
    world_from_depth: np.ndarray
    sequence: int
    device_time_s: float
    received_monotonic_s: float


@dataclass(frozen=True)
class CameraSnapshot:
    frame: DepthFrame | None
    state: str
    detail: str
    fps: float
    ir_intensity: float | None
    ir_detail: str


class CameraInput:
    def __init__(self, name, command, expected_device_id, world_from_rgb, temporal_frames=3, *, backend='device'):
        self.name = name
        self.backend = backend
        self._stereo = None
        self._expected_device_id = expected_device_id
        self._world_from_rgb = world_from_rgb
        self._process = StreamProcess(command, self._read, self._on_exit)
        self._lock = threading.Lock()
        self._state = 'STARTING'
        self._detail = 'Waiting for depth'
        self._frame = None
        self._arrivals = deque(maxlen=30)
        self._ir_intensity = None
        self._ir_detail = ''
        self._temporal = TemporalDepthFilter(frames=temporal_frames)

    def start(self):
        self._process.start()

    def close(self):
        self._process.close()

    def snapshot(self):
        with self._lock:
            frame = self._frame
            state, detail = self._state, self._detail
            age = time.monotonic() - frame.received_monotonic_s if frame is not None else float('inf')
            if state == 'LIVE' and age > FRAME_LIFETIME_S:
                state, detail = 'STALE', 'No recent depth frame'
            fps = 0.0
            if state == 'LIVE' and len(self._arrivals) > 1:
                elapsed = self._arrivals[-1] - self._arrivals[0]
                fps = (len(self._arrivals) - 1) / elapsed if elapsed > 0 else 0.0
            return CameraSnapshot(frame, state, detail, fps, self._ir_intensity, self._ir_detail)

    def _on_exit(self, detail):
        with self._lock:
            if self._state not in ('BUSY', 'ERROR'):
                self._state, self._detail = 'ERROR', detail

    def _read(self, stream):
        while header := stream.readline(16384):
            message = json.loads(header)
            if message['type'] == 'ir':
                intensity = float(message['intensity'])
                if not 0.0 <= intensity <= 1.0:
                    raise ValueError('Invalid camera IR intensity')
                with self._lock:
                    self._ir_intensity, self._ir_detail = intensity, str(message['detail'])
                continue
            if message['type'] == 'status':
                state = message['state']
                if state not in ('STARTING', 'BUSY', 'ERROR'):
                    raise ValueError(f'Unknown camera status {state}')
                with self._lock:
                    self._state, self._detail = state, str(message['detail'])
                continue
            device_id = message['device_id']
            if device_id != self._expected_device_id:
                raise ValueError(f'Frame from unexpected camera {device_id}')
            kind = message['type']
            if kind == 'stereo' and self.backend == 'opencv':
                self._stereo = UsbStereoDepth(message)
                continue
            if kind == 'mono' and self._stereo is not None:
                size = PAIR_BYTES
                if message['bytes'] != size:
                    raise ValueError('Invalid USB mono pair payload size')
            elif kind == 'depth' and self.backend != 'opencv':
                width, height = message['width'], message['height']
                size = width * height * 2
                if not (width > 0 and height > 0 and size <= MAX_DEPTH_BYTES and size == message['bytes']):
                    raise ValueError('Invalid depth payload dimensions')
            else:
                raise ValueError(f'Unexpected camera message {kind} for {self.backend}')
            data = stream.read(size)
            received = time.monotonic()
            if len(data) != size:
                raise ValueError('Incomplete depth payload')
            sequence = int(message['sequence'])
            if self._frame is not None and sequence <= self._frame.sequence:
                continue
            if kind == 'mono':
                k, extrinsic = self._stereo.k, self._stereo.rgb_from_depth
                raw = self._stereo.depth(data)
            else:
                k = np.asarray(message['k'], dtype=float)
                if k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0:
                    raise ValueError('Invalid rectified depth intrinsics')
                extrinsic = rigid(message['rgb_from_depth'])
                raw = np.frombuffer(data, dtype='<u2').reshape(height, width)
            depth = self._temporal.apply(raw, sequence, received)
            frame = DepthFrame(depth, k, self._world_from_rgb @ extrinsic, sequence,
                               float(message['device_time_s']), received)
            with self._lock:
                self._frame = frame
                self._state, self._detail = 'LIVE', ''
                self._arrivals.append(received)


def camera_calibration(layout):
    pair = layout['external_camera_pair']
    world_from_board = rigid(layout['physical_geometry']['T_world_board']['right'])
    return {name: (str(pair[name]['device_id']),
                   world_from_board @ rigid(pair[name]['T_right_charuco_optical']))
            for name in ('oak4', 'oak_usb')}


def make_camera_inputs(worker_path, local_python, ssh_config, layout_path, *,
                       ir_oak4=0.35, ir_usb=0.35, temporal_frames=3, usb_backend='device', usb_profile=''):
    worker = Path(worker_path)
    source = worker.read_text()
    workspace = Path(os.environ.get('UWA_WS', Path.home() / 'UWA_ws'))
    calibration = camera_calibration(load_layout(layout_path))
    oak4_id, world_from_oak4 = calibration['oak4']
    usb_id, world_from_usb = calibration['oak_usb']
    if not all(0.0 <= level <= 1.0 for level in (ir_oak4, ir_usb)):
        raise ValueError('IR intensity must be between 0 and 1')
    oak4 = [local_python, '-u', str(worker), '--device-id', oak4_id,
            '--ip', '192.168.8.238', '--lock', str(workspace / 'setup/oak4/photos/.capture.lock'),
            '--ir-intensity', str(ir_oak4)]
    usb_args = ['-u', '-c', source, '--device-id', usb_id, '--lock', '~/uwa-camera/.camera.lock',
                '--ir-intensity', str(ir_usb)]
    if usb_backend not in ('opencv', 'mesh', 'device'):
        raise ValueError('Unknown USB depth backend')
    if usb_backend != 'device':
        profile = json.loads(Path(usb_profile).read_text())
        if profile['device_id'] != usb_id:
            raise ValueError('USB stereo profile does not match the cell layout camera')
        usb_args.extend(['--usb-backend', usb_backend, '--usb-profile', json.dumps(profile)])
    usb = n100_command(ssh_config, 'exec "$HOME/uwa-camera/.venv/bin/python" ' + shlex.join(usb_args))
    return {'oak4': CameraInput('oak4', oak4, oak4_id, world_from_oak4, temporal_frames),
            'oak_usb': CameraInput('oak_usb', usb, usb_id, world_from_usb, temporal_frames, backend=usb_backend)}
