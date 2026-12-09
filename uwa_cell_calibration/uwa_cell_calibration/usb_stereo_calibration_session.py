"""Receive stereo previews and save complete native pairs from the N100."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shlex
import struct
from tempfile import TemporaryDirectory
from uuid import uuid4

from ament_index_python.packages import get_package_share_directory
from python_qt_binding.QtCore import QObject, QProcess, QTimer, Signal


NATIVE_SIZE = (1280, 800)
MAX_PNG_BYTES = 4 * 1024 * 1024
MAX_HEADER_BYTES = 16 * 1024
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


class PairStream:
    """Decode newline JSON headers followed by two length-delimited images."""

    def __init__(self):
        self.buffer = bytearray()
        self.header = None
        self.lengths = (0, 0)

    def feed(self, chunk):
        self.buffer.extend(chunk)
        while True:
            if self.header is None:
                end = self.buffer.find(b'\n')
                if end < 0:
                    if len(self.buffer) > MAX_HEADER_BYTES:
                        raise ValueError('Stereo worker header exceeds size limit')
                    return
                if end > MAX_HEADER_BYTES:
                    raise ValueError('Stereo worker header exceeds size limit')
                header = json.loads(self.buffer[:end])
                del self.buffer[:end + 1]
                kind = header['type']
                if kind in ('status', 'capture_error'):
                    yield header, b'', b''
                    continue
                if kind not in ('preview', 'capture'):
                    raise ValueError(f'Unexpected stereo worker packet {kind}')
                self.lengths = header['left_bytes'], header['right_bytes']
                if not all(type(length) is int and 0 < length <= MAX_PNG_BYTES for length in self.lengths):
                    raise ValueError('Invalid stereo image payload lengths')
                self.header = header

            midpoint, right_length = self.lengths
            end = midpoint + right_length
            if len(self.buffer) < end:
                return
            header = self.header
            left, right = bytes(self.buffer[:midpoint]), bytes(self.buffer[midpoint:end])
            del self.buffer[:end]
            self.header = None
            yield header, left, right


def save_pair(directory, number, header, left, right):
    for image in (left, right):
        if (len(image) < 33 or not image.startswith(PNG_SIGNATURE) or image[12:16] != b'IHDR'
                or struct.unpack_from('>IIBB', image, 16) != (*NATIVE_SIZE, 8, 0)):
            raise ValueError('Expected two native 1280 × 800 monochrome PNGs')
    left_time, right_time = float(header['left_timestamp_s']), float(header['right_timestamp_s'])
    skew_ms = abs(left_time - right_time) * 1000
    if header.get('rectified') is not False or not skew_ms <= 5.0:
        raise ValueError('Expected unrectified stereo with at most 5 ms exposure skew')
    if header['device_id'] != '18443010314F3B1300':
        raise ValueError('Stereo pair came from an unexpected USB camera')
    directory.mkdir(parents=True, exist_ok=True)
    destination = directory / f'pair-{number:04d}'
    if destination.exists():
        raise FileExistsError(destination)
    metadata = dict(header, left_socket='CAM_B', right_socket='CAM_C', native_size=list(NATIVE_SIZE),
                    skew_ms=skew_ms, left_file='left.png', right_file='right.png',
                    saved_utc=datetime.now(timezone.utc).isoformat())
    with TemporaryDirectory(prefix='.saving-', dir=directory) as staging:
        pair = Path(staging) / destination.name
        pair.mkdir()
        (pair / 'left.png').write_bytes(left)
        (pair / 'right.png').write_bytes(right)
        (pair / 'metadata.json').write_text(json.dumps(metadata, indent=2, allow_nan=False) + '\n')
        pair.rename(destination)
    return destination


class StereoSession(QObject):
    state_changed = Signal(str, str)
    preview_received = Signal(bytes, bytes)
    pair_saved = Signal(str, int)

    def __init__(self, parent=None, *, workspace=None, command=None, output_dir=None):
        super().__init__(parent)
        self._workspace = Path(workspace or os.environ.get('UWA_WS') or os.environ.get('WS')
                               or Path.home() / 'UWA_ws')
        self._command_override = command
        session_name = datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid4().hex[:8]
        self.output_dir = (Path(output_dir) if output_dir else
                           self._workspace / 'setup/calibration/usb-stereo' / session_name)
        self._pair_count = 0
        self._process = None
        self._state = 'disconnected'
        self._pending = None
        self._terminal = None
        self._closing = False
        self._stderr = b''
        self._capture_timeout = QTimer(self)
        self._capture_timeout.setSingleShot(True)
        self._capture_timeout.timeout.connect(self._capture_expired)

    def _set_state(self, state, detail):
        self._state = state
        self.state_changed.emit(state, detail)

    def _command(self):
        if self._command_override is not None:
            return list(self._command_override)
        worker = (Path(get_package_share_directory('oak_camera_calibration')) / 'tools'
                  / 'usb_oak_stereo_calibration_worker.py')
        command = 'exec "$HOME/uwa-camera/.venv/bin/python" ' + shlex.join(['-u', '-c', worker.read_text()])
        return ['ssh', '-T', '-F', str(self._workspace / 'setup/n100/ssh_config'), '-o', 'BatchMode=yes',
                '-o', 'ConnectTimeout=5', 'uwa-n100-robot-lan', command]

    def start(self):
        if self._process is not None:
            return
        try:
            command = self._command()
        except (OSError, LookupError) as error:
            self._set_state('error', str(error))
            return
        process = QProcess(self)
        self._process = process
        self._stream = PairStream()
        self._stderr = b''
        self._terminal = None
        self._closing = False
        process.readyReadStandardOutput.connect(lambda: self._read_output(process))
        process.readyReadStandardError.connect(lambda: self._read_error(process))
        process.errorOccurred.connect(lambda error: self._process_error(process, error))
        process.finished.connect(lambda code, status: self._finished(process, code))
        self._set_state('starting', 'Connecting to the USB OAK on N100…')
        process.start(command[0], command[1:])

    def _read_error(self, process):
        self._stderr = (self._stderr + bytes(process.readAllStandardError()))[-4096:]

    def _read_output(self, process):
        chunk = bytes(process.readAllStandardOutput())
        if self._closing:
            return
        try:
            for header, left, right in self._stream.feed(chunk):
                self._receive(header, left, right)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
            self._terminal = ('error', f'Stereo stream error: {error}')
            self.stop()

    def _receive(self, header, left, right):
        kind = header['type']
        if kind == 'status':
            state, detail = header['state'], header['detail']
            if state in ('busy', 'error'):
                self._terminal = (state, detail)
                return
            self._set_state(state, detail)
        elif kind == 'preview':
            self.preview_received.emit(left, right)
        elif header['request_id'] == self._pending:
            self._capture_timeout.stop()
            self._pending = None
            if kind == 'capture_error':
                self._set_state('ready', header['detail'])
                return
            try:
                destination = save_pair(self.output_dir, self._pair_count + 1, header, left, right)
            except (OSError, ValueError, KeyError, TypeError) as error:
                self._set_state('ready', f'Could not save pair: {error}')
                return
            self._pair_count += 1
            self._set_state('ready', f'Pair {self._pair_count:02d} saved')
            self.pair_saved.emit(str(destination), self._pair_count)

    def capture(self):
        if self._state != 'ready' or self._process is None:
            return
        self._pending = uuid4().hex
        request = json.dumps({'type': 'capture', 'request_id': self._pending}).encode() + b'\n'
        if self._process.write(request) != len(request):
            self._pending = None
            self._set_state('ready', 'Could not send the capture request')
            return
        self._capture_timeout.start(12_000)
        self._set_state('capturing', 'Waiting for the next synchronized pair…')

    def _capture_expired(self):
        self._pending = None
        self._set_state('ready', 'Capture timed out. Try again.')

    def stop(self):
        process = self._process
        if process is None or self._closing:
            return
        self._closing = True
        self._capture_timeout.stop()
        self._pending = None
        self._set_state('stopping', 'Closing the USB camera…')
        process.closeWriteChannel()

        def terminate():
            if self._process is process:
                process.terminate()
                QTimer.singleShot(1200, lambda: process.kill() if self._process is process else None)

        QTimer.singleShot(3500, terminate)

    def _process_error(self, process, error):
        if error == QProcess.ProcessError.FailedToStart:
            self._terminal = ('error', process.errorString())
            self._finished(process, -1)

    def _finished(self, process, code):
        if self._process is not process:
            return
        self._read_output(process)
        self._read_error(process)
        self._capture_timeout.stop()
        self._pending = None
        self._process = None
        process.deleteLater()
        if self._terminal is not None:
            self._set_state(*self._terminal)
        elif self._closing:
            self._set_state('disconnected', 'USB camera disconnected')
        else:
            lines = self._stderr.decode(errors='replace').splitlines()
            detail = lines[-1] if lines else f'Connection ended with exit status {code}'
            self._set_state('error', detail)
