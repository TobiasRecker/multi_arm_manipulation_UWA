"""Camera transactions in a separate process; no robot command interfaces."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid


class CameraProcess:
    """Disk replies keep native/SDK stdout and large images out of ROS control."""
    def __init__(self, workspace, output, *, continuous=True, cameras=None):
        self.output = Path(output)
        self.ipc = self.output / 'camera_ipc'
        self.ipc.mkdir(parents=True, exist_ok=False)
        self.log = (self.ipc / 'worker.log').open('w')
        command = [sys.executable, '-m', __name__, '--workspace', str(workspace),
                   '--output', str(self.output / 'photos')]
        if continuous:
            command.append('--continuous')
        if cameras:
            command.extend(['--cameras', *cameras])
        command.extend(['--ipc', str(self.ipc)])
        self.child = subprocess.Popen(command,
            stdin=subprocess.PIPE, stdout=self.log, stderr=subprocess.STDOUT,
            text=True, start_new_session=True)
        self.session = None

    def submit(self, method, payload=None):
        if method not in ('focus', 'capture', 'restore', 'close'):
            raise ValueError('Unknown camera-only request')
        token = uuid.uuid4().hex
        request = dict(token=token, method=method)
        if payload is not None:
            request['payload'] = payload
        self.child.stdin.write(json.dumps(request)+'\n')
        self.child.stdin.flush()
        return token

    def acquired(self, token):
        return (self.ipc / (token+'.acquired.json')).exists() or self.ready(token)

    def ready(self, token):
        return (self.ipc / (token+'.json')).exists()

    def result(self, token):
        data = json.loads((self.ipc / (token+'.json')).read_text())
        if not data['success']:
            raise RuntimeError('Camera worker: '+data['error'])
        if 'session' in data:
            self.session = data['session']
        return data.get('result')

    def close(self, spin=lambda: time.sleep(.02)):
        # Never kill a native transaction: EOF/close are handled only AFTER its
        # finally restoration. Robot controllers have already been deactivated.
        try:
            if self.child.poll() is None:
                token = self.submit('close')
                while not self.ready(token) and self.child.poll() is None:
                    spin()
                if self.ready(token):
                    self.result(token)
                else:
                    raise RuntimeError('Camera worker exited without restore confirmation')
        finally:
            self.child.stdin.close()
            while self.child.poll() is None:
                spin()
            self.log.close()


def _write_atomic(path, payload):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(payload)+'\n')
    temporary.replace(path)


def serve(workspace, output, ipc, *, continuous=False, cameras=None):
    from .board_capture import CaptureRig, FIVE_CAMERAS, SIX_CAMERAS
    import cv2
    cv2.setNumThreads(2)  # Bound image-analysis CPU fan-out beside native UR loops.
    workspace, output, ipc = Path(workspace), Path(output), Path(ipc)
    selected_cameras = tuple(cameras) if cameras else (SIX_CAMERAS if continuous else FIVE_CAMERAS)
    optics_rel = ('src/multi_arm_manipulation_UWA/config/digitization/six_camera_capture.yaml'
                  if continuous else 'src/multi_arm_manipulation_UWA/config/digitization/five_camera_capture.yaml')
    if continuous:
        from .board_capture_session import ContinuousCaptureRig
        rig = ContinuousCaptureRig(workspace, output, cameras=selected_cameras,
                                   optics_path=workspace/optics_rel, board='both')
    else:
        rig = CaptureRig(workspace, output, cameras=selected_cameras,
                         optics_path=workspace/optics_rel, board='both')
    rig.audit_stationarity = False
    restored = False
    started_streams = False
    capture_thread = None

    def wait_pending_capture():
        nonlocal capture_thread
        if capture_thread is not None:
            capture_thread.join()
            capture_thread = None

    try:
        for line in sys.stdin:
            request = json.loads(line)
            token, method = request['token'], request['method']
            payload = request.get('payload') or {}
            if len(token) != 32 or any(c not in '0123456789abcdef' for c in token):
                raise ValueError('Invalid request token')
            reply = dict(success=False, session=str(rig.session))
            if method == 'capture' and continuous:
                try:
                    wait_pending_capture()
                    if not started_streams:
                        rig.start_streams()
                        started_streams = True
                        restored = False
                except Exception as error:
                    reply['error'] = str(error)
                    _write_atomic(ipc/(token+'.json'), reply)
                    continue
                skip_static = bool(payload.get('skip_static', False))
                allow_partial = bool(payload.get('allow_partial', False))
                subset = list(rig.wrist_cameras) if skip_static else None

                def run_async_capture(tok=token, sub=subset, partial=allow_partial):
                    async_reply = dict(success=False, session=str(rig.session))
                    try:
                        def on_acquired(elapsed):
                            _write_atomic(ipc/(tok+'.acquired.json'),
                                          dict(acquired=True, elapsed_s=elapsed, session=str(rig.session)))
                        rig.on_frames_acquired = on_acquired
                        rig.requested_monotonic = time.monotonic()
                        async_reply['result'] = rig.capture_all(cameras_subset=sub, allow_partial=partial)
                        async_reply['success'] = True
                    except Exception as error:
                        async_reply['error'] = str(error)
                    finally:
                        rig.on_frames_acquired = None
                        _write_atomic(ipc/(tok+'.json'), async_reply)

                capture_thread = threading.Thread(target=run_async_capture, daemon=False)
                capture_thread.start()
                continue

            try:
                if method == 'focus':
                    wait_pending_capture()
                    if continuous:
                        if not started_streams:
                            rig.start_streams()
                            started_streams = True
                    else:
                        rig.lock_focus()
                    restored = False
                elif method == 'capture':
                    wait_pending_capture()
                    skip_static = bool(payload.get('skip_static', False))
                    allow_partial = bool(payload.get('allow_partial', False))
                    subset = list(rig.wrist_cameras) if skip_static else None
                    if subset is not None or allow_partial:
                        reply['result'] = rig.capture_all(cameras_subset=subset, allow_partial=allow_partial)
                    else:
                        reply['result'] = rig.capture_all()
                elif method in ('restore', 'close'):
                    wait_pending_capture()
                    if continuous:
                        if started_streams:
                            rig.stop_streams()
                            started_streams = False
                    else:
                        rig.restore_focus()
                    restored = True
                else:
                    raise ValueError('Unknown camera-only request')
                reply['success'] = True
            except Exception as error:
                reply['error'] = str(error)
            _write_atomic(ipc/(token+'.json'), reply)
            if method == 'close':
                return
    finally:
        wait_pending_capture()
        if not restored:
            if continuous:
                if started_streams:
                    rig.stop_streams()
            else:
                rig.restore_focus()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('workspace', 'output', 'ipc'):
        parser.add_argument('--'+name, required=True, type=Path)
    parser.add_argument('--continuous', action='store_true')
    parser.add_argument('--cameras', nargs='+')
    args = parser.parse_args()
    serve(args.workspace, args.output, args.ipc, continuous=args.continuous, cameras=args.cameras)


if __name__ == '__main__':
    main()
