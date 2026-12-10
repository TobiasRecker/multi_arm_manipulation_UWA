"""Offline tests for continuous 6-camera subset/partial capture, pipelining, 2-ring orbits, and presets."""
from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from uwa_cell_control import board_capture, parallel_scan, scan_camera_worker
from uwa_cell_control.board_capture import SIX_CAMERAS
from uwa_cell_control.board_capture_session import ContinuousCaptureRig
from uwa_cell_control.object_scan_plan import checked_schedule, extra_view_targets, look_at, visibility
from uwa_cell_description.configuration import joint_names


REPO = Path(__file__).resolve().parents[2]


class _FakeStream:
    def __init__(self, name, jpeg, *, fail=False):
        self.name = name
        self.jpeg = jpeg
        self.fail = fail
        self.focus = 107
        self.calls = 0

    def start(self):
        pass

    def stop(self):
        pass

    def capture(self, directory, *, on_acquired):
        self.calls += 1
        if self.fail:
            raise IOError(f'{self.name}: disconnected')
        on_acquired()
        path = directory / 'image.jpg'
        path.write_bytes(self.jpeg)
        return path, dict(sequence=self.calls, camera_identity=self.name,
                          settings=dict(focusAuto=False, focus=107),
                          sensor_controls=dict(focus_auto=0))


def _make_rig(tmp_path, *, fail_camera=None):
    rig = ContinuousCaptureRig.__new__(ContinuousCaptureRig)
    rig.session = tmp_path
    rig.cameras, rig.wrist_cameras = SIX_CAMERAS, SIX_CAMERAS[:4]
    rig.board_config = yaml.safe_load((REPO / 'uwa_cell_description/config/mobile_charuco_a4.yaml').read_text())
    rig.fixed_settings = {}
    rig.audit_stationarity = False
    rig.busy = threading.Lock()
    rig.observer = None
    rig.requested_monotonic = None
    rig.on_frames_acquired = None
    jpeg = cv2.imencode('.jpg', np.full((120, 160, 3), 180, dtype=np.uint8))[1].tobytes()
    rig.streams = {name: _FakeStream(name, jpeg, fail=(name == fail_camera)) for name in rig.cameras}
    rig.preview, rig.usb = rig.streams['oak4'], rig.streams['oak_usb']
    return rig


def test_continuous_rig_subset_and_allow_partial(tmp_path):
    rig = _make_rig(tmp_path, fail_camera='left_rear')
    acquired_events = []
    rig.on_frames_acquired = lambda elapsed: acquired_events.append(elapsed)

    # Round 2+: only trigger wrist subset, and tolerate 1 camera failure.
    report = rig.capture_all(cameras_subset=list(rig.wrist_cameras), allow_partial=True)
    assert len(acquired_events) == 1
    assert report['selected_cameras'] == list(rig.wrist_cameras)
    assert report['all_captured'] is False
    assert report['any_captured'] is True
    assert report['partial_capture'] is True
    assert report['captured_count'] == 3
    assert rig.streams['oak4'].calls == 0
    assert rig.streams['oak_usb'].calls == 0


def test_scan_camera_worker_continuous_pipelining_writes_acquired_before_result(tmp_path, monkeypatch):
    from uwa_cell_control import board_capture_session

    release_save = threading.Event()

    class _FakeContinuousRig:
        def __init__(self, *args, **kwargs):
            self.session = tmp_path / 'sess'
            self.session.mkdir(exist_ok=True)
            self.cameras = SIX_CAMERAS
            self.wrist_cameras = SIX_CAMERAS[:4]
            self.audit_stationarity = True
            self.on_frames_acquired = None
            self.requested_monotonic = None
            self.subsets = []

        def start_streams(self):
            pass

        def stop_streams(self):
            pass

        def capture_all(self, *, cameras_subset=None, allow_partial=False):
            self.subsets.append((cameras_subset, allow_partial))
            if self.on_frames_acquired:
                self.on_frames_acquired(0.42)
            assert release_save.wait(timeout=4)
            return dict(all_captured=True, any_captured=True, directory=str(self.session / 'set_1'))

    monkeypatch.setattr(board_capture_session, 'ContinuousCaptureRig', _FakeContinuousRig)
    ipc = tmp_path / 'ipc'
    ipc.mkdir()
    tok_f, tok_c1, tok_c2, tok_x = 'a' * 32, 'b' * 32, 'c' * 32, 'd' * 32
    requests = [
        dict(token=tok_f, method='focus'),
        dict(token=tok_c1, method='capture', payload=dict(skip_static=False, allow_partial=True)),
        dict(token=tok_c2, method='capture', payload=dict(skip_static=True, allow_partial=True)),
        dict(token=tok_x, method='close'),
    ]
    monkeypatch.setattr(sys, 'stdin', io.StringIO(''.join(json.dumps(r) + '\n' for r in requests)))

    t = threading.Thread(target=scan_camera_worker.serve, args=(tmp_path, tmp_path, ipc),
                         kwargs=dict(continuous=True), daemon=True)
    t.start()

    deadline = time.monotonic() + 3
    while not (ipc / f'{tok_c1}.acquired.json').exists():
        assert time.monotonic() < deadline
        time.sleep(0.01)
    # Pipelining contract: .acquired.json exists BEFORE final .json while storage is still blocked.
    assert not (ipc / f'{tok_c1}.json').exists()
    release_save.set()
    t.join(timeout=5)
    assert not t.is_alive()
    assert json.loads((ipc / f'{tok_c1}.json').read_text())['success'] is True
    assert json.loads((ipc / f'{tok_c2}.json').read_text())['success'] is True
    assert json.loads((ipc / f'{tok_x}.json').read_text())['success'] is True


def test_two_ring_orbit_targets_and_relaxed_visibility_and_presets():
    target = np.array([0.0, 0.0, 0.1])
    centre = look_at([0.6, 0.0, 0.4], target)
    config = dict(
        extra_camera_orbit_rings=[
            dict(orbit_deg=-25.0, elevation_deg=24.0, radius_m=0.42),
            dict(orbit_deg=25.0, elevation_deg=62.0, radius_m=0.48),
        ],
        extra_camera_xy_offsets_m=[],
    )
    views = list(extra_view_targets(centre, target, config))
    assert len(views) == 2
    r0 = np.linalg.norm(views[0][1][:3, 3] - target)
    r1 = np.linalg.norm(views[1][1][:3, 3] - target)
    assert r0 == pytest.approx(0.42, abs=1e-6)
    assert r1 == pytest.approx(0.48, abs=1e-6)
    assert views[1][1][2, 3] > views[0][1][2, 3]

    # Presets parse cleanly and use 0.15 rad/s free-space speed and 40 mm buffer.
    presets_dir = REPO / 'config/digitization/presets'
    for name in ('small_object.yaml', 'medium_object.yaml', 'long_beam.yaml', 'in_hand_rotation.yaml'):
        cfg = yaml.safe_load((presets_dir / name).read_text())
        assert cfg['velocity_rad_s'] == pytest.approx(0.15)
        assert cfg['acceleration_rad_s2'] == pytest.approx(0.20)

    # Checked schedule accepts 0.15 rad/s / 0.20 rad/s^2.
    rid = 'right_front'
    names = joint_names(rid)
    start = dict(zip(names, np.zeros(6)))
    model = SimpleNamespace(check=lambda q: (True, []))
    res = checked_schedule(model, start, {rid: [dict(joints=[0.05, 0, 0, 0, 0, 0], camera_world=np.eye(4).tolist())]},
                           lambda _: True, velocity=0.15, acceleration=0.20)
    assert res is not None

    # Relaxed visibility works even without visible ChArUco markers and partial object framing.
    geom = SimpleNamespace(blocked=lambda cam, pts, frames, ignore_links=(): np.zeros(len(pts), dtype=bool))
    cam_pose = look_at([0.0, -0.45, 0.25], [0.0, 0.0, 0.05])
    # Object extends outside image horizontally, but centre + 4 corners are inside; no board points in view.
    target_obj = dict(
        corners=np.array([[-0.6, -0.04, 0.0], [0.6, -0.04, 0.0], [-0.05, 0.04, 0.08], [0.05, 0.04, 0.08],
                          [-0.05, -0.04, 0.08], [0.05, -0.04, 0.08], [-0.05, 0.04, 0.0], [0.05, 0.04, 0.0]]),
        centre=np.array([0.0, 0.0, 0.04]),
        T_world_object=np.eye(4),
        bounds=np.array([[-0.6, -0.04, -0.04], [0.6, 0.04, 0.04]]),
        references=dict(
            right=dict(board_points=np.array([[10.0, 10.0, 0.0], [10.1, 10.0, 0.0]]),
                       marker_points=np.array([[10.0, 10.0, 0.0]] * 8)),
        ),
    )
    intr = dict(K=[[1200.0, 0, 1296], [0, 1200.0, 972], [0, 0, 1]], D=[0.0] * 5, size=[2592, 1944])
    strict = visibility(geom, {}, cam_pose, target_obj, intr, require_full_bounds=True, require_reference=True)
    relaxed = visibility(geom, {}, cam_pose, target_obj, intr, require_full_bounds=False, require_reference=False, min_visible_corners=2)
    assert strict['passes'] is False
    assert relaxed['passes'] is True


def test_parallel_scan_load_checked_accepts_40mm_clearance_and_010_velocity(tmp_path):
    plan_path = tmp_path / 'report.json'
    analysis_path = tmp_path / 'separation.json'
    snap_path = tmp_path / 'snapshot.json'
    urdf_path = tmp_path / 'cell.urdf'

    snap = dict(mode='hardware', arms={})
    snap_path.write_text(json.dumps(snap))
    urdf_text = '<robot name="cell"/>'
    urdf_path.write_text(urdf_text)

    all_joints = {j: 0.0 for rid in parallel_scan.ROBOT_IDS for j in joint_names(rid)}
    def quintic_points(q0, q1, dur=2.0):
        pts = []
        dq = np.asarray(q1) - np.asarray(q0)
        for u in (0.0, 0.25, 0.5, 0.75, 1.0):
            s = 10*u**3 - 15*u**4 + 6*u**5
            ds = (30*u**2 - 60*u**3 + 30*u**4) / dur
            dds = (60*u - 180*u**2 + 120*u**3) / (dur**2)
            pts.append(dict(time=u * dur, positions=(np.asarray(q0) + s*dq).tolist(),
                            velocities=(ds*dq).tolist(), accelerations=(dds*dq).tolist()))
        return pts

    state = dict(all_joints)
    steps = []
    for rid in parallel_scan.ROBOT_IDS:
        names = joint_names(rid)
        q0 = [state[j] for j in names]
        q1 = [0.08] + [0.0]*5
        steps.append(dict(arm=rid, purpose='common_object_initial_view', start=dict(state), target=q1,
                          points=quintic_points(q0, q1, dur=1.6)))
        state.update(zip(names, q1))
    common_state = dict(state)
    for rid in parallel_scan.ROBOT_IDS:
        names = joint_names(rid)
        q0 = [state[j] for j in names]
        q1 = [0.16] + [0.0]*5
        steps.append(dict(arm=rid, purpose='additional_object_view', start=dict(state), target=q1,
                          points=quintic_points(q0, q1, dur=1.6)))
        state.update(zip(names, q1))

    plan = dict(purpose='object_scan_review_only', paths_checked=True, common_view_found=True,
                start=all_joints, common_state=common_state,
                snapshot=str(snap_path), snapshot_sha256=parallel_scan.digest(snap), steps=steps)
    plan_bytes = json.dumps(plan).encode()
    plan_path.write_bytes(plan_bytes)

    import hashlib
    analysis = dict(
        source_plan_sha256=hashlib.sha256(plan_bytes).hexdigest(),
        source_urdf_sha256=hashlib.sha256(urdf_text.encode()).hexdigest(),
        required_interarm_clearance_m=0.04,
        phases=dict(
            initial=dict(all_four_phase_independent_separation_proven=True),
            extra=dict(all_four_phase_independent_separation_proven=True),
        ),
        mesh_sha256={},
    )
    analysis_path.write_text(json.dumps(analysis))

    loaded = parallel_scan.load_checked(plan_path, analysis_path, tracking=None)
    assert len(loaded[3]) == 2
