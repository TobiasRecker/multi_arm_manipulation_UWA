"""Offline tests for parallel perception, k3=0 monotonicity refit, and scan3d pipeline."""
import hashlib
import json
from pathlib import Path
import sys
import threading
import time

import numpy as np
from PIL import Image
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools'))
sys.path.insert(0, str(REPO / 'tools/scan3d'))

import object_scan_perception as perception
import refit_wrist_intrinsics as refit
from object_scan_library import Scans
from reconstruct_worker import align_sim3_ransac, reconstruct_bundle, umeyama_sim3


def test_perception_parallel_capture_and_standard_default_focus_107(tmp_path, monkeypatch):
    barrier = threading.Barrier(2)
    seen = {}

    def fake_oak4(workspace, directory, rgbd, mode=None):
        seen['oak4_rgbd'] = rgbd
        seen['oak4_mode'] = mode
        barrier.wait(timeout=3)
        img = directory / 'standard.png'
        meta = directory / 'metadata.json'
        Image.new('RGB', (320, 240), '#c89b6e').save(img)
        meta.write_text('{}')
        return img, meta, dict(source='oak4_native_rgb_standard', display_rotation_deg=0)

    def fake_oak_pro(workspace, directory):
        barrier.wait(timeout=3)
        img = directory / 'image.png'
        meta = directory / 'metadata.json'
        Image.new('RGB', (320, 240), '#c89b6e').save(img)
        meta.write_text('{}')
        return img, meta, dict(source='oak_pro_native_rgb', display_rotation_deg=180)

    monkeypatch.setattr(perception, 'oak4_capture', fake_oak4)
    monkeypatch.setattr(perception, 'oak_pro_capture', fake_oak_pro)
    records = perception.capture(['oak4', 'oak_pro'], tmp_path, oak4_mode='standard')
    assert [r['camera'] for r in records] == ['oak4', 'oak_pro']
    assert seen['oak4_mode'] == 'standard'
    assert perception.scan_optics_config(REPO.parents[1])['oak_manual_focus'] == 107


def test_refit_monotonicity_detects_non_monotone_k3_and_passes_k3_zero():
    bad = refit.check_monotonicity([-0.077040412, 3.696339814, -0.000308065, 0.010882868, -21.560299874])
    assert bad['is_monotone'] is False
    assert any(r < 0.50 for r in bad['zero_derivative_radii'])

    good = refit.check_monotonicity([-0.08, 0.25, 0.0, 0.0, 0.0])
    assert good['is_monotone'] is True
    assert good['zero_derivative_radii'] == []


def test_sim3_alignment_recovers_scale_and_rejects_outlier():
    rng = np.random.default_rng(7)
    src = rng.uniform(-1.0, 1.0, size=(6, 3))
    s_true = 0.42
    from scipy.spatial.transform import Rotation
    R_true = Rotation.from_euler('xyz', [0.3, -0.5, 1.1]).as_matrix()
    t_true = np.array([0.2, -0.3, 0.8])
    dst = s_true * (src @ R_true.T) + t_true
    dst_with_outlier = dst.copy()
    dst_with_outlier[0] += [0.4, -0.3, 0.5]

    s, R, t, rmse = align_sim3_ransac(src, dst_with_outlier)
    assert s == pytest.approx(s_true, abs=1e-4)
    np.testing.assert_allclose(R, R_true, atol=1e-4)
    np.testing.assert_allclose(t, t_true, atol=1e-4)
    assert rmse < 1e-4

    # N=2 case using camera orientations
    r0 = np.eye(3)
    r1 = Rotation.from_euler('y', 0.4).as_matrix()
    s2, R2, t2, rmse2 = umeyama_sim3(src[:2], dst[:2], [r0, r1], [R_true @ r0, R_true @ r1])
    assert s2 == pytest.approx(s_true, abs=1e-4)
    np.testing.assert_allclose(R2, R_true, atol=1e-4)
    assert rmse2 < 1e-6


def test_scan3d_local_auto_cuboid_and_scans_reconstruct_action(tmp_path, monkeypatch):
    # Create synthetic OAK4 aligned RGB-D scene of a 200 x 80 x 40 mm block on a table.
    bundle_dir = tmp_path / 'bundle'
    (bundle_dir / 'images').mkdir(parents=True)
    w, h = 320, 240
    K = [[400.0, 0.0, 160.0], [0.0, 400.0, 120.0], [0.0, 0.0, 1.0]]
    rgb = np.full((h, w, 3), 210, dtype=np.uint8)
    rgb[80:160, 100:220] = (180, 120, 70)
    img_path = bundle_dir / 'images/v001_oak4.png'
    Image.fromarray(rgb).save(img_path)

    # Synthetic depth: table at Z=1.000m, box top at Z=0.960m (40 mm height).
    depth_mm = np.full((h, w), 1000, dtype=np.uint16)
    depth_mm[104:136, 120:200] = 960
    import cv2
    cv2.imwrite(str(bundle_dir / 'images/v001_oak4_depth.png'), depth_mm)

    # Camera looking straight down from Z = +1.0 m (board Z up).
    T_w_c = np.diag([1.0, -1.0, -1.0, 1.0])
    T_w_c[2, 3] = 1.0
    bundle = dict(
        schema=1,
        object_id='beam_test',
        views=[dict(
            view_id='v001_oak4',
            camera='oak4',
            pose_group='pose_a',
            image='images/v001_oak4.png',
            image_sha256=hashlib.sha256(img_path.read_bytes()).hexdigest(),
            width=w, height=h, K=K, D=[0.0]*5,
            T_board_camera=T_w_c.tolist(),
            depth_mm='images/v001_oak4_depth.png',
            box_2d=[400, 350, 600, 650],
        )],
    )
    (bundle_dir / 'scan_bundle.json').write_text(json.dumps(bundle))
    out_dir = tmp_path / 'out'
    report = reconstruct_bundle(bundle_dir, out_dir, mode='auto_cuboid', device='cpu')
    assert report['status'] == 'complete'
    assert report['watertight'] is True
    assert (out_dir / 'model.glb').is_file()
    assert (out_dir / 'model.stl').is_file()
    assert (out_dir / 'accuracy_report.json').is_file()
    # Dimensions at Z=0.960 m: 80 px -> 192.0 mm, 32 px -> 76.8 mm, height -> 40.0 mm
    dims = sorted(report['dimensions_mm'], reverse=True)
    assert dims[0] == pytest.approx(192.0, abs=12.0)
    assert dims[1] == pytest.approx(76.8, abs=8.0)
    assert dims[2] == pytest.approx(40.0, abs=5.0)

    # Also verify Scans.action(id, 'reconstruct', ...) end-to-end.
    scans = Scans(tmp_path / 'object-scans', tmp_path)
    sid = scans.create(dict(name='Beam', description='Wood beam', camera_ids=['oak4'],
                            robot_count=2, shape='box', dimensions_mm=[200, 80, 40]))['id']
    scan_dir = scans.directory / sid
    cap_dir = scan_dir / 'captures/c1/oak4'
    cap_dir.mkdir(parents=True)
    cimg = cap_dir / 'standard.png'
    Image.new('RGB', (160, 120), '#a87040').save(cimg)
    csha = hashlib.sha256(cimg.read_bytes()).hexdigest()
    data = json.loads((scan_dir / 'session.json').read_text())
    data['captures'] = [dict(id='c1', label='top', camera_ids=['oak4'], pose_group='pose_a', at='2026-12-08T00:00:00Z',
                             files=[dict(camera='oak4', image_path='captures/c1/oak4/standard.png',
                                         image_sha256=csha, width=160, height=120)])]
    (scan_dir / 'session.json').write_text(json.dumps(data))

    async_ok, _ = scans.action(sid, 'reconstruct', dict(mode='auto_cuboid', backend='local'))
    assert async_ok is True
    for _ in range(200):
        res = scans.get(sid)
        if res['status'] in ('ready', 'error'):
            break
        time.sleep(0.025)
    assert res['status'] == 'ready', res.get('error')
    assert res['reconstruction']['status'] == 'complete'
    assert res['asset']['model']['shape'] == 'box'
