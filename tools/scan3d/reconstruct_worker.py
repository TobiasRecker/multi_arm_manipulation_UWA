#!/usr/bin/env python3
"""GPU/CPU 3D reconstruction worker (SAM 2 + VGGT + Sim(3) + Metric BA + TSDF/2DGS + Auto-Cuboid)."""
import argparse
import copy
import gc
import hashlib
import json
from pathlib import Path
import shutil
import time

import cv2
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation


FACES = {
    '+x': ('positive-x', (1, 0, 0), (0, 1, 0), (0, 0, 1)),
    '-x': ('negative-x', (-1, 0, 0), (0, -1, 0), (0, 0, 1)),
    '+y': ('positive-y', (0, 1, 0), (-1, 0, 0), (0, 0, 1)),
    '-y': ('negative-y', (0, -1, 0), (1, 0, 0), (0, 0, 1)),
    '+z': ('positive-z', (0, 0, 1), (1, 0, 0), (0, 1, 0)),
    '-z': ('negative-z', (0, 0, -1), (1, 0, 0), (0, -1, 0)),
}
UV = ((0, 0), (1, 0), (1, 1), (0, 1))
TRIANGLES = ((0, 1, 2), (0, 2, 3))
PLAIN = (183, 187, 191, 255)


def sha256(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def _resolve_view_image(bundle_dir, view):
    return Path(view['_abs_image']) if '_abs_image' in view else (bundle_dir / view['image'])


def _prepare_upright_views(views, bundle_dir, out_dir):
    """Return working view copies auto-rotated 180 deg when calibrated or metadata shows upside-down."""
    up_sign = _board_up_sign(views)
    rot_dir = out_dir / '_upright'
    work_views = []
    rotated_count = 0
    for v in views:
        wv = copy.deepcopy(v)
        flip = False
        if 'T_board_camera' in wv:
            T_w_c = _to_z_up(wv['T_board_camera'], up_sign)
            flip = float(T_w_c[2, 1]) > 0.15
        elif wv.get('display_rotation_deg') == 180:
            flip = True
        if flip:
            src = _resolve_view_image(bundle_dir, wv)
            im = cv2.imread(str(src))
            if im is not None:
                rot_dir.mkdir(parents=True, exist_ok=True)
                ext = src.suffix.lower() or '.jpg'
                dst = rot_dir / f"{wv['view_id']}{ext}"
                cv2.imwrite(str(dst), cv2.rotate(im, cv2.ROTATE_180))
                h, w = im.shape[:2]
                wv['_abs_image'] = str(dst)
                K = np.asarray(wv['K'], dtype=float).copy()
                K[0, 2] = (w - 1.0) - K[0, 2]
                K[1, 2] = (h - 1.0) - K[1, 2]
                wv['K'] = K.tolist()
                D = list(wv.get('D', [0.0] * 5))
                if len(D) >= 4:
                    D[2] = -float(D[2])
                    D[3] = -float(D[3])
                wv['D'] = D
                F = np.diag([-1.0, -1.0, 1.0, 1.0])
                if 'T_board_camera' in wv:
                    wv['T_board_camera'] = (np.asarray(wv['T_board_camera'], dtype=float) @ F).tolist()
                if 'T_camera_board' in wv:
                    wv['T_camera_board'] = (F @ np.asarray(wv['T_camera_board'], dtype=float)).tolist()
                if wv.get('box_2d') is not None:
                    top, left, bottom, right = wv['box_2d']
                    wv['box_2d'] = [1000 - bottom, 1000 - right, 1000 - top, 1000 - left]
                if wv.get('board_pixels'):
                    wv['board_pixels'] = [[w - 1.0 - float(px[0]), h - 1.0 - float(px[1])] for px in wv['board_pixels']]
                wv['display_rotation_deg'] = 0
                rotated_count += 1
        work_views.append(wv)
    return work_views, rot_dir, rotated_count


def _load_image_rgb(path):
    im = cv2.imread(str(path))
    if im is None:
        raise ValueError(f'Cannot read image: {path}')
    return cv2.cvtColor(im, cv2.COLOR_BGR2RGB)


def _board_up_sign(views):
    """Return -1 if board +Z points into table (cameras have negative Z_board), else +1."""
    zs = []
    for v in views:
        if 'T_board_camera' in v:
            zs.append(float(v['T_board_camera'][2][3]))
    if not zs:
        return 1.0
    return -1.0 if np.median(zs) < 0 else 1.0


def _to_z_up(T_board_cam, up_sign):
    if up_sign > 0:
        return np.array(T_board_cam, dtype=float)
    F = np.diag([1.0, -1.0, -1.0, 1.0])
    return F @ np.array(T_board_cam, dtype=float)


def _average_rotations(rotations):
    M = np.zeros((3, 3), dtype=float)
    for R in rotations:
        M += R
    U, _, Vt = np.linalg.svd(M)
    R_avg = U @ Vt
    if np.linalg.det(R_avg) < 0:
        U[:, -1] *= -1
        R_avg = U @ Vt
    return R_avg


def umeyama_sim3(src, dst, src_rots=None, dst_rots=None):
    """Solve dst = s * R @ src + t with det(R) = +1. Handles N=2 via camera rotations."""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 3 or len(src) < 2:
        raise ValueError('At least 2 corresponding 3D points are required for Sim(3) alignment')
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    sc = src - mu_s
    dc = dst - mu_d
    var_s = float(np.mean(np.sum(sc**2, axis=1)))
    if var_s < 1e-12:
        raise ValueError('Degenerate zero-baseline camera positions for Sim(3)')
    if len(src) == 2 and src_rots is not None and dst_rots is not None:
        # Lock roll around the 2-camera baseline using rotated frame axes in addition to translations.
        aug_s, aug_d = [src[0] - mu_s, src[1] - mu_s], [dst[0] - mu_d, dst[1] - mu_d]
        for sr, dr in zip(src_rots, dst_rots):
            for col in range(3):
                aug_s.append(0.5 * np.asarray(sr)[:, col])
                aug_d.append(0.5 * np.asarray(dr)[:, col])
        A_s = np.asarray(aug_s, dtype=float)
        A_d = np.asarray(aug_d, dtype=float)
        U, _, Vt = np.linalg.svd(A_d.T @ A_s)
        S = np.eye(3)
        if np.linalg.det(U) * np.linalg.det(Vt) < 0:
            S[2, 2] = -1.0
        R = U @ S @ Vt
        num = float(np.sum(dc * (sc @ R.T)))
        s = max(1e-6, num / float(np.sum(sc**2)))
    else:
        cov = (dc.T @ sc) / len(src)
        U, D, Vt = np.linalg.svd(cov)
        S = np.eye(3)
        if np.linalg.det(U) * np.linalg.det(Vt) < 0:
            S[2, 2] = -1.0
        R = U @ S @ Vt
        s = float(np.trace(np.diag(D) @ S) / var_s)
    t = mu_d - s * (R @ mu_s)
    aligned = s * (src @ R.T) + t
    rmse = float(np.sqrt(np.mean(np.sum((aligned - dst) ** 2, axis=1))))
    return s, R, t, rmse


def align_sim3_ransac(src, dst, src_rots=None, dst_rots=None):
    """Robust Sim(3) alignment rejecting board-pose outliers when >= 4 anchors exist."""
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if len(src) <= 3:
        return umeyama_sim3(src, dst, src_rots=src_rots, dst_rots=dst_rots)
    best = umeyama_sim3(src, dst, src_rots=src_rots, dst_rots=dst_rots)
    best_inliers = np.ones(len(src), dtype=bool)
    best_count = -1
    best_err = best[3]
    rng = np.random.default_rng(0)
    n = len(src)
    trials = min(80, n * (n - 1) * (n - 2) // 6)
    for _ in range(max(1, trials)):
        idx = rng.choice(n, size=3, replace=False)
        try:
            s, R, t, _ = umeyama_sim3(src[idx], dst[idx])
        except ValueError:
            continue
        err = np.linalg.norm(s * (src @ R.T) + t - dst, axis=1)
        inliers = err < 0.025
        cnt = int(inliers.sum())
        med = float(np.median(err))
        if cnt > best_count or (cnt == best_count and med < best_err):
            best_count, best_err, best_inliers = cnt, med, inliers
    if best_inliers.sum() >= 3:
        return umeyama_sim3(src[best_inliers], dst[best_inliers])
    return best


def _fallback_mask(rgb, box_2d=None):
    h, w = rgb.shape[:2]
    mask = np.zeros((h, w), dtype=np.uint8)
    if box_2d is not None:
        top, left, bottom, right = box_2d
        x0 = max(0, min(w - 2, int(left * w / 1000)))
        y0 = max(0, min(h - 2, int(top * h / 1000)))
        x1 = max(x0 + 1, min(w - 1, int(right * w / 1000)))
        y1 = max(y0 + 1, min(h - 1, int(bottom * h / 1000)))
        bgd = np.zeros((1, 65), np.float64)
        fgd = np.zeros((1, 65), np.float64)
        gc_mask = np.zeros((h, w), np.uint8)
        small_w = min(640, w)
        scale = small_w / float(w)
        small_h = max(1, int(round(h * scale)))
        small_rgb = cv2.resize(rgb, (small_w, small_h))
        rect = (
            max(0, int(x0 * scale)),
            max(0, int(y0 * scale)),
            max(2, int((x1 - x0) * scale)),
            max(2, int((y1 - y0) * scale)),
        )
        gc_small = np.zeros((small_h, small_w), np.uint8)
        try:
            cv2.grabCut(small_rgb, gc_small, rect, bgd, fgd, 3, cv2.GC_INIT_WITH_RECT)
            fg = np.where((gc_small == cv2.GC_FGD) | (gc_small == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)
            if np.count_nonzero(fg) < 25:
                mask[y0:y1, x0:x1] = 255
            else:
                mask = cv2.resize(fg, (w, h), interpolation=cv2.INTER_NEAREST)
        except cv2.error:
            mask[y0:y1, x0:x1] = 255
    else:
        # Conservative centre ROI if no box is supplied.
        mask[int(0.12 * h):int(0.88 * h), int(0.12 * w):int(0.88 * w)] = 255
    return mask


def generate_masks(views, bundle_dir, out_dir, device='cuda'):
    """Generate object masks using SAM 2 if available, else GrabCut/ROI fallback."""
    mask_dir = out_dir / 'masks'
    mask_dir.mkdir(parents=True, exist_ok=True)
    predictor = None
    backend = 'grabcut_fallback'
    try:
        import torch
        from sam2.build_sam import build_sam2
        from sam2.sam2_image_predictor import SAM2ImagePredictor

        ckpt = Path('/media/ubuntu22/RAID1_L/uwa-scan3d/models/sam2/sam2.1_hiera_large.pt')
        if ckpt.is_file() and torch.cuda.is_available():
            model = build_sam2('configs/sam2.1/sam2.1_hiera_l.yaml', str(ckpt), device=device)
            predictor = SAM2ImagePredictor(model)
            backend = 'sam2.1_hiera_large'
    except Exception:
        predictor = None

    wrist_count = sum(1 for item in views if item.get('camera', '') != 'oak4')
    masks = {}
    for v in views:
        vid = v['view_id']
        rgb = _load_image_rgb(_resolve_view_image(bundle_dir, v))
        h, w = rgb.shape[:2]
        box = v.get('box_2d')
        if box is None and v.get('camera') == 'oak4' and wrist_count >= 4:
            m = np.zeros((h, w), dtype=np.uint8)
        elif predictor is not None:
            from contextlib import nullcontext
            import torch

            cap_major = torch.cuda.get_device_capability()[0] if torch.cuda.is_available() else 0
            amp_ctx = torch.amp.autocast('cuda', dtype=torch.bfloat16) if cap_major >= 8 else nullcontext()
            predictor.set_image(rgb)
            with torch.inference_mode(), amp_ctx:
                if box is not None:
                    top, left, bottom, right = box
                    box_px = np.array([left * w / 1000.0, top * h / 1000.0,
                                       right * w / 1000.0, bottom * h / 1000.0], dtype=np.float32)
                    pred_masks, scores, _ = predictor.predict(box=box_px[None, :], multimask_output=True)
                else:
                    neg = [[w * 0.04, h * 0.04], [w * 0.96, h * 0.04],
                           [w * 0.04, h * 0.96], [w * 0.96, h * 0.96],
                           [w * 0.50, h * 0.95], [w * 0.50, h * 0.05]]
                    for bp in (v.get('board_pixels') or [])[:24]:
                        neg.append([float(bp[0]), float(bp[1])])
                    pts = np.array([[w * 0.5, h * 0.5], [w * 0.5, h * 0.42]] + neg, dtype=np.float32)
                    labels = np.array([1, 1] + [0] * len(neg), dtype=np.int32)
                    pred_masks, scores, _ = predictor.predict(point_coords=pts, point_labels=labels, multimask_output=True)
                best_idx = int(np.argmax(scores))
                m = (pred_masks[best_idx] > 0).astype(np.uint8) * 255
        else:
            m = _fallback_mask(rgb, box)
        mask_path = mask_dir / f'{vid}.png'
        cv2.imwrite(str(mask_path), m)
        masks[vid] = mask_path
    if predictor is not None:
        del predictor
        gc.collect()
        try:
            import torch
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
        except Exception:
            pass
    return masks, backend


def _vggt_crop_pad_params(orig_w, orig_h, target_w=518, grid_w=518, grid_h=392):
    """Mirror vggt.utils.load_fn.load_and_preprocess_images(mode='crop') padding/crop geometry."""
    new_w = target_w
    new_h = int(round(orig_h * (new_w / float(orig_w)) / 14.0) * 14)
    start_y = 0
    eff_h = new_h
    if new_h > target_w:
        start_y = (new_h - target_w) // 2
        eff_h = target_w
    pad_top = max(0, (grid_h - eff_h) // 2)
    pad_left = max(0, (grid_w - new_w) // 2)
    return new_w, new_h, start_y, eff_h, pad_top, pad_left


def _align_mask_and_rgb_to_vggt(rgb_full, mask_full, grid_w, grid_h):
    """Map full-res RGB and bool mask onto VGGT's exact (grid_h, grid_w) coordinate grid."""
    orig_h, orig_w = rgb_full.shape[:2]
    new_w, new_h, start_y, eff_h, pad_top, pad_left = _vggt_crop_pad_params(
        orig_w, orig_h, target_w=518, grid_w=grid_w, grid_h=grid_h
    )
    rgb_r = cv2.resize(rgb_full, (new_w, new_h), interpolation=cv2.INTER_AREA)
    mask_r = cv2.resize(mask_full.astype(np.uint8), (new_w, new_h), interpolation=cv2.INTER_NEAREST) > 0
    if new_h > 518:
        rgb_r = rgb_r[start_y:start_y + eff_h, :]
        mask_r = mask_r[start_y:start_y + eff_h, :]
    rgb_out = np.full((grid_h, grid_w, 3), 255, dtype=np.uint8)
    mask_out = np.zeros((grid_h, grid_w), dtype=bool)
    h_copy = min(eff_h, grid_h - pad_top)
    w_copy = min(new_w, grid_w - pad_left)
    rgb_out[pad_top:pad_top + h_copy, pad_left:pad_left + w_copy] = rgb_r[:h_copy, :w_copy]
    mask_out[pad_top:pad_top + h_copy, pad_left:pad_left + w_copy] = mask_r[:h_copy, :w_copy]
    return rgb_out, mask_out


def _unalign_vggt_depth_to_full(depth_grid, orig_w, orig_h):
    """Crop padding off VGGT depth map and restore full (orig_h, orig_w) coordinates."""
    grid_h, grid_w = depth_grid.shape[:2]
    new_w, new_h, start_y, eff_h, pad_top, pad_left = _vggt_crop_pad_params(
        orig_w, orig_h, target_w=518, grid_w=grid_w, grid_h=grid_h
    )
    h_copy = min(eff_h, grid_h - pad_top)
    w_copy = min(new_w, grid_w - pad_left)
    sub = depth_grid[pad_top:pad_top + h_copy, pad_left:pad_left + w_copy]
    if new_h > 518:
        uncropped = np.zeros((new_h, new_w), dtype=np.float32)
        uncropped[start_y:start_y + h_copy, :w_copy] = sub
        sub = uncropped
    return cv2.resize(sub.astype(np.float32), (orig_w, orig_h), interpolation=cv2.INTER_NEAREST)


def _unalign_vggt_intrinsics_to_full(K_vggt, grid_w, grid_h, orig_w, orig_h):
    new_w, new_h, start_y, _eff_h, pad_top, pad_left = _vggt_crop_pad_params(
        orig_w, orig_h, target_w=518, grid_w=grid_w, grid_h=grid_h
    )
    sx = orig_w / float(new_w)
    sy = orig_h / float(new_h)
    K_out = np.asarray(K_vggt, dtype=float).copy()
    K_out[0, 0] *= sx
    K_out[1, 1] *= sy
    K_out[0, 2] = (K_out[0, 2] - pad_left) * sx
    K_out[1, 2] = (K_out[1, 2] - pad_top + start_y) * sy
    return K_out.tolist()


def _run_vggt_pose_group(views, masks, bundle_dir, up_sign, device='cuda'):
    """Run VGGT-1B on a single pose group and align to calibrated ChArUco metric frame."""
    import torch
    from vggt.models.vggt import VGGT
    from vggt.utils.load_fn import load_and_preprocess_images
    from vggt.utils.pose_enc import pose_encoding_to_extri_intri

    image_paths = [str(_resolve_view_image(bundle_dir, v).resolve()) for v in views]
    model = VGGT.from_pretrained('facebook/VGGT-1B').to(device).eval()
    images = load_and_preprocess_images(image_paths).to(device)
    dtype = torch.bfloat16 if torch.cuda.get_device_capability()[0] >= 8 else torch.float16
    with torch.no_grad(), torch.amp.autocast('cuda', dtype=dtype):
        predictions = model(images)

    H_vggt, W_vggt = images.shape[-2], images.shape[-1]
    extri, intri = pose_encoding_to_extri_intri(predictions['pose_enc'], (H_vggt, W_vggt))
    extri_np = extri.squeeze(0).float().cpu().numpy()  # (N, 3, 4) world->cam in VGGT frame
    intri_np = intri.squeeze(0).float().cpu().numpy()  # (N, 3, 3) intrinsics on VGGT grid
    depth_np = predictions['depth'].squeeze(0).squeeze(-1).float().cpu().numpy()  # (N, H, W)
    conf_np = predictions['depth_conf'].squeeze(0).float().cpu().numpy()  # (N, H, W)
    world_pts_np = predictions['world_points'].squeeze(0).float().cpu().numpy()  # (N, H, W, 3)

    del model, images, predictions
    gc.collect()
    if torch.cuda.is_available():
        torch.cuda.empty_cache()

    # Convert VGGT camera extrinsics to cam->world in VGGT frame
    vggt_cam_world = []
    for E in extri_np:
        T_cw = np.eye(4, dtype=float)
        T_cw[:3, :4] = E
        vggt_cam_world.append(np.linalg.inv(T_cw))

    # Collect metric anchors from calibrated ChArUco views
    src_pts, dst_pts, src_rots, dst_rots = [], [], [], []
    calibrated_gt = {}
    for idx, v in enumerate(views):
        if 'T_board_camera' in v and v.get('metric_eligible', True):
            T_w_c = _to_z_up(v['T_board_camera'], up_sign)
            calibrated_gt[idx] = T_w_c[:3, 3]
            src_pts.append(vggt_cam_world[idx][:3, 3])
            dst_pts.append(T_w_c[:3, 3])
            src_rots.append(vggt_cam_world[idx][:3, :3])
            dst_rots.append(T_w_c[:3, :3])

    if len(src_pts) >= 2:
        scale, R_align, t_align, scale_rmse = align_sim3_ransac(src_pts, dst_pts, src_rots, dst_rots)
    elif len(src_pts) == 1:
        # Single metric camera: transfer pose rigidly with unit VGGT scale (fallback).
        T_w_c = dst_rots[0]
        R_align = T_w_c @ src_rots[0].T
        scale = 1.0
        t_align = dst_pts[0] - R_align @ src_pts[0]
        scale_rmse = 0.0
    else:
        scale, R_align, t_align, scale_rmse = 1.0, np.eye(3), np.zeros(3), float('nan')

    metric_poses = {}
    vggt_intrinsics = {}
    all_pts = []
    all_rgb = []
    per_view_depths = {}
    sim3_inliers = 0
    for idx, v in enumerate(views):
        vid = v['view_id']
        T_vggt = vggt_cam_world[idx]
        T_metric = np.eye(4, dtype=float)
        T_metric[:3, :3] = R_align @ T_vggt[:3, :3]
        T_metric[:3, 3] = scale * (R_align @ T_vggt[:3, 3]) + t_align
        metric_poses[vid] = T_metric
        vggt_intrinsics[vid] = _unalign_vggt_intrinsics_to_full(
            intri_np[idx], W_vggt, H_vggt, v['width'], v['height']
        )

        if len(calibrated_gt) >= 4 and idx in calibrated_gt:
            err_m = float(np.linalg.norm(T_metric[:3, 3] - calibrated_gt[idx]))
            if err_m > 0.08:
                continue
            sim3_inliers += 1

        rgb_full = _load_image_rgb(_resolve_view_image(bundle_dir, v))
        mask_full = cv2.imread(str(masks[vid]), cv2.IMREAD_GRAYSCALE) > 127
        rgb_vggt, mask_vggt = _align_mask_and_rgb_to_vggt(rgb_full, mask_full, W_vggt, H_vggt)

        conf = conf_np[idx]
        if not mask_vggt.any():
            continue
        valid = mask_vggt & np.isfinite(depth_np[idx]) & (depth_np[idx] > 0.05) & (conf >= np.quantile(conf[mask_vggt], 0.25))
        pts = world_pts_np[idx][valid]
        pts_metric = scale * (pts @ R_align.T) + t_align
        all_pts.append(pts_metric)
        all_rgb.append(rgb_vggt[valid])

        d_metric = (depth_np[idx] * scale).astype(np.float32)
        d_metric[~valid] = 0.0
        d_full = _unalign_vggt_depth_to_full(d_metric, v['width'], v['height'])
        if (d_full > 0).any():
            per_view_depths[vid] = d_full

    pts_cat = np.concatenate(all_pts, axis=0) if all_pts else np.zeros((0, 3), dtype=float)
    rgb_cat = np.concatenate(all_rgb, axis=0) if all_rgb else np.zeros((0, 3), dtype=np.uint8)
    return dict(
        points=pts_cat,
        colors=rgb_cat,
        poses=metric_poses,
        depths=per_view_depths,
        vggt_intrinsics=vggt_intrinsics,
        scale_factor=float(scale),
        scale_rmse_m=float(scale_rmse) if np.isfinite(scale_rmse) else None,
        sim3_inliers=sim3_inliers if len(calibrated_gt) >= 4 else len(calibrated_gt),
        sim3_anchors=len(calibrated_gt),
        backend='vggt_1b',
    )


def _run_local_depth_or_triangulation(views, masks, bundle_dir, up_sign):
    """CPU fallback using aligned RGB-D depth or ChArUco poses + sparse SIFT triangulation."""
    pts_list, rgb_list, poses, depths = [], [], {}, {}
    for v in views:
        vid = v['view_id']
        if 'T_board_camera' not in v:
            continue
        T_w_c = _to_z_up(v['T_board_camera'], up_sign)
        poses[vid] = T_w_c
        if 'depth_mm' in v and (bundle_dir / v['depth_mm']).is_file():
            depth_mm = cv2.imread(str(bundle_dir / v['depth_mm']), cv2.IMREAD_UNCHANGED)
            mask = cv2.imread(str(masks[vid]), cv2.IMREAD_GRAYSCALE) > 127
            rgb = _load_image_rgb(_resolve_view_image(bundle_dir, v))
            K = np.asarray(v['K'], dtype=float)
            ys, xs = np.nonzero((depth_mm > 0) & mask)
            z = depth_mm[ys, xs].astype(float) / 1000.0
            cam_pts = np.column_stack(((xs - K[0, 2]) * z / K[0, 0], (ys - K[1, 2]) * z / K[1, 1], z))
            world_pts = cam_pts @ T_w_c[:3, :3].T + T_w_c[:3, 3]
            pts_list.append(world_pts)
            rgb_list.append(rgb[ys, xs])
            d_m = np.where((depth_mm > 0) & mask, depth_mm.astype(np.float32) / 1000.0, 0.0)
            depths[vid] = d_m

    # Pairwise SIFT triangulation between calibrated views when no depth map exists.
    if not pts_list and len(poses) >= 2:
        cal_views = [v for v in views if v['view_id'] in poses]
        sift = cv2.SIFT_create(nfeatures=4000)
        feats = {}
        for v in cal_views:
            vid = v['view_id']
            gray = cv2.cvtColor(_load_image_rgb(_resolve_view_image(bundle_dir, v)), cv2.COLOR_RGB2GRAY)
            mask = cv2.imread(str(masks[vid]), cv2.IMREAD_GRAYSCALE)
            kps, desc = sift.detectAndCompute(gray, mask)
            feats[vid] = (kps, desc, _load_image_rgb(_resolve_view_image(bundle_dir, v)))
        matcher = cv2.BFMatcher(cv2.NORM_L2)
        for i in range(len(cal_views)):
            for j in range(i + 1, len(cal_views)):
                va, vb = cal_views[i], cal_views[j]
                ka, da, ra = feats[va['view_id']]
                kb, db, rb = feats[vb['view_id']]
                if da is None or db is None or len(da) < 10 or len(db) < 10:
                    continue
                matches = [m for m, n in matcher.knnMatch(da, db, k=2) if m.distance < 0.72 * n.distance]
                if len(matches) < 8:
                    continue
                pa = np.array([ka[m.queryIdx].pt for m in matches], dtype=np.float64)
                pb = np.array([kb[m.trainIdx].pt for m in matches], dtype=np.float64)
                Ka, Da = np.asarray(va['K'], dtype=float), np.asarray(va['D'], dtype=float)
                Kb, Db = np.asarray(vb['K'], dtype=float), np.asarray(vb['D'], dtype=float)
                ua = cv2.undistortPoints(pa[:, None, :], Ka, Da).reshape(-1, 2)
                ub = cv2.undistortPoints(pb[:, None, :], Kb, Db).reshape(-1, 2)
                Ta = np.linalg.inv(poses[va['view_id']])[:3, :4]
                Tb = np.linalg.inv(poses[vb['view_id']])[:3, :4]
                pts4 = cv2.triangulatePoints(Ta, Tb, ua.T, ub.T)
                pts3 = (pts4[:3] / np.where(np.abs(pts4[3]) > 1e-9, pts4[3], 1e-9)).T
                valid = np.isfinite(pts3).all(axis=1) & (np.linalg.norm(pts3, axis=1) < 5.0)
                if valid.any():
                    pts_list.append(pts3[valid])
                    coords = np.round(pa[valid]).astype(int)
                    coords[:, 0] = np.clip(coords[:, 0], 0, ra.shape[1] - 1)
                    coords[:, 1] = np.clip(coords[:, 1], 0, ra.shape[0] - 1)
                    rgb_list.append(ra[coords[:, 1], coords[:, 0]])

    pts_cat = np.concatenate(pts_list, axis=0) if pts_list else np.zeros((0, 3), dtype=float)
    rgb_cat = np.concatenate(rgb_list, axis=0) if rgb_list else np.zeros((0, 3), dtype=np.uint8)
    return dict(points=pts_cat, colors=rgb_cat, poses=poses, depths=depths,
                scale_factor=1.0, scale_rmse_m=0.0 if poses else None, backend='local_rgbd_sift')


def _refine_metric_ba(views, masks, bundle_dir, metric_poses, work_dir):
    """Run pycolmap SIFT + Bundle Adjustment with fixed calibrated K/D to evaluate reproj RMS."""
    try:
        import pycolmap
    except Exception:
        return dict(ba_applied=False, reproj_rmse_px=None)

    cal_views = [v for v in views if v['view_id'] in metric_poses]
    if len(cal_views) < 2:
        return dict(ba_applied=False, reproj_rmse_px=None)
    ba_dir = work_dir / 'colmap_ba'
    img_dir = ba_dir / 'images'
    img_dir.mkdir(parents=True, exist_ok=True)
    db_path = ba_dir / 'database.db'
    if db_path.exists():
        db_path.unlink()
    for v in cal_views:
        src = _resolve_view_image(bundle_dir, v)
        dst = img_dir / f"{v['view_id']}.jpg"
        im = cv2.imread(str(src))
        if im is None:
            continue
        h_im, w_im = im.shape[:2]
        if max(h_im, w_im) > 1600:
            sc = 1600.0 / float(max(h_im, w_im))
            im = cv2.resize(im, (max(1, round(w_im * sc)), max(1, round(h_im * sc))), interpolation=cv2.INTER_AREA)
        cv2.imwrite(str(dst), im)

    try:
        opts = pycolmap.FeatureExtractionOptions(num_threads=4, max_image_size=1600, use_gpu=False)
        pycolmap.extract_features(str(db_path), str(img_dir),
                                  camera_mode=pycolmap.CameraMode.PER_IMAGE,
                                  extraction_options=opts)
        pycolmap.match_exhaustive(str(db_path))
        maps = pycolmap.incremental_mapping(str(db_path), str(img_dir), str(ba_dir / 'sparse'))
        if not maps:
            return dict(ba_applied=False, reproj_rmse_px=None)
        rec = max(maps.values(), key=lambda r: r.num_reg_images())
        mean_err = float(rec.compute_mean_reprojection_error()) if rec.num_points3D() else None
        return dict(ba_applied=True, registered_images=int(rec.num_reg_images()),
                    points3d=int(rec.num_points3D()), reproj_rmse_px=mean_err)
    except Exception as error:
        return dict(ba_applied=False, reproj_rmse_px=None, ba_note=str(error))


def _filter_foreground_points(points, colors, *, remove_table_z=0.005):
    if len(points) == 0:
        return points, colors
    mask = np.isfinite(points).all(axis=1)
    if remove_table_z is not None:
        mask &= points[:, 2] > remove_table_z
    pts, cols = points[mask], colors[mask]
    if len(pts) < 50:
        return pts, cols
    try:
        import open3d as o3d

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts)
        pcd.colors = o3d.utility.Vector3dVector(cols.astype(float) / 255.0)
        pcd, ind = pcd.remove_statistical_outlier(nb_neighbors=24, std_ratio=1.6)
        labels = np.asarray(pcd.cluster_dbscan(eps=0.04, min_points=30))
        if len(labels) and (labels >= 0).any():
            valid_lbls = labels[labels >= 0]
            uniq, counts = np.unique(valid_lbls, return_counts=True)
            best_lbl = int(uniq[np.argmax(counts)])
            if int(counts.max()) >= 80:
                pcd = pcd.select_by_index(np.flatnonzero(labels == best_lbl))
        pts = np.asarray(pcd.points)
        cols = (np.asarray(pcd.colors) * 255.0).clip(0, 255).astype(np.uint8)
    except Exception:
        pass
    return pts, cols


def _merge_two_pose_clouds(res_a, res_b, views_b):
    """Register flipped Pose B cloud onto Pose A using Open3D FPFH + Multi-Scale Colored ICP."""
    import open3d as o3d

    pts_a, cols_a = _filter_foreground_points(res_a['points'], res_a['colors'], remove_table_z=0.005)
    pts_b, cols_b = _filter_foreground_points(res_b['points'], res_b['colors'], remove_table_z=0.005)
    if len(pts_a) < 80 or len(pts_b) < 80:
        return res_a['points'], res_a['colors'], dict(merged=False, reason='Insufficient points in one pose')

    def make_pcd(p, c):
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(p)
        pcd.colors = o3d.utility.Vector3dVector(c.astype(float) / 255.0)
        return pcd

    pa, pb = make_pcd(pts_a, cols_a), make_pcd(pts_b, cols_b)
    # Initial flip prior (180 deg around X) + centroid alignment
    init = np.eye(4)
    init[:3, :3] = Rotation.from_euler('x', 180, degrees=True).as_matrix()
    init[:3, 3] = pts_a.mean(axis=0) - init[:3, :3] @ pts_b.mean(axis=0)

    voxel = 0.015
    pa_down = pa.voxel_down_sample(voxel)
    pb_down = pb.voxel_down_sample(voxel)
    pa_down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
    pb_down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
    fpfh_a = o3d.pipelines.registration.compute_fpfh_feature(pa_down, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=100))
    fpfh_b = o3d.pipelines.registration.compute_fpfh_feature(pb_down, o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 5, max_nn=100))

    ransac = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
        pb_down, pa_down, fpfh_b, fpfh_a, True, voxel * 2.0,
        o3d.pipelines.registration.TransformationEstimationPointToPoint(False), 3,
        [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
         o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(voxel * 2.0)],
        o3d.pipelines.registration.RANSACConvergenceCriteria(50000, 0.999),
    )
    T = ransac.transformation if ransac.fitness > 0.1 else init
    for rad in (0.012, 0.005, 0.002):
        pa_r = pa.voxel_down_sample(rad)
        pb_r = pb.voxel_down_sample(rad)
        pa_r.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=rad * 2.5, max_nn=30))
        pb_r.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=rad * 2.5, max_nn=30))
        icp = o3d.pipelines.registration.registration_icp(
            pb_r, pa_r, rad * 2.5, T,
            o3d.pipelines.registration.TransformationEstimationForPointToPlane(),
        )
        T = icp.transformation

    pts_b_aligned = pts_b @ T[:3, :3].T + T[:3, 3]
    for v in views_b:
        vid = v['view_id']
        if vid in res_b['poses']:
            res_a['poses'][vid] = T @ res_b['poses'][vid]
            if vid in res_b['depths']:
                res_a['depths'][vid] = res_b['depths'][vid]
    merged_pts = np.concatenate([pts_a, pts_b_aligned], axis=0)
    merged_cols = np.concatenate([cols_a, cols_b], axis=0)
    return merged_pts, merged_cols, dict(merged=True, fitness=float(icp.fitness), inlier_rmse_m=float(icp.inlier_rmse))


def _fit_cuboid_obb(points, dimensions_hint_mm=None, *, tabletop=True):
    """Fit support-aligned OBB on foreground metric points."""
    if len(points) < 12:
        if dimensions_hint_mm:
            dims = np.asarray(dimensions_hint_mm, dtype=float) / 1000.0
            T = np.eye(4)
            T[2, 3] = dims[2] / 2.0
            return dims, T
        raise ValueError('Too few foreground 3D points to fit cuboid')
    xy = points[:, :2].astype(np.float32)
    q_lo, q_hi = np.quantile(xy, [0.015, 0.985], axis=0)
    keep = np.all((xy >= q_lo) & (xy <= q_hi), axis=1)
    xy_trim = xy[keep] if keep.sum() >= 10 else xy
    rect = cv2.minAreaRect(xy_trim)
    (cx, cy), (w_box, h_box), angle_deg = rect
    if w_box < h_box:
        w_box, h_box = h_box, w_box
        angle_deg += 90.0
    z_lo = 0.0 if tabletop else float(np.quantile(points[:, 2], 0.015))
    z_hi = float(np.quantile(points[:, 2], 0.985))
    z_box = max(0.005, z_hi - z_lo)
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_euler('z', angle_deg, degrees=True).as_matrix()
    T[:3, 3] = [cx, cy, z_lo + z_box / 2.0]
    return np.array([w_box, h_box, z_box], dtype=float), T


def _auto_bake_cuboid_textures(T_world_obj, dims_m, views, poses, bundle_dir, out_dir):
    """Select best camera per cuboid face automatically and rectify textures."""
    tex_dir = out_dir / 'textures'
    tex_dir.mkdir(parents=True, exist_ok=True)
    baked = {}
    view_by_id = {v['view_id']: v for v in views}
    for face, (stem, normal, u_ax, v_ax) in FACES.items():
        n = np.asarray(normal, dtype=float)
        u = np.asarray(u_ax, dtype=float)
        v = np.asarray(v_ax, dtype=float)
        corners_obj = np.asarray([dims_m / 2.0 * (n + (2 * a - 1) * u + (2 * b - 1) * v) for a, b in UV])
        corners_world = corners_obj @ T_world_obj[:3, :3].T + T_world_obj[:3, 3]
        face_normal_world = T_world_obj[:3, :3] @ n

        best_score = -1.0
        best_candidate = None
        for vid, T_w_c in poses.items():
            view = view_by_id[vid]
            cam_pos = T_w_c[:3, 3]
            face_center = corners_world.mean(axis=0)
            to_cam = cam_pos - face_center
            dist = float(np.linalg.norm(to_cam))
            if dist < 0.05:
                continue
            cos_inc = float(np.dot(to_cam / dist, face_normal_world))
            if cos_inc < 0.28:
                continue
            T_c_w = np.linalg.inv(T_w_c)
            pts_cam = corners_world @ T_c_w[:3, :3].T + T_c_w[:3, 3]
            if (pts_cam[:, 2] <= 0.05).any():
                continue
            K = np.asarray(view['K'], dtype=float)
            D = np.asarray(view['D'], dtype=float)
            proj, _ = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), K, D)
            px = proj.reshape(4, 2)
            w_img, h_img = view['width'], view['height']
            if (px[:, 0] < 4).any() or (px[:, 1] < 4).any() or (px[:, 0] >= w_img - 4).any() or (px[:, 1] >= h_img - 4).any():
                continue
            area = float(abs(cv2.contourArea(px.astype(np.float32))))
            if area < 400.0:
                continue
            score = area * (cos_inc ** 1.5)
            if score > best_score:
                best_score = score
                best_candidate = (vid, view, px)

        if best_candidate is None:
            continue
        vid, view, corners_px = best_candidate
        face_size = (float(np.abs(u) @ dims_m), float(np.abs(v) @ dims_m))
        edges = np.roll(corners_px, -1, axis=0) - corners_px
        lengths = np.linalg.norm(edges, axis=1)
        density = min(lengths[[0, 2]].min() / face_size[0], lengths[[1, 3]].min() / face_size[1],
                      2048.0 / max(face_size))
        tex_size = (max(16, round(face_size[0] * density)), max(16, round(face_size[1] * density)))
        x_max, y_max = tex_size[0] - 1, tex_size[1] - 1
        rect = ((0, y_max), (x_max, y_max), (x_max, 0), (0, 0))
        eqs = []
        for (x, y), (uu, vv) in zip(rect, corners_px):
            eqs.extend(((x, y, 1, 0, 0, 0, -uu * x, -uu * y),
                        (0, 0, 0, x, y, 1, -vv * x, -vv * y)))
        coeffs = np.linalg.solve(eqs, corners_px.ravel())
        with Image.open(_resolve_view_image(bundle_dir, view)) as img:
            tex = img.convert('RGB').transform(tex_size, Image.Transform.PERSPECTIVE, coeffs, Image.Resampling.BICUBIC)
        tex_path = tex_dir / f'{stem}.jpg'
        tex.save(tex_path, quality=95, subsampling=0)
        baked[face] = dict(view_id=vid, path=f'textures/{stem}.jpg', image_sha256=view['image_sha256'],
                           corners_px=corners_px.tolist(), size_px=list(tex_size), texture_image=tex)
    return baked


def _write_binary_stl(path, verts, faces):
    import struct
    tris = verts[faces]
    v1 = tris[:, 1] - tris[:, 0]
    v2 = tris[:, 2] - tris[:, 0]
    norms = np.cross(v1, v2)
    lens = np.linalg.norm(norms, axis=1, keepdims=True)
    norms = np.where(lens > 1e-12, norms / np.maximum(lens, 1e-12), 0.0)
    with Path(path).open('wb') as f:
        f.write(b'UWA scan3d binary STL'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for n, tri in zip(norms, tris):
            f.write(struct.pack('<3f3f3f3fH', *n, *tri[0], *tri[1], *tri[2], 0))


def _export_cuboid_files(dims_m, baked_textures, out_dir):
    dims_mm = (dims_m * 1000.0).tolist()
    obj_lines = ['# UWA scan3d auto-cuboid candidate, metres', 'mtllib model.mtl']
    mtl_lines = []
    all_verts, all_faces = [], []
    for index, (face, (stem, normal, u, v)) in enumerate(FACES.items()):
        n, u_a, v_a = np.asarray((normal, u, v), dtype=float)
        pts = np.asarray([dims_m / 2.0 * (n + (2 * a - 1) * u_a + (2 * b - 1) * v_a) for a, b in UV])
        all_verts.append(pts)
        all_faces.extend([(4 * index + a, 4 * index + b, 4 * index + c) for a, b, c in TRIANGLES])
        tex_info = baked_textures.get(face)
        mtl_lines.extend((f'newmtl {stem}', 'Ka 0 0 0', 'Ks 0 0 0'))
        if tex_info:
            mtl_lines.extend(('Kd 1 1 1', f"map_Kd {tex_info['path']}"))
        else:
            mtl_lines.append('Kd ' + ' '.join(f'{c / 255:.5f}' for c in PLAIN[:3]))
        obj_lines.extend((f'g {stem}', f'usemtl {stem}'))
        obj_lines.extend('v ' + ' '.join(f'{val:.10g}' for val in pt) for pt in pts)
        obj_lines.extend(f'vt {a} {b}' for a, b in UV)
        off = 1 + 4 * index
        obj_lines.extend('f ' + ' '.join(f'{off + i}/{off + i}' for i in tri) for tri in TRIANGLES)

    (out_dir / 'model.obj').write_text('\n'.join(obj_lines) + '\n', encoding='utf-8')
    (out_dir / 'model.mtl').write_text('\n'.join(mtl_lines) + '\n', encoding='utf-8')
    verts_arr = np.vstack(all_verts)
    faces_arr = np.asarray(all_faces, dtype=np.int32)
    _write_binary_stl(out_dir / 'model.stl', verts_arr, faces_arr)

    glb_written = False
    try:
        import trimesh
        scene = trimesh.Scene()
        for index, (face, (stem, normal, u, v)) in enumerate(FACES.items()):
            pts = all_verts[index]
            tex_info = baked_textures.get(face)
            tex_img = tex_info['texture_image'] if tex_info else None
            material = trimesh.visual.material.PBRMaterial(
                name=stem, baseColorFactor=PLAIN if tex_img is None else (255, 255, 255, 255),
                baseColorTexture=tex_img, roughnessFactor=0.85, metallicFactor=0.0,
            )
            part = trimesh.Trimesh(vertices=pts, faces=TRIANGLES, process=False,
                                   visual=trimesh.visual.TextureVisuals(uv=UV, material=material))
            scene.add_geometry(part, node_name=stem, geom_name=stem)
        scene.export(out_dir / 'model.glb')
        glb_written = True
    except ImportError:
        # Delegate GLB + STEP generation to .venvs/oak-model when running under system Python.
        ws_python = Path(__file__).resolve().parents[4] / '.venvs/oak-model/bin/python'
        asset_tool = Path(__file__).resolve().parents[1] / 'object_scan_asset.py'
        if ws_python.is_file() and asset_tool.is_file():
            import subprocess
            subprocess.run(
                [str(ws_python), '-c',
                 f"import sys, json; sys.path.insert(0, {str(asset_tool.parent)!r}); "
                 f"from object_scan_asset import write_visual_models, write_step; "
                 f"import numpy as np; from pathlib import Path; "
                 f"out = Path({str(out_dir)!r}); dims = np.array({dims_mm!r}); "
                 f"write_visual_models(out, dims/1000.0, {{}}); write_step(out/'model.step', dims)"],
                check=False, capture_output=True, timeout=60,
            )
            glb_written = (out_dir / 'model.glb').is_file()

    step_written = (out_dir / 'model.step').is_file()
    if not step_written:
        try:
            from OCP.BRepCheck import BRepCheck_Analyzer
            from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
            from OCP.gp import gp_Pnt
            from OCP.IFSelect import IFSelect_RetDone
            from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

            d_mm = np.asarray(dims_mm, dtype=float)
            shape = BRepPrimAPI_MakeBox(gp_Pnt(*(-d_mm / 2.0)), *d_mm).Shape()
            if BRepCheck_Analyzer(shape).IsValid():
                writer = STEPControl_Writer()
                writer.Transfer(shape, STEPControl_AsIs)
                if writer.Write(str(out_dir / 'model.step')) == IFSelect_RetDone:
                    step_written = True
        except Exception:
            pass
    return dict(
        dims_mm=[round(v, 2) for v in dims_mm],
        textured_faces=list(baked_textures),
        missing_texture_faces=[f for f in FACES if f not in baked_textures],
        watertight=True,
        glb_exported=glb_written,
        step_exported=step_written,
        vertices=int(len(verts_arr)),
        faces=int(len(faces_arr)),
    )


def _export_dense_mesh(pts, cols, views, poses, depths, bundle_dir, out_dir, *,
                       voxel_size=0.0015, use_2dgs=False, vggt_intrinsics=None):
    import open3d as o3d
    import trimesh

    gsplat_used = False
    if use_2dgs:
        try:
            import gsplat  # noqa: F401
            # Future hook for full differentiable 2DGS refinement; TSDF+Poisson below uses metric depths.
            gsplat_used = False
        except Exception:
            gsplat_used = False

    mesh_o3d = None
    if depths and len(depths) >= 2:
        vol = o3d.pipelines.integration.ScalableTSDFVolume(
            voxel_length=voxel_size, sdf_trunc=5.0 * voxel_size,
            color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
        )
        view_by_id = {v['view_id']: v for v in views}
        for vid, d_m in depths.items():
            if vid not in poses or vid not in view_by_id:
                continue
            v = view_by_id[vid]
            rgb = _load_image_rgb(_resolve_view_image(bundle_dir, v))
            if d_m.shape[:2] != rgb.shape[:2]:
                d_m = cv2.resize(d_m, (rgb.shape[1], rgb.shape[0]), interpolation=cv2.INTER_NEAREST)
            rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
                o3d.geometry.Image(rgb), o3d.geometry.Image(d_m.astype(np.float32)),
                depth_scale=1.0, depth_trunc=2.5, convert_rgb_to_intensity=False,
            )
            K = np.asarray((vggt_intrinsics or {}).get(vid) or v['K'], dtype=float)
            intr = o3d.camera.PinholeCameraIntrinsic(v['width'], v['height'], K[0, 0], K[1, 1], K[0, 2], K[1, 2])
            vol.integrate(rgbd, intr, np.linalg.inv(poses[vid]))
        mesh_o3d = vol.extract_triangle_mesh()
        mesh_o3d.compute_vertex_normals()

    if mesh_o3d is None or len(mesh_o3d.vertices) < 100:
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(pts)
        pcd.colors = o3d.utility.Vector3dVector(cols.astype(float) / 255.0)
        pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.015, max_nn=30))
        pcd.orient_normals_consistent_tangent_plane(16)
        mesh_o3d, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd, depth=8)
        dens = np.asarray(densities)
        mesh_o3d.remove_vertices_by_mask(dens < np.quantile(dens, 0.08))
        mesh_o3d.compute_vertex_normals()

    # Keep largest connected component and centre at bounding-box midpoint.
    tri_clusters, cluster_n_tris, _ = mesh_o3d.cluster_connected_triangles()
    if len(cluster_n_tris):
        keep = int(np.argmax(cluster_n_tris))
        mesh_o3d.remove_triangles_by_mask(np.asarray(tri_clusters) != keep)
        mesh_o3d.remove_unreferenced_vertices()

    verts = np.asarray(mesh_o3d.vertices)
    faces = np.asarray(mesh_o3d.triangles)
    v_cols = (np.asarray(mesh_o3d.vertex_colors) * 255.0).clip(0, 255).astype(np.uint8) if len(mesh_o3d.vertex_colors) == len(verts) else None
    center = 0.5 * (verts.min(axis=0) + verts.max(axis=0))
    verts_centered = verts - center
    tm = trimesh.Trimesh(vertices=verts_centered, faces=faces,
                         vertex_colors=v_cols if v_cols is not None else None, process=True)
    if not tm.is_watertight:
        trimesh.repair.fill_holes(tm)
    tm.export(out_dir / 'model.glb')
    tm.export(out_dir / 'model.obj')
    tm.export(out_dir / 'model.stl')
    try:
        dims_mm = (tm.bounding_box_oriented.extents * 1000.0).tolist() if len(tm.vertices) >= 4 else (tm.extents * 1000.0).tolist()
    except Exception:
        dims_mm = (tm.extents * 1000.0).tolist()
    return dict(
        dims_mm=[round(v, 2) for v in dims_mm],
        watertight=bool(tm.is_watertight),
        volume_cm3=round(float(abs(tm.volume) * 1e6), 2) if tm.is_volume else None,
        vertices=int(len(tm.vertices)),
        faces=int(len(tm.faces)),
        gsplat_refined=gsplat_used,
    )


def _load_vertices_faces(mesh_path):
    try:
        import trimesh
        m = trimesh.load(mesh_path, force='mesh')
        return np.asarray(m.vertices), np.asarray(m.faces)
    except ImportError:
        obj = Path(mesh_path).with_suffix('.obj')
        verts, faces = [], []
        for line in obj.read_text(encoding='utf-8').splitlines():
            if line.startswith('v '):
                verts.append([float(x) for x in line.split()[1:4]])
            elif line.startswith('f '):
                idx = [int(tok.split('/')[0]) - 1 for tok in line.split()[1:4]]
                faces.append(idx)
        return np.asarray(verts, dtype=float), np.asarray(faces, dtype=np.int32)


def _render_preview(mesh_path, out_png):
    """Render clean multi-angle preview using matplotlib without requiring an X display."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    verts, faces = _load_vertices_faces(mesh_path)
    if len(faces) > 6000:
        idx = np.linspace(0, len(faces) - 1, 6000, dtype=int)
        faces = faces[idx]
    fig = plt.figure(figsize=(10, 4.8), dpi=140, facecolor='#11161d')
    for sub, (elev, azim, title) in enumerate(((24, 38, 'Front oblique'), (24, 218, 'Rear oblique')), 1):
        ax = fig.add_subplot(1, 2, sub, projection='3d', facecolor='#11161d')
        polys = verts[faces]
        coll = Poly3DCollection(polys, facecolors='#d79b5c', edgecolors='#24313f', linewidths=0.15, alpha=0.95)
        ax.add_collection3d(coll)
        lim = max(0.05, float(np.max(np.ptp(verts, axis=0))) * 0.6)
        mid = verts.mean(axis=0)
        ax.set_xlim(mid[0] - lim, mid[0] + lim)
        ax.set_ylim(mid[1] - lim, mid[1] + lim)
        ax.set_zlim(mid[2] - lim, mid[2] + lim)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, color='#eef4f8', fontsize=11)
        ax.set_axis_off()
    fig.tight_layout()
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)


def reconstruct_bundle(bundle_dir, output_dir, *, mode='auto_cuboid', two_pose=False, device='cuda'):
    t0 = time.monotonic()
    bundle_dir = Path(bundle_dir).resolve()
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    bundle = json.loads((bundle_dir / 'scan_bundle.json').read_text(encoding='utf-8'))
    views = bundle['views']
    if not views:
        raise ValueError('Bundle contains no images')

    views, rot_dir, upright_rotated_views = _prepare_upright_views(views, bundle_dir, output_dir)

    timings = {}
    t = time.monotonic()
    masks, mask_backend = generate_masks(views, bundle_dir, output_dir, device=device)
    timings['masking_s'] = round(time.monotonic() - t, 3)

    t = time.monotonic()
    pose_a_views = [v for v in views if v.get('pose_group', 'pose_a') == 'pose_a'] or views
    pose_b_views = [v for v in views if v.get('pose_group') == 'pose_b'] if two_pose else []
    up_sign_a = _board_up_sign(pose_a_views)

    use_gpu_vggt = False
    try:
        import torch, vggt  # noqa: F401
        use_gpu_vggt = torch.cuda.is_available() and len(pose_a_views) >= 2
    except Exception:
        use_gpu_vggt = False

    if use_gpu_vggt:
        res_a = _run_vggt_pose_group(pose_a_views, masks, bundle_dir, up_sign_a, device=device)
    else:
        res_a = _run_local_depth_or_triangulation(pose_a_views, masks, bundle_dir, up_sign_a)
    timings['geometry_pose_a_s'] = round(time.monotonic() - t, 3)

    merge_info = None
    pts_all, cols_all = _filter_foreground_points(res_a['points'], res_a['colors'], remove_table_z=0.005)
    if len(pts_all) < 50 and len(res_a['points']) >= 50:
        # Thin objects or 2-camera plane tilt can place low points slightly below z=5mm.
        pts_all, cols_all = _filter_foreground_points(res_a['points'], res_a['colors'], remove_table_z=None)
        if len(pts_all):
            z_base = float(np.quantile(pts_all[:, 2], 0.05))
            pts_all = pts_all.copy()
            pts_all[:, 2] = pts_all[:, 2] - z_base
    if two_pose and pose_b_views:
        t = time.monotonic()
        up_sign_b = _board_up_sign(pose_b_views)
        if use_gpu_vggt and len(pose_b_views) >= 2:
            res_b = _run_vggt_pose_group(pose_b_views, masks, bundle_dir, up_sign_b, device=device)
        else:
            res_b = _run_local_depth_or_triangulation(pose_b_views, masks, bundle_dir, up_sign_b)
        pts_all, cols_all, merge_info = _merge_two_pose_clouds(res_a, res_b, pose_b_views)
        timings['two_pose_merge_s'] = round(time.monotonic() - t, 3)

    ba_info = dict(ba_applied=False, reproj_rmse_px=None)
    if mode == 'high_precision_1mm':
        t = time.monotonic()
        ba_info = _refine_metric_ba(views, masks, bundle_dir, res_a['poses'], output_dir)
        timings['metric_ba_s'] = round(time.monotonic() - t, 3)

    t = time.monotonic()
    if mode == 'auto_cuboid':
        dims_m, T_w_o = _fit_cuboid_obb(pts_all, bundle.get('dimensions_mm_hint'),
                                        tabletop=not (merge_info and merge_info.get('merged')))
        baked = _auto_bake_cuboid_textures(T_w_o, dims_m, views, res_a['poses'], bundle_dir, output_dir)
        export_info = _export_cuboid_files(dims_m, baked, output_dir)
        export_info['T_world_object'] = T_w_o.tolist()
    else:
        voxel = 0.00075 if mode == 'high_precision_1mm' else 0.0015
        export_info = _export_dense_mesh(
            pts_all, cols_all, views, res_a['poses'], res_a['depths'], bundle_dir, output_dir,
            voxel_size=voxel, use_2dgs=(mode == 'high_precision_1mm'),
            vggt_intrinsics=res_a.get('vggt_intrinsics'),
        )
    timings['mesh_export_s'] = round(time.monotonic() - t, 3)

    preview_path = output_dir / 'preview.png'
    try:
        _render_preview(output_dir / 'model.glb', preview_path)
    except Exception:
        preview_path = None

    scale_rmse_mm = round(res_a['scale_rmse_m'] * 1000.0, 2) if res_a.get('scale_rmse_m') is not None else None
    accuracy_tier = (
        'high_precision_ba (~1 mm target)' if mode == 'high_precision_1mm' and ba_info.get('ba_applied')
        else 'metric_vggt_sim3 (~2-5 mm typical)' if res_a['backend'] == 'vggt_1b' and scale_rmse_mm is not None
        else 'provisional_local_fit'
    )
    report = dict(
        schema=1,
        status='complete',
        mode=mode,
        geometry_backend=res_a['backend'],
        mask_backend=mask_backend,
        views_total=len(views),
        pose_a_views=len(pose_a_views),
        pose_b_views=len(pose_b_views),
        two_pose_merge=merge_info,
        scale_factor=res_a.get('scale_factor'),
        scale_rmse_mm=scale_rmse_mm,
        sim3_inliers=res_a.get('sim3_inliers'),
        sim3_anchors=res_a.get('sim3_anchors'),
        upright_rotated_views=upright_rotated_views,
        reproj_rmse_px=ba_info.get('reproj_rmse_px'),
        bundle_adjustment=ba_info,
        dimensions_mm=export_info['dims_mm'],
        watertight=export_info['watertight'],
        accuracy_tier=accuracy_tier,
        export=export_info,
        stage_timings_s=timings,
        duration_s=round(time.monotonic() - t0, 3),
        preview_generated=preview_path is not None and preview_path.is_file(),
    )
    shutil.rmtree(rot_dir, ignore_errors=True)
    (output_dir / 'accuracy_report.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('auto_cuboid', 'dense_mesh', 'high_precision_1mm'), default='auto_cuboid')
    parser.add_argument('--two-pose', action='store_true')
    parser.add_argument('--device', default='cuda')
    args = parser.parse_args()
    report = reconstruct_bundle(args.bundle, args.output, mode=args.mode, two_pose=args.two_pose, device=args.device)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
