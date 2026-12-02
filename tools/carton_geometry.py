"""Finite, camera-local carton landmark measurement. No ROS or device clients.

The landmarks are the four upper ends of the vertical OUTER corner seams,
not the contour of one printed wall. The nominal heights come from the
existing mesh, including its unequal corner heights. No print matching.
"""
import hashlib
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# These default limits describe single-view consistency, not absolute accuracy.
POSITION_LIMIT_M = .01
DEFAULT_CORNER_LIMIT_MM = 1000 * POSITION_LIMIT_M
PILOT_CORNER_LIMIT_MM = 15
ANGLE_LIMIT_DEG = 2.
ASSET_DIRECTORY = Path(__file__).resolve().parents[1] / 'uwa_cell_description/assets/carton_avocado_v1'
PHYSICAL_DIMENSIONS = ASSET_DIRECTORY / 'physical_dimensions.json'


def physical_carton():
    """Use the midpoint for observation and the measured maxima for clearance."""
    source = PHYSICAL_DIMENSIONS.read_bytes()
    measurement = json.loads(source)
    length, width, height = (measurement[key] for key in ('length_m', 'width_range_m', 'rim_height_range_m'))
    width_centre = sum(width) / 2
    height_centre = sum(height) / 2
    return dict(dimensions_m=[length, width_centre, max(height)],
                collision_dimensions_m=[length, max(width), max(height)],
                rim_height_range_m=height,
                rim_landmarks_m=[[0, 0, height_centre], [length, 0, height_centre],
                                 [length, width_centre, height_centre], [0, width_centre, height_centre]],
                sha256=hashlib.sha256(source).hexdigest())


def mesh_landmarks(asset_path):
    asset_path = Path(asset_path)
    asset = json.loads(asset_path.read_text())
    path = asset_path.parent / asset['visual_mesh']
    if hashlib.sha256(path.read_bytes()).hexdigest() != asset['files'][asset['visual_mesh']]:
        raise ValueError('Carton mesh differs from its asset manifest')
    root = ET.parse(path).getroot()
    ns = {'c': root.tag.split('}')[0][1:]}
    source = root.find('.//c:geometry/c:mesh/c:source/c:float_array', ns)
    vertices = np.fromstring(source.text, sep=' ').reshape(-1, 3)
    length, width, _ = asset['dimensions_m']
    points = []
    for x, y in [(0, 0), (length, 0), (length, width), (0, width)]:
        seam = vertices[np.isclose(vertices[:, 0], x, atol=1e-7)
                        & np.isclose(vertices[:, 1], y, atol=1e-7)]
        if len(seam) < 2:
            raise ValueError('The mesh does not define all four vertical corner seams')
        points.append([x, y, float(seam[:, 2].max())])
    return np.asarray(points)


def checked_corners(value):
    if (not isinstance(value, list) or len(value) != 4
            or any(not isinstance(p, list) or len(p) != 2 for p in value)):
        raise ValueError('Four visible outer rim seam points [y,x] are required')
    if any(type(v) is not int or not 0 <= v <= 1000 for p in value for v in p):
        raise ValueError('Landmark coordinates must be integers from 0 to 1000')
    points = np.asarray(value, dtype=np.float64)[:, ::-1]
    if not cv2.isContourConvex(points.astype(np.float32)) or abs(cv2.contourArea(points.astype(np.float32))) < 100:
        raise ValueError('The four outer corner seams must form a convex cyclic polygon')
    return points


def native_pixels(context, corners):
    xy = checked_corners(corners)
    x0, y0, x1, y1 = context['image_window']
    return xy / 1000 * [x1-x0, y1-y0] + [x0, y0]


def rigid_xy(model, observed):
    p, q = model.mean(axis=0), observed.mean(axis=0)
    u, _, vt = np.linalg.svd((model-p).T @ (observed-q))
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    return rotation, q - rotation @ p


def angle_delta(a, b):
    return abs(float(np.arctan2(np.sin(a-b), np.cos(a-b))))


def evaluate(context, corners):
    """Return a local measurement, including rejected per-corner residuals.

    All corner proposals are used. An outlier is never silently dropped.
    Leave-one-out fits assess point consistency, not independent observations.
    """
    pixels = native_pixels(context, corners)
    K, D = np.asarray(context['K'], float), np.asarray(context['D'], float)
    model = np.asarray(context['model_corners_m'], float)
    Tct = np.asarray(context['T_camera_table'], float)
    if (K.shape != (3, 3) or model.shape != (4, 3) or Tct.shape != (4, 4)
            or not all(np.isfinite(v).all() for v in [K, D, model, Tct])):
        raise ValueError('Invalid frozen geometry context')
    Ttc = np.linalg.inv(Tct)
    rays = cv2.undistortPoints(pixels[:, None, :], K, D).reshape(-1, 2)
    rays = np.column_stack([rays, np.ones(4)]) @ Ttc[:3, :3].T
    if np.min(abs(rays[:, 2])) < 1e-5:
        raise ValueError('Viewing rays are parallel to the landmark height plane')
    candidates = []
    geometry = context.get('physical_carton')
    models = [model]
    if geometry:
        low, high = geometry['rim_height_range_m']
        models = [model.copy() for _ in range(4)]
        for side, variant in enumerate(models):
            variant[:, 2] = high
            variant[[side, (side+1) % 4], 2] = low
    # Only proper rigid rotations are fitted. Trying both cyclic orders does
    # not declare 90 degree poses equivalent or permit reflected geometry.
    for variant, reverse, shift in itertools.product(models, [False, True], range(4)):
        order = np.roll(np.arange(4)[::-1] if reverse else np.arange(4), shift)
        p = variant[order]
        distances = (p[:, 2]-Ttc[2, 3]) / rays[:, 2]
        if np.any(distances <= 0):
            continue
        observed = Ttc[:3, 3] + distances[:, None]*rays
        R, t = rigid_xy(p[:, :2], observed[:, :2])
        predicted_xy = p[:, :2] @ R.T + t
        errors = np.linalg.norm(predicted_xy-observed[:, :2], axis=1)
        candidates.append((float(np.mean(errors**2)), order, p, observed, R, t, errors))
    if not candidates:
        raise ValueError('Landmark proposals lie behind the calibrated camera')
    _, order, p, observed, R, t, errors = min(candidates, key=lambda c: c[0])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    centre_model = model[:, :2].mean(axis=0)
    centre = R @ centre_model + t
    spreads, angles = [], []
    for omitted in range(4):
        keep = np.arange(4) != omitted
        r, v = rigid_xy(p[keep, :2], observed[keep, :2])
        spreads.append(float(np.linalg.norm(r @ centre_model + v-centre)))
        angles.append(float(np.rad2deg(angle_delta(np.arctan2(r[1, 0], r[0, 0]), yaw))))
    Tto = np.eye(4)
    Tto[:2, :2], Tto[:2, 3] = R, t
    Tco = Tct @ Tto
    projected = cv2.projectPoints(p, cv2.Rodrigues(Tco[:3, :3])[0], Tco[:3, 3], K, D)[0].reshape(-1, 2)
    residual_pixels = np.linalg.norm(projected-pixels, axis=1)
    corner_limit_mm = context.get('corner_limit_mm', DEFAULT_CORNER_LIMIT_MM)
    if corner_limit_mm not in (DEFAULT_CORNER_LIMIT_MM, PILOT_CORNER_LIMIT_MM):
        raise ValueError('Unsupported carton corner fit limit')
    max_corner_error_mm = float(max(errors)*1000)
    success = (max_corner_error_mm <= corner_limit_mm and max(spreads) <= POSITION_LIMIT_M
               and max(angles) <= ANGLE_LIMIT_DEG)
    return dict(success=bool(success), method='outer_rim_seams_mesh_and_calibrated_table',
                error=None if success else 'Landmarks disagree with the existing carton geometry',
                T_table_object=Tto.tolist(), corner_model_indices=order.tolist(),
                fitted_rim_heights_m=p[:, 2].tolist(),
                observed_native_xy=pixels.tolist(), projected_native_xy=projected.tolist(),
                corner_error_mm=(errors*1000).tolist(), corner_pixel_residual=residual_pixels.tolist(),
                max_corner_error_mm=max_corner_error_mm,
                leave_one_out_centre_spread_mm=max(spreads)*1000,
                leave_one_out_angle_spread_deg=max(angles),
                limits=dict(corner_error_mm=corner_limit_mm,
                            centre_spread_mm=1000*POSITION_LIMIT_M, angle_spread_deg=ANGLE_LIMIT_DEG),
                absolute_accuracy_validated=False,
                limitations=[('The measured low side is fit among four possible orientations.'
                              if context.get('physical_carton') else 'Mesh and its rim heights are image-based estimates.'),
                             'Observed deformations remain in the residuals; no print or perfect rim contour is matched.',
                             'Leave-one-out consistency is not an independent physical accuracy measurement.'])


def model_feedback(result):
    """Return residuals with no target pixel locations for the next observation."""
    return {key: result[key] for key in ['success', 'error', 'corner_error_mm', 'corner_pixel_residual',
            'max_corner_error_mm', 'leave_one_out_centre_spread_mm', 'leave_one_out_angle_spread_deg', 'limits']}


def should_refine_corners(result):
    return not result['success'] or result['max_corner_error_mm'] > DEFAULT_CORNER_LIMIT_MM


def overlay(image_path, context, corners, result=None, *, loaded_image=None):
    """A real raster evidence image; lines are pixels, independent of HTML CSS."""
    x0, y0, x1, y1 = context['image_window']
    if loaded_image is not None:
        image = np.array(loaded_image.crop((x0, y0, x1, y1)).convert('RGB'))[:, :, ::-1].copy()
    else:
        image = cv2.imread(str(image_path))[y0:y1, x0:x1].copy()
    scale = min(1120/image.shape[1], 1000/image.shape[0])
    image = cv2.resize(image, None, fx=scale, fy=scale)
    points = np.rint((native_pixels(context, corners)-[x0, y0])*scale).astype(int)
    cv2.polylines(image, [points], True, (0, 0, 0), 7, cv2.LINE_AA)
    cv2.polylines(image, [points], True, (255, 255, 255), 3, cv2.LINE_AA)
    for label, point in zip('ABCD', points):
        cv2.circle(image, tuple(point), 7, (0, 0, 0), -1, cv2.LINE_AA)
        where = (int(np.clip(point[0]+10, 5, image.shape[1]-35)), int(np.clip(point[1]-10, 30, image.shape[0]-5)))
        cv2.putText(image, label, where, cv2.FONT_HERSHEY_SIMPLEX, .85, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(image, label, where, cv2.FONT_HERSHEY_SIMPLEX, .85, (255, 255, 255), 2, cv2.LINE_AA)
    return image


def propose_carton_roi(loaded_image, context):
    """Fast downsampled adaptive-threshold and cardboard-cue ROI; returns None if uncertain."""
    w_nat, h_nat = map(int, context['image_size'])
    x0, y0, x1, y1 = map(int, context['image_window'])
    cw, ch = x1 - x0, y1 - y0
    if cw < 40 or ch < 40:
        return None
    crop_bgr = np.array(loaded_image.crop((x0, y0, x1, y1)).convert('RGB'))[:, :, ::-1]
    scale = min(1.0, 960.0 / max(cw, ch))
    small = cv2.resize(crop_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1.0 else crop_bgr
    sh, sw = small.shape[:2]

    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    cardboard = cv2.inRange(hsv, (10, 40, 55), (30, 195, 215))
    core = cv2.morphologyEx(cardboard, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13)))
    core = cv2.morphologyEx(core, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (29, 29)))

    green_print = cv2.inRange(hsv, (30, 45, 40), (88, 255, 235))
    yellow_flap = cv2.inRange(hsv, (20, 90, 110), (36, 255, 255))
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    ath = cv2.adaptiveThreshold(
        cv2.GaussianBlur(gray, (5, 5), 0), 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV, 25, 7
    )

    contours, _ = cv2.findContours(core, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = 0.012 * sh * sw
    max_area = 0.35 * sh * sw
    best = None
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area or area > max_area:
            continue
        bx, by, bw, bh = cv2.boundingRect(cnt)
        if bx <= 4 or by <= 4 or (bx + bw) >= sw - 4 or (by + bh) >= sh - 4:
            continue
        if max(bw, bh) / max(1, min(bw, bh)) > 3.0:
            continue
        pad_s = max(20, int(0.30 * max(bw, bh)))
        rx0, ry0 = max(0, bx - pad_s), max(0, by - pad_s)
        rx1, ry1 = min(sw, bx + bw + pad_s), min(sh, by + bh + pad_s)
        cue_px = int(cv2.countNonZero(cv2.bitwise_or(green_print[ry0:ry1, rx0:rx1], yellow_flap[ry0:ry1, rx0:rx1])))
        edge_px = int(cv2.countNonZero(ath[ry0:ry1, rx0:rx1]))
        if cue_px < 120 or edge_px < 400:
            continue
        score = area * (1.0 + min(2.0, cue_px / 1500.0))
        if best is None or score > best[0]:
            best = (score, bx, by, bx + bw, by + bh)
    if best is None:
        return None
    _, lx, ly, rx, ry = best

    ex = int(0.40 * max(rx - lx, ry - ly))
    sx0, sy0 = max(0, lx - ex), max(0, ly - ex)
    sx1, sy1 = min(sw, rx + ex), min(sh, ry + ex)
    adj = cv2.bitwise_or(green_print[sy0:sy1, sx0:sx1], yellow_flap[sy0:sy1, sx0:sx1])
    adj = cv2.morphologyEx(adj, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    ys, xs = np.nonzero(adj)
    if len(xs) > 40:
        lx = min(lx, sx0 + int(np.percentile(xs, 2)))
        rx = max(rx, sx0 + int(np.percentile(xs, 98)))
        ly = min(ly, sy0 + int(np.percentile(ys, 2)))
        ry = max(ry, sy0 + int(np.percentile(ys, 98)))

    nx0, ny0, nx1, ny1 = x0 + lx / scale, y0 + ly / scale, x0 + rx / scale, y0 + ry / scale
    pw = max(120.0, 0.28 * (nx1 - nx0))
    ph = max(120.0, 0.28 * (ny1 - ny0))
    win = [
        int(max(0, np.floor(nx0 - pw))),
        int(max(0, np.floor(ny0 - ph))),
        int(min(w_nat, np.ceil(nx1 + pw))),
        int(min(h_nat, np.ceil(ny1 + ph))),
    ]
    if min(win[2] - win[0], win[3] - win[1]) < 100:
        return None
    return win


def refine_corners_local(loaded_image, context, raw_corners, raw_result, *, evaluator=evaluate):
    """Prefer a passing 10 mm fit, and retain the same search radius in the pilot."""
    if (
        not should_refine_corners(raw_result)
        or raw_result.get('max_corner_error_mm', 999.0) > 18.0
        or raw_result.get('leave_one_out_angle_spread_deg', 999.0) > 1.5
    ):
        return raw_corners, raw_result, None

    base_px = native_pixels(context, raw_corners)
    x0, y0, x1, y1 = context['image_window']
    w_win, h_win = x1 - x0, y1 - y0
    K = np.asarray(context['K'], float)
    Tct = np.asarray(context['T_camera_table'], float)
    try:
        z_cam = abs(float(np.linalg.inv(Tct)[2, 3]))
    except np.linalg.LinAlgError:
        z_cam = 1.5
    px_per_m = float(0.5 * (K[0, 0] + K[1, 1])) / max(0.3, z_cam)
    radius_px = max(14, min(48, int(round(0.010 * px_per_m))))

    w_nat, h_nat = map(int, context['image_size'])
    per_corner = []
    for i in range(4):
        cx, cy = float(base_px[i][0]), float(base_px[i][1])
        cands = [(cx, cy)]
        px0, py0 = max(0, int(cx - radius_px)), max(0, int(cy - radius_px))
        px1, py1 = min(w_nat, int(cx + radius_px)), min(h_nat, int(cy + radius_px))
        if px1 > px0 + 8 and py1 > py0 + 8:
            patch_rgb = np.array(loaded_image.crop((px0, py0, px1, py1)).convert('RGB'))
            gray = cv2.cvtColor(patch_rgb, cv2.COLOR_RGB2GRAY)
            blur = cv2.GaussianBlur(gray, (5, 5), 0)
            ath = cv2.adaptiveThreshold(blur, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 15, 4)
            for src in (blur, ath):
                pts = cv2.goodFeaturesToTrack(src, maxCorners=8, qualityLevel=0.03, minDistance=4, blockSize=5)
                if pts is not None:
                    for p in pts.reshape(-1, 2):
                        nx, ny = px0 + float(p[0]), py0 + float(p[1])
                        if np.hypot(nx - cx, ny - cy) <= radius_px and all(
                            np.hypot(nx - ox, ny - oy) >= 3.0 for ox, oy in cands
                        ):
                            cands.append((nx, ny))
            cands = cands[:12]
        per_corner.append(cands)

    def to_norm(pts_xy):
        pts = np.asarray(pts_xy, float)
        yx = np.rint(((pts - [x0, y0]) / [w_win, h_win] * 1000)[:, ::-1]).astype(int)
        return np.clip(yx, 0, 1000).tolist()

    cur_xy = [c[0] for c in per_corner]
    best_res = raw_result

    def score(result):
        return (not result['success'], result['max_corner_error_mm'] > DEFAULT_CORNER_LIMIT_MM,
                result['max_corner_error_mm'] + result['leave_one_out_centre_spread_mm'])

    best_score = score(raw_result)
    for _ in range(2):
        improved = False
        for i in range(4):
            for cand in per_corner[i]:
                trial = list(cur_xy)
                trial[i] = cand
                try:
                    res = evaluator(context, to_norm(trial))
                except ValueError:
                    continue
                candidate_score = score(res)
                if candidate_score < best_score:
                    best_score = candidate_score
                    best_res = res
                    cur_xy = trial
                    improved = True
        if not improved:
            break

    info = dict(
        applied=best_res is not raw_result and best_res['success'],
        radius_px=radius_px,
        raw_max_corner_error_mm=float(raw_result['max_corner_error_mm']),
        best_snapped_max_corner_error_mm=float(best_res['max_corner_error_mm']),
    )
    if info['applied']:
        return to_norm(cur_xy), best_res, info
    return raw_corners, raw_result, info
