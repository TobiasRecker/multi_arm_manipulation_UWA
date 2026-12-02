"""Offline image evidence for a projected carton rim.

The score is a screening experiment. It has no authority over live
registration, the second-view decision or motion approval.
"""
import argparse
import json
from pathlib import Path
from statistics import median
import time

import cv2
import numpy as np


def _score_side(edges, dx, dy, start, end, band):
    tangent = (end - start) / np.linalg.norm(end - start)
    normal = np.array([-tangent[1], tangent[0]])
    fractions = np.linspace(.10, .90, num=96, dtype=np.float32)
    baseline = start + fractions[:, None] * (end - start)
    offsets = np.arange(-band - 2, band + 3)
    samples = np.rint(baseline + offsets[:, None, None] * normal).astype(int)
    x, y = samples.transpose(2, 0, 1)
    height, width = edges.shape
    valid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
    x, y = x.clip(0, width - 1), y.clip(0, height - 1)
    gx, gy = dx[y, x], dy[y, x]
    gradient = np.hypot(gx, gy)
    along_normal = np.abs(gx * normal[0] + gy * normal[1])
    aligned = valid & edges[y, x] & (gradient >= 35) & (along_normal >= .90 * gradient)
    # Allow two pixels of thickness/curvature around a common signed offset.
    support = np.lib.stride_tricks.sliding_window_view(aligned, 5, axis=0).any(axis=-1)
    fractions_by_quarter = support.reshape(len(support), 4, -1).mean(axis=-1)
    total = support.mean(axis=-1)
    coverage = (fractions_by_quarter >= .25).sum(axis=-1)
    ranking = total + .075 * coverage - .002 * np.abs(offsets[2:-2])
    best = int(ranking.argmax())
    return {
        'coverage': round(float(total[best]), 3),
        'quarters': int(coverage[best]),
        'offset_px': int(offsets[best + 2]),
        'supported': bool(total[best] >= .46 and coverage[best] >= 3),
    }


def score_rim(image, rim_pixels):
    """Score clockwise or counterclockwise projected upper-rim corners in BGR."""
    rim = np.asarray(rim_pixels, dtype=float)
    if rim.shape != (4, 2) or not np.isfinite(rim).all():
        raise ValueError('Four finite upper-rim pixels are required.')
    if image is None or image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError('An eight-bit BGR image is required.')
    height, width = image.shape[:2]
    if np.any(rim < 0) or np.any(rim >= [width, height]):
        return dict(status='uncertain', reason='Clipped upper rim.', sides=[])
    sides = np.roll(rim, -1, axis=0) - rim
    shortest = float(np.linalg.norm(sides, axis=1).min())
    if shortest < 50 or not cv2.isContourConvex(rim.astype(np.float32)):
        return dict(status='uncertain', reason='Projected rim too small or degenerate.', sides=[])

    pad = max(12, int(np.ceil(.09 * shortest)))
    x0, y0 = np.maximum(0, np.floor(rim.min(axis=0) - pad).astype(int))
    x1, y1 = np.minimum([width, height], np.ceil(rim.max(axis=0) + pad).astype(int))
    crop = image[y0:y1, x0:x1]
    scale = min(1., 1000 / max(crop.shape[:2]))
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    if scale < 1:
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    edges = cv2.Canny(gray, 30, 90, L2gradient=True) != 0
    dx = cv2.Sobel(gray, cv2.CV_32F, 1, 0)
    dy = cv2.Sobel(gray, cv2.CV_32F, 0, 1)
    rim = (rim - [x0, y0]) * scale
    band = int(np.clip(.055 * shortest * scale, 6, 30))
    results = [_score_side(edges, dx, dy, start, end, band)
               for start, end in zip(rim, np.roll(rim, -1, axis=0), strict=True)]
    confirmed = sum(side['supported'] for side in results) >= 3
    return dict(status='confirmed' if confirmed else 'uncertain',
                sides=results, roi=[int(x0), int(y0), int(x1), int(y1)], scale=scale, band_px=band)


def _controls(image, rim):
    x_span, y_span = np.ptp(rim, axis=0) * .12
    shifts = {'right': (x_span, 0), 'left': (-x_span, 0),
              'down': (0, y_span), 'up': (0, -y_span)}
    results = {f'projection_shift_{name}': score_rim(image, rim + shift)['status']
               for name, shift in shifts.items()}
    occluded = image.copy()
    centre = rim.mean(axis=0)
    polygon = np.rint(centre + 1.12 * (rim - centre)).astype(np.int32)
    cv2.fillConvexPoly(occluded, polygon, (100, 100, 100))
    results['opaque_carton_polygon'] = score_rim(occluded, rim)['status']
    return results


def replay(run, repeats):
    from carton_camera_session import read_json, sha256, timestamp
    from carton_multiview import carton_dimensions, second_view_projection

    manifest = read_json(run / 'multiview-input.json')
    decision = read_json(run / 'multiview' / 'decision.json')
    verification = decision.get('verification')
    if not verification or verification.get('status') != 'confirmed':
        raise ValueError('Expected an archived cloud-confirmed second view.')
    primary = decision['primary_camera']
    secondary, = (name for name in manifest['views'] if name != primary)
    view = manifest['views'][secondary]
    binding = read_json(run / 'multiview' / 'object-pose.json')
    for key in ('image', 'metadata', 'intrinsics', 'session'):
        artifact = Path(view[key]).resolve()
        if sha256(artifact) != binding['source_inputs'].get(str(artifact)):
            raise ValueError(f'The archived {key} differs from the recorded second-view input.')
    photo = read_json(Path(view['metadata']))
    now = timestamp(photo['started_at'])
    description = Path(manifest['description']).read_text()
    decode_s, projection_s, score_s = [], [], []
    for _ in range(repeats):
        start = time.perf_counter()
        _, optics, pixels = second_view_projection(
            view, binding['T_world_object_candidate'], description,
            dimensions=carton_dimensions(binding), now=now)
        projection_s.append(time.perf_counter() - start)
        if pixels is None:
            raise ValueError('The archived carton projects behind the verifying camera.')
        # The renderer enumerates x inside y, first base and then top corners.
        rim = pixels[[4, 5, 7, 6]]
        start = time.perf_counter()
        image = cv2.imread(view['image'])
        decode_s.append(time.perf_counter() - start)
        if image is None or list(image.shape[1::-1]) != optics['image_size']:
            raise ValueError('Could not decode the archived image at calibrated native resolution.')
        start = time.perf_counter()
        result = score_rim(image, rim)
        score_s.append(time.perf_counter() - start)
    return dict(run=str(run), second_camera=secondary, historical_status=verification['status'],
                result=result, controls=_controls(image, rim),
                median_s=dict(projection=median(projection_s), decode=median(decode_s), score=median(score_s)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', metavar='ARCHIVED_RUN', type=Path, nargs='+',
                        help='Recorded run directory with multiview-input.json and multiview/decision.json')
    parser.add_argument('--repeats', type=int, default=3, help='Repetitions per measurement for the median')
    args = parser.parse_args()
    if not 1 <= args.repeats <= 20:
        parser.error('--repeats must be between 1 and 20')
    cv2.setNumThreads(1)
    results = []
    for run in args.runs:
        try:
            results.append(replay(run, args.repeats))
        except (OSError, ValueError, KeyError, TypeError) as error:
            results.append(dict(run=str(run), skipped=str(error)))
    print(json.dumps(dict(mode='offline_shadow', results=results), indent=2, allow_nan=False))
    return 0 if any('result' in result for result in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
