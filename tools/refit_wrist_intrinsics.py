#!/usr/bin/env python3
"""Offline wrist-camera intrinsics refit (Brown5 vs Brown4 k3=0 vs Radial2).

Preserves the exact original fit/validation split and original intrinsics.json.
"""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def radial_turns(distortion):
    k1, k2, _, _, k3 = distortion
    roots = np.polynomial.polynomial.polyroots([1.0, 3.0 * k1, 5.0 * k2, 7.0 * k3])
    return sorted(float(np.sqrt(z.real)) for z in roots if abs(z.imag) < 1e-9 and z.real > 0)


def check_monotonicity(distortion, max_r=0.70):
    k1, k2, _, _, k3 = distortion
    r = np.linspace(0.0, max_r, 701)
    deriv = 1.0 + 3.0 * k1 * r**2 + 5.0 * k2 * r**4 + 7.0 * k3 * r**6
    turns = radial_turns(distortion)
    monotone = bool(np.all(deriv > 0.0)) and not any(t <= max_r for t in turns)
    return dict(
        monotone_up_to_r=max_r,
        is_monotone=monotone,
        min_radial_derivative=float(np.min(deriv)),
        zero_derivative_radii=turns,
    )


def evaluate_model(label, flags, fit_records, val_records, image_size):
    obj_fit = [np.asarray(r['object_points'], dtype=np.float32) for r in fit_records]
    img_fit = [np.asarray(r['image_points'], dtype=np.float32) for r in fit_records]
    fit_rms, K, D, _, _ = cv2.calibrateCamera(obj_fit, img_fit, tuple(image_size), None, None, flags=flags)
    D_list = D.ravel().astype(float).tolist()[:5]

    val_rms = []
    for rec in val_records:
        obj = np.asarray(rec['object_points'], dtype=np.float64)
        img = np.asarray(rec['image_points'], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise RuntimeError(f'solvePnP failed on validation view {rec.get("sample_id")}')
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
        err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        val_rms.append(float(np.sqrt(np.mean(err**2))))

    mono = check_monotonicity(D_list, max_r=0.70)
    return dict(
        label=label,
        flags=int(flags),
        fit_count=len(fit_records),
        validation_count=len(val_records),
        fit_rms_px=float(fit_rms),
        validation_rms_px=val_rms,
        validation_median_px=float(np.median(val_rms)),
        validation_max_px=float(np.max(val_rms)),
        camera_matrix=K.tolist(),
        distortion=D_list,
        monotonicity=mono,
    )


def refit_directory(cal_dir):
    cal_dir = Path(cal_dir).resolve()
    orig_path = cal_dir / 'intrinsics.json'
    orig = json.loads(orig_path.read_text(encoding='utf-8'))
    records_dir = cal_dir / 'records'
    records = [json.loads(p.read_text(encoding='utf-8')) for p in sorted(records_dir.glob('sample_*.json'))]
    fit_records = [r for r in records if r.get('accepted', True) and r.get('role') == 'fit']
    val_records = [r for r in records if r.get('accepted', True) and r.get('role') == 'validation']
    if not fit_records or not val_records:
        raise ValueError(f'Missing fit ({len(fit_records)}) or validation ({len(val_records)}) records in {records_dir}')
    image_size = orig['image_size']
    focus = orig['focus']

    variants = [
        ('brown5', 0),
        ('brown4_k3_zero', cv2.CALIB_FIX_K3),
        ('radial2', cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST),
    ]
    results = {name: evaluate_model(name, flags, fit_records, val_records, image_size) for name, flags in variants}
    orig_mono = check_monotonicity(orig['distortion'], max_r=0.70)

    monotone_candidates = [
        r for name in ('brown4_k3_zero', 'radial2')
        if (r := results[name])['monotonicity']['is_monotone']
        and r['validation_median_px'] <= 0.50
        and r['validation_max_px'] <= 0.75
    ]
    selected = monotone_candidates[0] if monotone_candidates else None

    comparison = dict(
        schema_version=1,
        calibration_dir=str(cal_dir),
        original_intrinsics_sha256=sha256(orig_path),
        original_monotonicity=orig_mono,
        models=results,
        selected_model=selected['label'] if selected else None,
        activation_criteria=dict(validation_median_max_px=0.50, validation_max_px=0.75, monotone_up_to_r=0.70),
    )
    (cal_dir / 'refit_comparison.json').write_text(json.dumps(comparison, indent=2) + '\n', encoding='utf-8')

    if selected is not None:
        out_intrinsics = dict(
            schema_version=1,
            passed=True,
            camera_matrix=selected['camera_matrix'],
            distortion=selected['distortion'],
            image_size=image_size,
            focus=focus,
            focusAuto=False,
            fit_count=selected['fit_count'],
            validation_count=selected['validation_count'],
            fit_rms_px=selected['fit_rms_px'],
            validation_rms_px=selected['validation_rms_px'],
            validation_median_px=selected['validation_median_px'],
            validation_max_px=selected['validation_max_px'],
            model_variant=selected['label'],
            monotonicity=selected['monotonicity'],
            derived_from_records=str(records_dir),
            original_intrinsics_sha256=sha256(orig_path),
            source=f"offline {selected['label']} refit on real ChArUco corners (no nominal K/D)",
        )
        (cal_dir / 'intrinsics_k3_zero.json').write_text(json.dumps(out_intrinsics, indent=2) + '\n', encoding='utf-8')
    return comparison


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration-dir', type=Path,
                        default=Path('setup/calibration/hardware_handeye/left_front_hd_20261112'))
    args = parser.parse_args()
    comp = refit_directory(args.calibration_dir)
    summary = {
        k: dict(
            fit_rms_px=round(v['fit_rms_px'], 4),
            val_median_px=round(v['validation_median_px'], 4),
            val_max_px=round(v['validation_max_px'], 4),
            is_monotone=v['monotonicity']['is_monotone'],
            min_deriv=round(v['monotonicity']['min_radial_derivative'], 4),
            turns=v['monotonicity']['zero_derivative_radii'],
        )
        for k, v in comp['models'].items()
    }
    print(json.dumps(dict(selected=comp['selected_model'], original_mono=comp['original_monotonicity'], models=summary), indent=2))


if __name__ == '__main__':
    main()
