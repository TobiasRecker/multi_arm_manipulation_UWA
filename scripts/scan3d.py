#!/usr/bin/env python3
"""CLI for 3D reconstruction of Object Scan sessions or digitization_job folders."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
SCAN3D = HERE.parents[0] / 'tools/scan3d'
sys.path.insert(0, str(SCAN3D))

from pipeline import run_digitization_job_reconstruction, run_scan_session_reconstruction  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument('--scan-session', type=Path, help='Path to Object Scan session folder (contains session.json)')
    src.add_argument('--job', type=Path, help='Path to digitization_job folder (contains job.json)')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('auto_cuboid', 'dense_mesh', 'high_precision_1mm'), default='dense_mesh')
    parser.add_argument('--backend', choices=('titanpc', 'local'), default='titanpc')
    parser.add_argument('--two-pose', action='store_true')
    args = parser.parse_args()
    ws = HERE.parents[2]
    if args.scan_session:
        data = json.loads((args.scan_session / 'session.json').read_text(encoding='utf-8'))
        res = run_scan_session_reconstruction(
            args.scan_session, data, args.output,
            mode=args.mode, backend=args.backend, two_pose=args.two_pose, workspace=ws,
        )
    else:
        res = run_digitization_job_reconstruction(
            args.job, args.output,
            mode=args.mode, backend=args.backend, two_pose=args.two_pose, workspace=ws,
        )
    print(json.dumps(res['summary'], indent=2))


if __name__ == '__main__':
    main()
