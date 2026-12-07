#!/usr/bin/env python3
"""Supported static carton gripper phases over the shared ROS API."""
import argparse
import json
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'uwa_cell_tasks'))
from uwa_cell_tasks.minimal_gripper_phase import run


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('phase', choices=['prepare', 'close', 'release'])
    ap.add_argument('--state', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--execute', action='store_true')
    ap.add_argument('--visual-confirmed', action='store_true')
    ap.add_argument('--start-ros-programs', action='store_true')
    ap.add_argument('--review-id')
    ap.add_argument('--review-image-sha256')
    ap.add_argument('--current-planned-start', action='store_true')
    args = ap.parse_args()
    state_bytes = args.state.read_bytes()
    state = json.loads(state_bytes)
    wanted = 'AT_HIGH_PREGRASP_HELD_NO_CONTACT' if args.phase == 'prepare' else 'BOTH_OPEN_AT_WALL_HELD_NO_CLOSE'
    if args.current_planned_start:
        if not (args.execute and args.phase == 'prepare'
                and state.get('artifact_type') == 'offline_hardware_pregrasp_evidence'
                and state.get('status') == 'GEOMETRIC_PATH_FOUND' and state.get('saved_start_valid')
                and state.get('open_right_grippers_required')):
            raise ValueError('Reviewed open-jaw high-approach evidence required for current-start preparation')
    elif not state.get('success') or state.get('phase') != wanted:
        raise ValueError('Confirmed ' + wanted + ' result required')
    return run(args, state_bytes, state)


if __name__ == '__main__':
    raise SystemExit(main())
