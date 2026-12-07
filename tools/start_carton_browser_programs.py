#!/usr/bin/env python3
"""Start only the required External Control programs."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from uwa_cell_motion.hardware_state import require_domain
from uwa_cell_tasks.minimal_reviewed_execution import start_programs


REPO = Path(__file__).resolve().parents[1]
ARMS = ('right_front', 'right_rear')


def programs_needing_play(output):
    command = [sys.executable, str(REPO / 'scripts/ur_bringup.py'), '--status', '--json']
    for arm in ARMS:
        command.extend(['--arm', arm])
    result = subprocess.run(command, capture_output=True, text=True, timeout=12)
    (output / 'program-readiness.json').write_text(result.stdout)
    readiness = json.loads(result.stdout)
    arms = readiness.get('arms', {})
    if result.returncode not in (0, 1) or set(arms) != set(ARMS):
        raise ValueError(readiness.get('error') or 'Incomplete External Control status.')
    needs_play = []
    for arm in ARMS:
        status = arms[arm]
        if status['code'] == 'ready':
            continue
        if status['code'] == 'needs_preparation' and status.get('next_step') == 'play':
            needs_play.append(arm)
        else:
            raise ValueError(f"{arm}: {status['message']}")
    return needs_play


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--scene-session', required=False, default='')
    args = parser.parse_args()
    require_domain('hardware')
    arms = programs_needing_play(args.output)
    evidence = {'requested_arms': arms, 'protection_backend': 'minimal'}

    def save():
        (args.output / 'browser-play.json').write_text(json.dumps(evidence, indent=2) + '\n')

    save()
    try:
        evidence['program_start'] = start_programs(None, args.output, arms, scene=args.scene_session)
    finally:
        save()
    print('Requested External Control programs prepared.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        raise SystemExit(str(error)) from error
