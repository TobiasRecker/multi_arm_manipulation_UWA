#!/usr/bin/env python3
"""Continue a completed Supported carton grasp into the three-face drawing program."""

import argparse
from datetime import datetime
from pathlib import Path
import sys

from return_home_request import RUN_ID, recorded_carton
from run_carton_program import (
    Progress, WORKSPACE, load_json, logged_command, offline_tool, selected_runtime,
)
from run_return_home import observe, write

PROGRAM = 'carton-turn-draw-v1'
REFERENCE = WORKSPACE / 'setup/tasks/carton-drawing-1to1-20261201'
RECORDED_REFERENCE = REFERENCE / 'bound_e009a722'


def validate_request(options):
    fields = {'held_carton_confirmed', 'left_grippers_empty'}
    if (not isinstance(options, dict) or options.keys() != fields
            or any(value is not True for value in options.values())):
        raise ValueError('Confirm that the grasp has been maintained and that both left grippers are empty.')


def current_grasp(runs):
    """A newer possible carton movement invalidates the old starting evidence."""
    latest = None
    cell_programs = {'carton-supported-v1', 'return-to-home-v1',
                     'multi-camera-calibration-capture-v1', PROGRAM}
    for path in runs.glob('*/run.json'):
        if not RUN_ID.fullmatch(path.parent.name):
            continue
        try:
            run = load_json(path)
            if run['program'] not in cell_programs or run['mode'] not in ('live', 'setup'):
                continue
            if run['program'] == PROGRAM and not (path.parent / 'motion-may-have-run').exists():
                continue
            started = datetime.fromisoformat(run['started_at']).timestamp()
            if latest is None or started > latest[0]:
                latest = started, path.parent, run
        except (OSError, ValueError, TypeError, KeyError):
            continue
    if latest is None or latest[2]['program'] != 'carton-supported-v1':
        raise ValueError('Finish Supported carton grasp and keep holding the carton before continuing.')
    source = latest[1]
    report = recorded_carton(source)
    result = load_json(source / 'progress.json').get('result') or {}
    if latest[2]['id'] != source.name or result.get('air_demo'):
        raise ValueError('The latest grasp already ran a follow-up or has inconsistent run evidence.')
    return source, report


def demo_grasp(runs):
    proof = load_json(RECORDED_REFERENCE / 'hardware_0p1/proof.json')
    source = runs / proof['bound_held_run']['run_id']
    return source, recorded_carton(source)


def catalog(runs, live):
    try:
        source, _ = current_grasp(runs)
        blocker = None
    except (OSError, ValueError, TypeError, KeyError) as error:
        source = None
        blocker = str(error)
    try:
        demo_grasp(runs)
        demo = True
    except (OSError, ValueError, TypeError, KeyError):
        demo = False
    return dict(id=PROGRAM, kind='carton_drawing_continuation', title='Turn and draw held carton',
                description='Continue a completed Supported carton grasp, turn the carton and follow the checked three-face drawing sequence.',
                object='Held avocado carton', arms=['Right front', 'Right rear', 'Left rear'],
                demo_available=demo, plan_available=bool(live and source),
                live_available=bool(live and source),
                live_blocker=(blocker if live else 'Open the N100-enabled UWA Robot Power Library.'),
                grasp_run=source.name if source else None,
                stages=[
                    dict(id='snapshot', title='Read the held carton start', description='Match the current right-arm joints to the latest completed grasp and read all four arm positions.'),
                    dict(id='planning', title='Find the entry point', description='Try the saved standoff before the first stroke. Check the approach and the full remaining path, or plan it with the current grip.'),
                    dict(id='force_check', title='Compare the held force', description='Compare finite static samples at the same pose. A change greater than 10 N on either right arm needs inspection.'),
                    dict(id='drawing_review', title='Review the dry run', description='Inspect the carton photo and the complete path in UWA Robot Power.'),
                    dict(id='drawing', title='Turn, trace and hold', description='Left rear traces the circles and house with an empty gripper. Both right arms return the carton upright and keep holding.'),
                ])


def references(runs):
    recent = sorted(runs.glob('*/drawing/hardware_0p1/proof.json'),
                    key=lambda p: p.stat().st_mtime, reverse=True)[:3]
    return [*(p.parents[1] for p in recent), RECORDED_REFERENCE, REFERENCE]


def run(args, progress):
    out = progress.output
    progress.update('snapshot', 'Binding the completed two-arm carton lift.')
    source, report = demo_grasp(args.runs) if args.mode == 'demo' else current_grasp(args.runs)
    planner_args = ['--bind-held-run', source, '--keep-holding', '--output', out / 'drawing']
    if args.mode != 'demo':
        if selected_runtime() is None:
            raise ValueError('Open the Library from the active N100 minimal Robot Power instance.')
        validate_request(load_json(args.request) if args.request else None)
        snapshot, status = observe(out)
        write(out / 'n100-snapshot.json', snapshot)
        planner_args += ['--snapshot-file', out / 'n100-snapshot.json']
        if args.mode == 'live' and not status['area_released']:
            raise ValueError('Release the work area before requesting the drawing dry run.')
    for reference in references(args.runs):
        planner_args += ['--reuse-from', reference]
    progress.update('planning', f'Checking the drawing sequence from grasp {source.name[:8]}.')
    logged_command(offline_tool('plan_carton_drawing_1to1.py', *planner_args), out / 'drawing-plan.log', 1500)
    proof = load_json(out / 'drawing/hardware_0p1/proof.json')
    result = dict(grasp_run=source.name, **proof['continuation'], phases=len(proof['phases']),
                  duration_s=proof['total_duration_s'], min_neighbor_gap_mm=1000 * proof['minimum_neighbor_gap_m'],
                  artifacts=dict(drawing_preview='drawing/viewer.html', drawing_proof='drawing/hardware_0p1/proof.json'))
    summary = {
        'reused': f"Reused {result.get('reused_phases', 0)} checked phases from the first drawing standoff.",
        'adapted': 'Preserved the saved carton and drawing path with new controller curves for the held grip.',
        'replanned': 'Replanned the full drawing sequence for the held grip.',
    }[result['kind']]
    if args.mode != 'live':
        return result, summary
    from carton_drawing_force import check_static_force
    from stage_carton_drawing_continuation import stage_and_run

    progress.update('force_check', 'Comparing the static force at the same held pose.', result=result)
    force = check_static_force(out, source, report, snapshot)
    if force['exceeded']:
        detail = ', '.join(f"{arm}: {force['arms'][arm]['deviation_n']:+.2f} N" for arm in force['exceeded'])
        raise ValueError(f"Static force changed by more than {force['threshold_n']:g} N. Inspect the held carton before requesting Motion Review. {detail}")
    result['force_comparison'] = force

    execution = stage_and_run(progress, result, source, status)
    return dict(result, execution=execution), 'Dry run completed. Both right arms keep holding the carton upright.'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('demo', 'plan', 'live'), required=True)
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--request', type=Path)
    args = parser.parse_args()
    progress = Progress(args.output.resolve())
    try:
        result, message = run(args, progress)
    except (ValueError, KeyError, OSError, RuntimeError, TypeError, KeyboardInterrupt) as error:
        message = str(error) or 'Drawing continuation interrupted.'
        progress.update('failed', message, error=message)
        return 1
    progress.update('done', message, result=result)
    return 0


if __name__ == '__main__':
    sys.exit(main())
