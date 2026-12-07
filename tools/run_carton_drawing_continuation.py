#!/usr/bin/env python3
"""Bind the currently held carton to the three-face drawing program."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
from pathlib import Path
import sys

from return_home_request import RUN_ID, recorded_carton
from carton_drawing_repeat import PROGRAM, repeat_candidate
from run_carton_program import (
    Progress, WORKSPACE, load_json, logged_command, n100, offline_tool, selected_runtime,
)
from run_return_home import observe, write

DRAWING_TASK = 'carton_drawing_continuation'
REFERENCE = WORKSPACE / 'setup/tasks/carton-drawing-1to1-20261201'
RECORDED_REFERENCE = REFERENCE / 'bound_e009a722'


def validate_request(options, mode='live'):
    if options is None:
        if mode == 'live':
            raise ValueError('Confirm the current carton grip and that both left grippers are empty.')
        return
    fields = {'held_carton_confirmed', 'left_grippers_empty'}
    allowed = fields | {'held_drawing_run'}
    if not isinstance(options, dict) or not options.keys() <= allowed:
        raise ValueError('Invalid drawing request options.')
    if mode == 'live' and any(options.get(key) is not True for key in fields):
        raise ValueError('Confirm the current carton grip and that both left grippers are empty.')
    if 'held_drawing_run' in options:
        selected = options['held_drawing_run']
        if not isinstance(selected, str) or not RUN_ID.fullmatch(selected):
            raise ValueError('Choose the latest completed drawing run.')


def latest_cell_run(runs):
    """A newer possible carton movement invalidates the old starting evidence."""
    latest = None
    conditional_motion = {PROGRAM, 'carton-corners-v1', 'carton-sync-grasp-v1'}
    cell_programs = {'carton-supported-v1', 'return-to-home-v1',
                     'multi-camera-calibration-capture-v1', *conditional_motion}
    for path in runs.glob('*/run.json'):
        if not RUN_ID.fullmatch(path.parent.name):
            continue
        try:
            run = load_json(path)
            if run['program'] not in cell_programs or run['mode'] not in ('live', 'setup'):
                continue
            if run['program'] in conditional_motion and not (path.parent / 'motion-may-have-run').exists():
                continue
            started = datetime.fromisoformat(run['started_at']).timestamp()
            if latest is None or started > latest[0]:
                latest = started, path.parent, run
        except (OSError, ValueError, TypeError, KeyError):
            continue
    return latest[1:] if latest else (None, {})


def current_grasp(runs):
    source, run = latest_cell_run(runs)
    if run.get('program') != 'carton-supported-v1':
        raise ValueError('Finish Supported carton grasp and keep holding the carton before continuing.')
    report = recorded_carton(source)
    result = load_json(source / 'progress.json').get('result') or {}
    if run['id'] != source.name or result.get('air_demo'):
        raise ValueError('The latest grasp already ran a follow-up or has inconsistent run evidence.')
    return source, report


def current_repeat(runs):
    directory, run = latest_cell_run(runs)
    if run.get('program') != PROGRAM:
        raise ValueError('The latest cell movement is not a completed drawing run.')
    source = runs / repeat_candidate(directory)
    return directory, source, recorded_carton(source)


def held_drawing_reference(runs):
    """Choose a completed reference for an explicit confirmation of the current grasp."""
    candidates = []
    for path in runs.glob('*/run.json'):
        if not RUN_ID.fullmatch(path.parent.name):
            continue
        try:
            run = load_json(path)
            if (run['id'] == path.parent.name and run['mode'] == 'live'
                    and run['program'] in (PROGRAM, 'carton-supported-v1')):
                candidates.append((datetime.fromisoformat(run['started_at']).timestamp(), path.parent, run['program']))
        except (OSError, ValueError, TypeError, KeyError):
            continue
    for _, directory, program in sorted(candidates, reverse=True):
        try:
            repeat = directory if program == PROGRAM else None
            source = runs / repeat_candidate(repeat) if repeat else directory
            return repeat, source, recorded_carton(source)
        except (OSError, ValueError, TypeError, KeyError):
            continue
    raise ValueError('A completed Supported carton grasp is needed as a drawing reference.')


def demo_grasp(runs):
    proof = load_json(RECORDED_REFERENCE / 'hardware_0p1/proof.json')
    source = runs / proof['bound_held_run']['run_id']
    return source, recorded_carton(source)


def catalog(runs, live):
    try:
        repeat, source, _ = held_drawing_reference(runs)
        blocker = None
    except (OSError, ValueError, TypeError, KeyError) as error:
        repeat = source = None
        blocker = str(error)
    try:
        demo_grasp(runs)
        demo = True
    except (OSError, ValueError, TypeError, KeyError):
        demo = False
    return dict(id=PROGRAM, kind='carton_drawing_continuation', title='Turn and draw held carton',
                description='Confirm the current carton grip, turn the carton and follow the checked three-face drawing sequence.',
                object='Held avocado carton', arms=['Right front', 'Right rear', 'Left rear'],
                demo_available=demo, plan_available=bool(live),
                live_available=bool(live),
                live_blocker=(blocker if live else 'Open the N100-enabled UWA Robot Power Library.'),
                grasp_run=source.name if source else None,
                held_drawing_run=repeat.name if repeat else None,
                stages=[
                    dict(id='snapshot', title='Read the held carton start', description='Read all four arm positions and bind the confirmed carton grip.'),
                    dict(id='planning', title='Find the entry point', description='Try the saved standoff before the first stroke. Check the approach and the full remaining path, or plan it with the current grip.'),
                    dict(id='force_check', title='Compare the held force', description='Compare finite static samples at the same pose. A change greater than 10 N on either right arm is highlighted in Motion Review.'),
                    dict(id='drawing_review', title='Review the dry run', description='Inspect the carton photo and the complete path in UWA Robot Power.'),
                    dict(id='drawing', title='Turn, trace and hold', description='Left rear traces the circles and house with an empty gripper. Both right arms return the carton upright and keep holding.'),
                ])


def references(runs):
    from published_motion import preferred_drawing_reference

    recent = sorted(runs.glob('*/drawing/hardware_0p1/proof.json'),
                    key=lambda p: p.stat().st_mtime, reverse=True)[:3]
    published = preferred_drawing_reference()
    return [*([published[0]] if published else []), *(p.parents[1] for p in recent), RECORDED_REFERENCE, REFERENCE]


def drawing_status(out):
    raw = logged_command(n100('exec bash "$PWD/review.sh" status --task "$1" --json', DRAWING_TASK),
                         out / 'drawing-settings.log', 15, separate_stdout=True)
    return json.loads(raw)


def run(args, progress):
    out = progress.output
    progress.update('snapshot', 'Binding the held-carton start to a completed reference.')
    repeat = None
    if args.mode == 'demo':
        source, report = demo_grasp(args.runs)
    else:
        if selected_runtime() is None:
            raise ValueError('Open the Library from the active N100 minimal Robot Power instance.')
        options = load_json(args.request) if args.request else {}
        validate_request(options, mode=args.mode)
        repeat, source, report = held_drawing_reference(args.runs)
        if 'held_drawing_run' in options and (repeat is None or repeat.name != options['held_drawing_run']):
            raise ValueError('The drawing reference changed. Refresh the Library and confirm the current grip again.')
    planner_args = ['--bind-held-run', source, '--keep-holding', '--output', out / 'drawing']
    if repeat:
        planner_args += ['--repeat-from', repeat]
    if args.mode != 'demo':
        with ThreadPoolExecutor(max_workers=2) as pool:
            obs_future = pool.submit(observe, out)
            status_future = pool.submit(drawing_status, out)
            snapshot, _ = obs_future.result()
            status = status_future.result()
        write(out / 'n100-snapshot.json', snapshot)
        planner_args += ['--snapshot-file', out / 'n100-snapshot.json',
                         '--speed-percent', status['settings']['speed_percent']]
    if repeat is None:
        for reference in references(args.runs):
            planner_args += ['--reuse-from', reference]
    bound_start = f'drawing endpoint {repeat.name[:8]}' if repeat else f'grasp {source.name[:8]}'
    progress.update('planning', f'Checking the drawing sequence from {bound_start}.')
    if args.mode == 'live':
        import carton_drawing_force
        import stage_carton_drawing_continuation

        with ThreadPoolExecutor(max_workers=3) as pool:
            plan_future = pool.submit(
                logged_command, offline_tool('plan_carton_drawing_1to1.py', *planner_args),
                out / 'drawing-plan.log', 1500,
            )
            force_future = (pool.submit(carton_drawing_force.check_static_force, out, source, report, snapshot)
                            if repeat is None else None)
            photo_future = (
                pool.submit(stage_carton_drawing_continuation.capture_review_photo, out, source)
                if (source / 'camera-session.json').is_file() else None
            )
            try:
                plan_future.result()
            finally:
                # Drain background hardware/camera tasks cleanly before propagating any error.
                for fut in (photo_future, force_future):
                    if fut is not None:
                        try:
                            fut.result()
                        except Exception:
                            pass
            if force_future is None:
                force_result = dict(comparable=False, threshold_n=carton_drawing_force.FORCE_DEVIATION_N,
                                    exceeded=[], reason='The completed lift has a different held pose.')
                write(out / 'static-force-comparison.json', force_result)
            else:
                force_result = force_future.result()
            photo_capture = photo_future.result() if photo_future is not None else None
    else:
        logged_command(offline_tool('plan_carton_drawing_1to1.py', *planner_args), out / 'drawing-plan.log', 1500)

    proof = load_json(out / 'drawing/hardware_0p1/proof.json')
    result = dict(grasp_run=source.name, **proof['continuation'], phases=len(proof['phases']),
                  duration_s=proof['total_duration_s'], min_neighbor_gap_mm=1000 * proof['minimum_neighbor_gap_m'],
                  artifacts=dict(drawing_preview='drawing/viewer.html', drawing_proof='drawing/hardware_0p1/proof.json'))
    if repeat:
        result['held_drawing_run'] = repeat.name
    if 'speed_percent' in proof:
        result['speed_percent'] = proof['speed_percent']
    summary = {
        'retimed': 'Checked the saved drawing geometry with new timing at the selected task speed.',
        'reused': f"Reused {result.get('reused_phases', 0)} checked phases from the first drawing standoff.",
        'adapted': 'Preserved the saved carton and drawing path with new controller curves for the held grip.',
        'replanned': 'Replanned the full drawing sequence for the held grip.',
        'optimized': 'Selected a faster checked drawing route using the pen operation profile.',
    }[result['kind']]
    if (proof.get('bound_held_run') or {}).get('repeat_start') == 'measured' and result['kind'] == 'reused':
        summary = (f"Checked the approach from the current arm positions and reused "
                   f"{result['reused_phases']} drawing phases.")
    operation_planning = proof.get('operation_planning')
    if operation_planning is not None:
        result['operation_planning'] = operation_planning
    if args.mode != 'live':
        return result, summary

    progress.update('force_check', 'Comparing the static force at the same held pose.', result=result)
    result['force_comparison'] = force_result

    stage_kwargs = {'pre_captured': photo_capture} if photo_capture is not None else {}
    execution = stage_carton_drawing_continuation.stage_and_run(progress, result, source, status, **stage_kwargs)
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
