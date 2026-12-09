#!/usr/bin/env python3
"""Plan eight held-carton corners or review real contact on the facing side."""

import argparse
import math
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess

from run_carton_drawing_continuation import held_drawing_reference, validate_request as validate_held_request
from run_carton_program import (
    CELL, REPO, WORKSPACE, Progress, load_json, logged_command, n100, offline_tool,
    selected_runtime, upload,
)
from run_return_home import observe, sha, write
from run_probe import stage_and_run as stage_continuous_probe
from stage_carton_drawing_continuation import capture_review_photo, write_display_manifest

PROGRAM = 'carton-corners-v1'
TASK = 'carton_corner_contact'
TITLE = 'Touch eight corners of held carton'
REFERENCE = WORKSPACE / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
TOOL_PROFILE = WORKSPACE / 'setup/skill_library/carton-closed-gripper-contact.json'


def validate_request(options, mode='plan'):
    closed = 'worker_gripper_closed'
    if mode == 'live' or (isinstance(options, dict) and closed in options):
        if mode == 'live' and (not isinstance(options, dict) or options.get(closed) is not True):
            raise ValueError('Close the empty left-rear gripper for the real contact.')
    if isinstance(options, dict) and 'facing_shift_mm' in options:
        shift = options['facing_shift_mm']
        if mode != 'live' or type(shift) not in (int, float) or not 0 <= shift <= 100:
            raise ValueError('A live facing-side test accepts a rearward carton shift of 0 to 100 mm.')
    if isinstance(options, dict) and 'all_sides' in options:
        if mode != 'live' or type(options['all_sides']) is not bool or 'facing_shift_mm' not in options:
            raise ValueError('Choose a live facing presentation for the continuous eight-corner route.')
    if isinstance(options, dict) and 'withdrawal_speed_mm_s' in options:
        speed = options['withdrawal_speed_mm_s']
        if 'facing_shift_mm' not in options or type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0.:
            raise ValueError('Choose a finite positive withdrawal speed for continuous corner probing.')
    held = ({key: value for key, value in options.items()
             if key not in (closed, 'facing_shift_mm', 'all_sides', 'withdrawal_speed_mm_s')}
            if isinstance(options, dict) else options)
    validate_held_request(held, mode=mode)


def catalog(runs, live):
    source = repeat = None
    plan_blocker = None
    if live:
        try:
            repeat, source, _ = held_drawing_reference(runs)
        except (OSError, ValueError, KeyError, TypeError) as error:
            plan_blocker = str(error)
    else:
        plan_blocker = 'Open the N100-enabled UWA Robot Power Library.'
    live_blocker = plan_blocker
    return dict(id=PROGRAM, kind=TASK, title=TITLE, object='Held avocado carton',
                arms=['Right front', 'Right rear', 'Left rear'],
                description='Plan the carton corners or review one, four, or eight real contacts.',
                plan_available=bool(live), live_available=not live_blocker,
                plan_blocker=plan_blocker, live_blocker=live_blocker,
                contact_geometry='measured' if TOOL_PROFILE.is_file() else 'nominal',
                demo_available=(REFERENCE / 'hardware_0p1/proof.json').is_file(),
                grasp_run=source.name if source else None, held_drawing_run=repeat.name if repeat else None,
                stages=[
                    dict(id='snapshot', title='Bind the held carton', description='Match the confirmed grip and four arm positions.'),
                    dict(id='planning', title='Plan the corner paths', description='Check the transfers, bounded contact paths and retreats.'),
                    dict(id='contact_review', title='Review the contact paths', description='Inspect the current carton photo and the checked search and retreat paths.'),
                    dict(id='contact', title='Probe the selected corners', description='Left rear checks force after each step while both right arms hold.'),
                ])


def task_status(out, task=TASK):
    raw = logged_command(n100('exec bash "$PWD/review.sh" status --task "$1" --json', task),
                         out / 'corner-settings.log', 15, separate_stdout=True)
    return json.loads(raw)


def recent_corner_seed(runs, model_identity):
    results = sorted(runs.glob('*/execution/result.json'), key=lambda path: path.stat().st_mtime, reverse=True)
    for result in results:
        plan = result.parents[1] / 'corners/plan.json'
        if not plan.is_file():
            continue
        try:
            candidate = load_json(plan)
            if (candidate.get('qualified') is True and candidate.get('model_identity') == model_identity
                    and load_json(result).get('success') is True):
                return plan
        except (OSError, ValueError, TypeError):
            continue
    return None


def stage_and_run(progress, result, source, status, plan_path):
    out = progress.output
    stage = out / 'execution'
    stage.mkdir()
    remote = f'setup/tasks/carton-corners/{out.name}'
    progress.update('contact_review', 'Capturing the held carton for Motion Review.', result=result)
    capture = capture_review_photo(out, source, display_dir=stage)
    photo, metadata = capture['photo'], capture['metadata']
    plan_hash = sha(plan_path)
    files = []
    if capture.get('display') is not None:
        files = [capture['display'], write_display_manifest(
            photo, metadata, capture['display'], capture['display_sha256'], plan_hash, stage,
        )]
    logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote),
                   stage / 'mkdir.log', 20)
    # Stage the task with the same existing review and motion helpers used by the
    # drawing trial. The isolated task bundle does not replace the active runtime.
    helpers = stage / 'helpers'
    helpers.mkdir()
    for relative, name in (
        ('tools/execute_carton_corner_contact.py', 'execute_carton_corner_contact.py'),
        ('tools/carton_drawing_limits.py', 'carton_drawing_limits.py'),
        ('tools/execute_return_home.py', 'return_home_helpers.py'),
        ('tools/return_home_model.py', 'return_home_model.py'),
        ('tools/lightweight_hardware_model.py', 'lightweight_hardware_model.py'),
        ('uwa_cell_tasks/uwa_cell_tasks/motion_review.py', 'air_review_store.py'),
        ('uwa_cell_tasks/uwa_cell_tasks/real_seek_contact.py', 'real_seek_contact.py'),
        ('uwa_cell_tasks/uwa_cell_tasks/carton_weighing.py', 'corner_carton_weighing.py'),
    ):
        (helpers / name).write_bytes((REPO / relative).read_bytes())
    staged = sorted(helpers.iterdir())
    upload(remote + '/', staged[0], stage / 'upload-helpers.log', *staged[1:])
    upload(remote + '/', plan_path, stage / 'upload-plan.log', photo, metadata, *files)
    command = n100('''source "$1/scripts/control_env.bash" || exit $?
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 "$2/execute_carton_corner_contact.py" --plan "$2/plan.json" --sha256 "$3" \
    --session "$4" --after "$5" --photo "$2/standard.png" --metadata "$2/metadata.json"
''', CELL, remote, plan_hash, status['session_id'], capture['after'])
    marker = out / 'motion-may-have-run'
    with (stage / 'execution.log').open('w') as stream, subprocess.Popen(
        command, cwd=WORKSPACE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    ) as child:
        for line in child.stdout:
            stream.write(line)
            stream.flush()
            if line.startswith('WAITING_FOR_CONTACT_REVIEW '):
                result['review_id'] = line.split()[-1]
                progress.update('contact_review', 'Review the checked contact paths and retreats.', result=result)
            elif line.startswith('REVIEW_ACCEPTED_CONTACT '):
                marker.touch()
                progress.update('contact', 'Motion Review approved.', result=result)
            elif line.startswith('CORNER_PHASE '):
                marker.touch()
                event = json.loads(line.removeprefix('CORNER_PHASE '))
                progress.update('contact', event['phase'].replace('_', ' ') + ' · ' + event['state'], result=result)
        code = child.wait()
    raw = logged_command(n100('cat -- "$1/execution.json"', remote), stage / 'result.log', 20, separate_stdout=True)
    execution = json.loads(raw)
    write(stage / 'result.json', execution)
    result['artifacts']['corner_result'] = 'execution/result.json'
    if execution.get('dispatch_started') is False and marker.exists():
        marker.unlink()
    trace = logged_command(n100('if test -f "$1/contact-trace.jsonl"; then cat -- "$1/contact-trace.jsonl"; fi', remote),
                           stage / 'trace-fetch.log', 20, separate_stdout=True)
    if trace:
        (stage / 'contact-trace.jsonl').write_text(trace)
        result['artifacts']['corner_trace'] = 'execution/contact-trace.jsonl'
    if 'probe' in execution:
        result['outcome'] = execution['probe']['outcome']
    if 'probes' in execution:
        result['contacts'] = {probe['corner_id']: probe['outcome'] for probe in execution['probes']}
    result['remote_run'] = remote
    if code or execution.get('success') is not True:
        raise RuntimeError(execution.get('error') or 'The contact attempt did not complete. Inspect its result and Safety log.')
    return execution


def run(args, progress, result):
    out = progress.output
    facing_shift_mm = None
    all_sides = False
    plan_args = ['--reference', REFERENCE, '--output', out / 'corners']
    if args.mode != 'demo':
        progress.update('snapshot', 'Binding the confirmed held carton.')
        options = load_json(args.request) if args.request else None
        validate_request(options, args.mode)
        facing_shift_mm = (options or {}).get('facing_shift_mm')
        all_sides = (options or {}).get('all_sides', False)
        if selected_runtime() is None:
            raise ValueError('Open the Library from the active N100 minimal Robot Power instance.')
        repeat, source, _ = held_drawing_reference(args.runs)
        if 'held_drawing_run' in options and (repeat is None or repeat.name != options['held_drawing_run']):
            raise ValueError('The drawing reference changed. Refresh the Library and confirm the current grip again.')
        if repeat is not None:
            plan_args += ['--repeat-from', repeat]
            result['held_drawing_run'] = repeat.name
        result['grasp_run'] = source.name
        with ThreadPoolExecutor(max_workers=2) as pool:
            observation = pool.submit(observe, out)
            settings = (pool.submit(task_status, out, 'directional_probe') if facing_shift_mm is not None
                        else pool.submit(task_status, out))
            snapshot, _ = observation.result()
            status = settings.result()
        task_scoped = status['settings'].get('speed_scope') == 'task'
        if args.mode == 'live' and facing_shift_mm is None and not task_scoped:
            raise ValueError('The active N100 Motion Review needs the corner-task update before real contact.')
        speed_percent = status['settings']['speed_percent'] if task_scoped else 100 / 3
        if facing_shift_mm is not None:
            speed_percent = min(100 / 3, status['settings']['speed_percent'])
        snapshot_path = out / 'n100-snapshot.json'
        write(snapshot_path, snapshot)
        plan_args += ['--bind-held-run', source, '--snapshot-file', snapshot_path,
                      '--speed-percent', speed_percent]
        if args.mode == 'live':
            if TOOL_PROFILE.is_file() and facing_shift_mm is None:
                plan_args += ['--tool-profile', TOOL_PROFILE]
            else:
                plan_args.append('--nominal-gripper')
    if args.mode == 'live':
        if facing_shift_mm is None:
            plan_args += ['--scope', 'first']
        else:
            scope = 'all' if all_sides else 'facing'
            plan_args += ['--scope', scope, '--continuous', '--facing-shift-mm', str(facing_shift_mm)]
            if 'withdrawal_speed_mm_s' in options:
                plan_args += ['--withdrawal-speed-mm-s', str(options['withdrawal_speed_mm_s'])]
            if seed := recent_corner_seed(args.runs, snapshot.get('model_identity')):
                plan_args += ['--corner-seed-plan', seed]

    progress.update('planning', 'Checking eight corners and the carton presentation.' if all_sides else
                    'Checking four facing corners.' if facing_shift_mm is not None else
                    'Checking the first corner.' if args.mode == 'live' else
                    'Checking eight corners and comparing carton poses.', result=result)
    package = out / 'corners'
    plan_path = package / 'plan.json'
    try:
        logged_command(offline_tool('plan_carton_corners.py', *plan_args), out / 'corner-planner.log', 1500)
    except RuntimeError as error:
        if args.mode == 'live' or not plan_path.is_file() or load_json(plan_path).get('success') is not True:
            raise
        result['comparison_error'] = str(error)
    plan = load_json(plan_path)
    result['artifacts'] = {key: f'corners/{name}' for key, name in (
        ('corner_proof', 'plan.json'), ('corner_preview', 'viewer.html'), ('corner_benchmark', 'benchmark.json'),
    ) if (package / name).is_file()}
    result['corner_ids'] = plan['proof']['corner_ids']
    result['qualified'] = plan.get('success') is True
    result['duration_s'] = plan.get('duration_s')
    if 'operation_planning' in plan:
        result['operation_planning'] = plan['operation_planning']
    clearance = plan['proof'].get('minimum_neighbor_gap_m')
    if clearance is not None:
        result['min_neighbor_gap_mm'] = 1000 * clearance
    result['first_corner'] = next((entry['corner_id'] for entry in plan.get('sequence', [])
                                   if entry.get('kind') == 'probe'), None)
    if args.mode != 'live':
        if result['qualified']:
            if 'comparison_error' in result:
                return 'The saved route passed. The additional presentation search was interrupted.'
            return 'The complete model path passed. See the corner preview and comparison.'
        result['blocked_reason'] = plan.get('reason') or 'The search budget did not find a complete checked path.'
        return result['blocked_reason']

    if (plan.get('executable') is not True or not result['qualified']
            or plan['grasp_binding']['run_id'] != source.name
            or plan['grasp_binding'].get('repeat_from_run_id') != (repeat.name if repeat is not None else None)
            or plan['grasp_binding'].get('snapshot_sha256') != sha(snapshot_path)
            or plan.get('model_identity') != snapshot.get('model_identity')
            or plan.get('speed_percent') != speed_percent):
        raise ValueError(plan.get('reason') or 'Motion Review requires a checked and currently bound corner path.')
    if facing_shift_mm is not None:
        try:
            message = stage_continuous_probe(progress, result, source, plan_path, status['settings']['speed_percent'])
        finally:
            artifacts = result['artifacts']
            if 'probe_result' in artifacts:
                artifacts['corner_result'] = artifacts.pop('probe_result')
            if 'probe_trace' in artifacts:
                trace = out / artifacts.pop('probe_trace')
                trace.rename(trace.with_name('contact-trace.jsonl'))
                artifacts['corner_trace'] = 'execution/contact-trace.jsonl'
        execution = load_json(out / 'execution/result.json')
        result['contacts'] = {probe['label']: ('contact_found' if probe['outcome'] == 'force_limit'
                              and probe.get('holder_corroboration') == 'confirmed' else
                              'contact_inconclusive' if probe['outcome'] == 'force_limit' else probe['outcome'])
                              for probe in execution['probes']}
        return message
    execution = stage_and_run(progress, result, source, status, plan_path)
    return f"First-corner result: {execution['probe']['outcome']}. Both right arms continue holding."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('demo', 'plan', 'live'), required=True)
    parser.add_argument('--runs', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--request', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    progress = Progress(args.output.resolve())
    result = {}
    try:
        message = run(args, progress, result)
    except (ValueError, KeyError, OSError, RuntimeError, TypeError, KeyboardInterrupt) as error:
        message = str(error) or 'Corner program interrupted.'
        progress.update('failed', message, error=message, result=result)
        return 1
    progress.update('done', message, result=result)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
