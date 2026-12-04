#!/usr/bin/env python3
"""Plan eight held-carton corners or request review of a single real probe."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess

from return_home_request import RUN_ID
from run_carton_drawing_continuation import current_grasp, current_repeat
from run_carton_program import (
    CELL, REPO, WORKSPACE, Progress, load_json, logged_command, n100, offline_tool,
    selected_runtime, upload, wait_for_entry_photo_clock,
)
from run_return_home import observe, sha, write
from stage_carton_drawing_continuation import capture_review_photo, write_display_manifest

PROGRAM = 'carton-corners-v1'
TASK = 'carton_corner_contact'
TITLE = 'Touch eight corners of held carton'
REFERENCE = WORKSPACE / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
TOOL_PROFILE = WORKSPACE / 'setup/skill_library/carton-closed-gripper-contact.json'
TOOL_BLOCKER = 'Add the measured left-rear closed-gripper and corner geometry profile before requesting a real contact.'


def validate_request(options, mode='plan'):
    fields = {'held_carton_confirmed', 'left_grippers_empty'}
    if mode == 'live':
        fields.add('worker_gripper_closed')
    allowed = fields | {'held_drawing_run', 'worker_gripper_closed'}
    if (not isinstance(options, dict) or not fields <= options.keys() <= allowed
            or any(options[key] is not True for key in options.keys() & (fields | {'worker_gripper_closed'}))):
        raise ValueError('Confirm that the carton is still held and both left grippers are empty. '
                         'Close the empty left-rear gripper for the real contact.')
    repeat = options.get('held_drawing_run')
    if 'held_drawing_run' in options and (not isinstance(repeat, str) or not RUN_ID.fullmatch(repeat)):
        raise ValueError('Choose the latest completed drawing run.')


def catalog(runs, live):
    source = repeat = None
    if live:
        try:
            source, _ = current_grasp(runs)
        except (OSError, ValueError, KeyError, TypeError):
            try:
                repeat, source, _ = current_repeat(runs)
            except (OSError, ValueError, KeyError, TypeError):
                pass
    plan_blocker = None if source else (
        'Finish Supported carton grasp or keep holding after the latest completed drawing run.'
        if live else 'Open the N100-enabled UWA Robot Power Library.')
    live_blocker = plan_blocker or (None if TOOL_PROFILE.is_file() else TOOL_BLOCKER)
    return dict(id=PROGRAM, kind=TASK, title=TITLE, object='Held avocado carton',
                arms=['Right front', 'Right rear', 'Left rear'],
                description='Plan all eight corner contacts. Review a single contact with the closed, empty left-rear gripper.',
                plan_available=bool(source), live_available=not live_blocker,
                plan_blocker=plan_blocker, live_blocker=live_blocker,
                demo_available=(REFERENCE / 'hardware_0p1/proof.json').is_file(),
                grasp_run=source.name if source else None, held_drawing_run=repeat.name if repeat else None,
                stages=[
                    dict(id='snapshot', title='Bind the held carton', description='Match the confirmed grip and four arm positions.'),
                    dict(id='planning', title='Plan the corner paths', description='Check the transfers, bounded contact paths and retreats.'),
                    dict(id='contact_review', title='Review the first corner', description='Inspect the current carton photo and the checked search and retreat paths.'),
                    dict(id='contact', title='Probe one corner', description='The two right arms hold while left rear checks force after each step.'),
                ])


def task_status(out):
    raw = logged_command(n100('exec bash "$PWD/review.sh" status --task "$1" --json', TASK),
                         out / 'corner-settings.log', 15, separate_stdout=True)
    return json.loads(raw)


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
    wait_for_entry_photo_clock(progress, metadata)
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
    # If the SSH session disappears after approval, an old grip may have moved.
    # Clear this marker only on a positive remote report of no dispatch.
    marker = out / 'motion-may-have-run'
    marker.touch()
    with (stage / 'execution.log').open('w') as stream, subprocess.Popen(
        command, cwd=WORKSPACE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    ) as child:
        for line in child.stdout:
            stream.write(line)
            stream.flush()
            if line.startswith('WAITING_FOR_CONTACT_REVIEW '):
                result['review_id'] = line.split()[-1]
                progress.update('contact_review', 'Review the single corner and its checked search and retreat.', result=result)
            elif line.startswith('REVIEW_ACCEPTED_CONTACT '):
                progress.update('contact', 'Motion Review approved.', result=result)
            elif line.startswith('CORNER_PHASE '):
                event = json.loads(line.removeprefix('CORNER_PHASE '))
                progress.update('contact', event['phase'].replace('_', ' ') + ' · ' + event['state'], result=result)
        code = child.wait()
    raw = logged_command(n100('cat -- "$1/execution.json"', remote), stage / 'result.log', 20, separate_stdout=True)
    execution = json.loads(raw)
    write(stage / 'result.json', execution)
    result['artifacts']['corner_result'] = 'execution/result.json'
    if execution.get('dispatch_started') is False:
        marker.unlink()
    trace = logged_command(n100('if test -f "$1/contact-trace.jsonl"; then cat -- "$1/contact-trace.jsonl"; fi', remote),
                           stage / 'trace-fetch.log', 20, separate_stdout=True)
    if trace:
        (stage / 'contact-trace.jsonl').write_text(trace)
        result['artifacts']['corner_trace'] = 'execution/contact-trace.jsonl'
    if 'probe' in execution:
        result['outcome'] = execution['probe']['outcome']
    result['remote_run'] = remote
    if code or execution.get('success') is not True:
        raise RuntimeError(execution.get('error') or 'The contact attempt did not complete. Inspect its result and Safety log.')
    return execution


def run(args, progress, result):
    out = progress.output
    plan_args = ['--reference', REFERENCE, '--output', out / 'corners']
    if args.mode != 'demo':
        progress.update('snapshot', 'Binding the confirmed held carton.')
        options = load_json(args.request) if args.request else None
        validate_request(options, args.mode)
        if selected_runtime() is None:
            raise ValueError('Open the Library from the active N100 minimal Robot Power instance.')
        if args.mode == 'live' and not TOOL_PROFILE.is_file():
            raise ValueError(TOOL_BLOCKER)
        if 'held_drawing_run' in options:
            repeat, source, _ = current_repeat(args.runs)
            if repeat.name != options['held_drawing_run']:
                raise ValueError('The latest held endpoint changed. Refresh the Library and confirm the current grasp.')
            plan_args += ['--repeat-from', repeat]
            result['held_drawing_run'] = repeat.name
        else:
            source, _ = current_grasp(args.runs)
        result['grasp_run'] = source.name
        with ThreadPoolExecutor(max_workers=2) as pool:
            observation = pool.submit(observe, out)
            settings = pool.submit(task_status, out)
            snapshot, _ = observation.result()
            status = settings.result()
        if args.mode == 'live' and not status['area_released']:
            raise ValueError('Release the work area before requesting the first corner contact.')
        task_scoped = status['settings'].get('speed_scope') == 'task'
        if args.mode == 'live' and not task_scoped:
            raise ValueError('The active N100 Motion Review needs the corner-task update before real contact.')
        speed_percent = status['settings']['speed_percent'] if task_scoped else 100 / 3
        snapshot_path = out / 'n100-snapshot.json'
        write(snapshot_path, snapshot)
        plan_args += ['--bind-held-run', source, '--snapshot-file', snapshot_path,
                      '--speed-percent', speed_percent]
        if args.mode == 'live':
            plan_args += ['--tool-profile', TOOL_PROFILE]
    if args.mode == 'live':
        plan_args += ['--scope', 'first']

    progress.update('planning', 'Checking the first corner.' if args.mode == 'live'
                    else 'Checking eight corners and comparing carton poses.', result=result)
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
            or plan.get('model_identity') != snapshot.get('model_identity')
            or plan.get('speed_percent') != status['settings']['speed_percent']):
        raise ValueError(plan.get('reason') or 'A checked and currently bound first-corner plan is required for Motion Review.')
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
