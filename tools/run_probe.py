#!/usr/bin/env python3
"""Plan the held-carton probe or submit the complete series for Motion Review."""

import argparse
import json
import math
from pathlib import Path
import subprocess

from run_carton_drawing_continuation import held_drawing_reference
from run_carton_program import (
    CELL, REPO, WORKSPACE, Progress, load_json, logged_command, n100, offline_tool, selected_runtime, upload,
)
from run_return_home import observe, sha, write
from stage_carton_drawing_continuation import capture_review_photo, write_display_manifest
from tactile_probing import MAX_APPROACH_SPEED_MM_S, SPEED_PRESETS_MM_S


PROGRAM = 'directional-probe-v1'
TASK = 'directional_probe'
REFERENCE = WORKSPACE / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
DEFAULTS = dict(max_travel_mm=30., speed_mm_s=SPEED_PRESETS_MM_S['normal'], force_threshold_n=4., repetitions=5,
                precontact_advance_mm=0., withdrawal_speed_mm_s=None)


def validate_request(options, mode='plan'):
    if options is None:
        return dict(DEFAULTS)
    if not isinstance(options, dict) or options.keys() - DEFAULTS.keys():
        raise ValueError('Choose probe travel, approach and withdrawal speed, force threshold, repetitions and precontact advance.')
    settings = dict(DEFAULTS, **options)
    for key in ('max_travel_mm', 'speed_mm_s', 'force_threshold_n'):
        value = settings[key]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.:
            raise ValueError(f'{key} must be a finite positive number.')
    if settings['speed_mm_s'] > MAX_APPROACH_SPEED_MM_S:
        raise ValueError(f'Approach speed must be at most {MAX_APPROACH_SPEED_MM_S:g} mm/s.')
    withdrawal = settings['withdrawal_speed_mm_s']
    if withdrawal is not None and (type(withdrawal) not in (int, float) or not math.isfinite(withdrawal) or withdrawal <= 0.):
        raise ValueError('Withdrawal speed must be a finite positive number.')
    if type(settings['repetitions']) is not int or settings['repetitions'] < 1:
        raise ValueError('Repetitions must be a positive integer.')
    advance = settings['precontact_advance_mm']
    if type(advance) not in (int, float) or not math.isfinite(advance) or advance < 0.:
        raise ValueError('Precontact advance must be a finite non-negative distance.')
    return settings


def catalog(runs, live):
    reference = None
    blocker = 'Open the N100-enabled UWA Robot Power Library.'
    if live:
        try:
            _, reference, _ = held_drawing_reference(runs)
            blocker = None
        except (OSError, ValueError, KeyError, TypeError) as error:
            blocker = str(error)
    return dict(id=PROGRAM, kind=TASK, title='Probe held carton', object='Held avocado carton',
                arms=['Left rear', 'Right front', 'Right rear'],
                description='Probe the centre of the carton wall and compare contact force, speed and stopping distance.',
                demo_available=(REFERENCE / 'hardware_0p1/proof.json').is_file(), plan_available=bool(live),
                live_available=not blocker, live_blocker=blocker,
                grasp_run=reference.name if reference else None, defaults=dict(DEFAULTS),
                program_speed=dict(presets_mm_s=SPEED_PRESETS_MM_S, max_mm_s=MAX_APPROACH_SPEED_MM_S),
                stages=[
                    dict(id='snapshot', title='Bind the held carton', description='Use the hold reference and arm positions.'),
                    dict(id='planning', title='Check the probe and withdrawal', description='Plan the free-space and contact strokes.'),
                    dict(id='motion_review', title='Review the series', description='Review one free-space stroke and the centre-wall repeats.'),
                    dict(id='contact', title='Measure force and stopping distance', description='Compare Left rear with both holding arms.'),
                ])


def stage_and_run(progress, result, source, plan_path, review_speed, *, pre_captured=None):
    output = progress.output
    stage = output / 'execution'
    stage.mkdir()
    remote = f'setup/tasks/directional-probe/{output.name}'
    if pre_captured is None:
        progress.update('motion_review', 'Capturing the held carton for Motion Review.', result=result)
        capture = capture_review_photo(output, source, display_dir=stage)
    else:
        capture = pre_captured
    photo, metadata = capture['photo'], capture['metadata']
    files = []
    if capture.get('display') is not None:
        files = [capture['display'], write_display_manifest(
            photo, metadata, capture['display'], capture['display_sha256'], sha(plan_path), stage)]
    logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote),
                   stage / 'mkdir.log', 20)
    tools = REPO / 'tools'
    task = REPO / 'uwa_cell_tasks/uwa_cell_tasks'
    review_store = stage / 'probe_review_store.py'
    review_store.write_bytes((task / 'motion_review.py').read_bytes())
    upload(remote + '/', tools / 'execute_probe.py', stage / 'upload.log',
           tools / 'execute_return_home.py', tools / 'lightweight_hardware_model.py',
           tools / 'return_home_model.py', task / 'directional_probe.py', review_store, plan_path, photo, metadata, *files)
    command = n100('''source "$1/scripts/control_env.bash" || exit $?
probe_workspace=$(systemctl --user show --property=WorkingDirectory --value uwa-ur-driver-left-rear.service)
if [[ -n "$probe_workspace" ]]; then source "$probe_workspace/install_lyrical/setup.bash" || exit $?; fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 "$2/execute_probe.py" --plan "$2/plan.json" \
    --photo "$2/standard.png" --metadata "$2/metadata.json" --review-speed-percent "$3"
''', CELL, remote, review_speed)

    marker = output / 'motion-may-have-run'
    with (stage / 'execution.log').open('w') as stream, subprocess.Popen(
            command, cwd=WORKSPACE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
        for line in child.stdout:
            stream.write(line)
            stream.flush()
            if line.startswith('WAITING_FOR_MOTION_REVIEW '):
                result['review_id'] = line.split()[-1]
                progress.update('motion_review', 'Review the full probe series in UWA Robot Power.', result=result)
            elif line.startswith(('REVIEW_ACCEPTED_MOTION ', 'PROBE_PHASE ')):
                marker.touch()
                display = (line.split(maxsplit=1)[1].strip().replace('_', ' ') if line.startswith('PROBE_PHASE ')
                           else 'Motion Review approved.')
                progress.update('contact', display, result=result)
        code = child.wait()
    raw = logged_command(n100('cat -- "$1/execution.json"', remote), stage / 'result.log', 20, separate_stdout=True)
    execution = json.loads(raw)
    write(stage / 'result.json', execution)
    result['artifacts']['probe_result'] = 'execution/result.json'
    result['probe_summary'] = execution.get('summary', {})
    if execution.get('dispatch_started') is False:
        marker.unlink(missing_ok=True)
    trace = logged_command(n100('if test -f "$1/force-trace.jsonl"; then cat -- "$1/force-trace.jsonl"; fi', remote),
                           stage / 'trace-fetch.log', 20, separate_stdout=True)
    if trace:
        (stage / 'force-trace.jsonl').write_text(trace)
        result['artifacts']['probe_trace'] = 'execution/force-trace.jsonl'
    if code or not execution.get('success'):
        raise RuntimeError(execution.get('error') or 'The probe series did not complete.')
    summary = result['probe_summary']
    if summary.get('holder_measurements', 0) < summary.get('contacts', 0):
        return 'The probes and withdrawals completed. Some contacts lack force evidence from both holders.'
    return 'The probe series and withdrawals completed.'


def run(args, progress, result):
    output = progress.output
    options = validate_request(load_json(args.request) if args.request else None, args.mode)
    package = output / 'probe'
    plan_args = ['--reference', REFERENCE, '--output', package]
    for key, value in options.items():
        if value is not None:
            plan_args.extend(('--' + key.replace('_', '-'), str(value)))
    source = None
    if args.mode != 'demo':
        if selected_runtime() is None:
            raise ValueError('Open the N100-enabled UWA Robot Power Library.')
        progress.update('snapshot', 'Binding the current carton hold.', result=result)
        repeat, source, _ = held_drawing_reference(args.runs)
        snapshot, status = observe(output, task=TASK)
        snapshot_path = output / 'n100-snapshot.json'
        write(snapshot_path, snapshot)
        speed_percent = min(100 / 3, status['settings']['speed_percent'])
        plan_args.extend(('--bind-held-run', source, '--snapshot-file', snapshot_path,
                          '--speed-percent', str(speed_percent)))
        if repeat is not None:
            plan_args.extend(('--repeat-from', repeat))
    progress.update('planning', 'Checking the free-space stroke, centre probes and withdrawals.', result=result)
    logged_command(offline_tool('plan_probe.py', *plan_args), output / 'probe-planner.log', 1500)
    plan_path = package / 'plan.json'
    plan = load_json(plan_path)
    result['artifacts'] = {'probe_proof': 'probe/plan.json'}
    if (package / 'viewer.html').is_file():
        result['artifacts']['probe_preview'] = 'probe/viewer.html'
    result['duration_s'] = plan['preview']['duration_s']
    result['probe_settings'] = options
    first_contact = next(entry['group'] for entry in plan['sequence'] if entry.get('expects_contact') is True)
    result['probe_model'] = dict(forward_duration_s=first_contact['duration_s'],
                                plateau_mm_s=1000 * first_contact['qualification']['command_tcp_plateau_m_s'],
                                minimum_neighbor_gap_mm=1000 * plan['proof']['minimum_neighbor_gap_m'])
    if args.mode == 'live':
        return stage_and_run(progress, result, source, plan_path, status['settings']['speed_percent'])
    return 'The probe and withdrawal paths passed the offline check.'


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
        message = str(error) or 'Probe program interrupted.'
        progress.update('failed', message, error=message, result=result)
        return 1
    progress.update('done', message, result=result)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
