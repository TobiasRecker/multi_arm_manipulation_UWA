"""Upload the checked dry-run bundle and relay N100 Motion Review progress."""

import json
import subprocess
import time

from run_carton_program import (
    CELL, REPO, WORKSPACE, capture_oak, carton_camera, load_json,
    logged_command, n100, offline_tool, upload, wait_for_entry_photo_clock,
)
from run_return_home import sha, write


def stage_and_run(progress, result, source, status):
    out = progress.output
    stage = out / 'execution'
    stage.mkdir()
    plan_path = stage / 'plan.json'
    logged_command(offline_tool(
        'build_carton_drawing_dispatch.py', '--package', out / 'drawing',
        '--snapshot', out / 'n100-snapshot.json', '--speed-percent', status['settings']['speed_percent'],
        '--output', plan_path,
    ), stage / 'dispatch.log', 120)
    plan = load_json(plan_path)
    if plan['grasp_binding']['run_id'] != source.name:
        raise ValueError('Drawing qualification does not match the held carton.')
    progress.update('drawing_review', 'Capturing a current OAK4 photo for Motion Review.', result=result)
    focus = load_json(source / 'camera-session.json')['optics']['focus']
    camera = carton_camera(out, focus)
    after = time.time()
    try:
        camera.start()
        photo, metadata = capture_oak(out, 'drawing-held', camera)
    finally:
        camera.stop()
    wait_for_entry_photo_clock(progress, metadata)
    remote = f'setup/tasks/carton-drawing-continuation/{out.name}'
    logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote),
                   stage / 'mkdir.log', 20)
    for source_path, name in (
            (REPO / 'tools/execute_carton_air_demo.py', 'execute_carton_air_demo.py'),
            (REPO / 'tools/execute_return_home.py', 'return_home_helpers.py'),
            (REPO / 'tools/return_home_model.py', 'return_home_model.py'),
            (REPO / 'tools/lightweight_hardware_model.py', 'lightweight_hardware_model.py'),
            (REPO / 'uwa_cell_tasks/uwa_cell_tasks/motion_review.py', 'air_review_store.py')):
        upload(remote + '/' + name, source_path, stage / ('upload-' + name + '.log'))
    upload(remote + '/', plan_path, stage / 'upload-plan.log', photo, metadata)
    command = n100('''source "$1/scripts/control_env.bash"
exec python3 "$2/execute_carton_air_demo.py" --plan "$2/plan.json" --sha256 "$3" \
    --session "$4" --after-lift "$5" --photo "$2/standard.png" --metadata "$2/metadata.json"
''', CELL, remote, sha(plan_path), status['session_id'], after)
    with (stage / 'execution.log').open('w') as stream:
        with subprocess.Popen(command, cwd=WORKSPACE, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            for line in child.stdout:
                stream.write(line)
                stream.flush()
                if line.startswith('WAITING_FOR_MOTION_REVIEW '):
                    progress.update('drawing_review', 'Approve the complete dry run in Motion Review.',
                                    result=dict(result, review_id=line.split()[-1]))
                elif line.startswith('REVIEW_ACCEPTED_MOTION '):
                    progress.update('drawing', 'Motion Review approved.', result=result)
                elif line.startswith('AIR_PHASE '):
                    event = json.loads(line.removeprefix('AIR_PHASE '))
                    (out / 'motion-may-have-run').touch()
                    progress.update('drawing', event['phase'].replace('_', ' ') + ' · ' + event['state'],
                                    result=result)
            code = child.wait()
    raw = logged_command(n100('cat -- "$1/execution.json"', remote), stage / 'result.log', 20, separate_stdout=True)
    execution = json.loads(raw)
    write(stage / 'result.json', execution)
    if code or execution.get('success') is not True:
        raise RuntimeError('Drawing dry run did not complete: ' + str(execution.get('error', 'See Safety log')))
    return dict(remote_run=remote, phase=execution['phase'])
