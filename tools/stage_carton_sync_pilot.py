"""Stage a prepared synchronization pilot and relay its N100 Motion Review."""

import json
from shutil import copyfile
import subprocess

from build_carton_sync_dispatch import build
from run_carton_program import CELL, REPO, WORKSPACE, logged_command, n100, upload, wait_for_entry_photo_clock
from run_return_home import sha, write
from stage_carton_drawing_continuation import write_display_manifest


def stage_and_run(progress, result, snapshot, status, capture, mock_path):
    out = progress.output
    stage = out / 'execution'
    stage.mkdir()
    plan = build(out / 'sync', snapshot, status['settings']['speed_percent'], mock_path)
    path = stage / 'plan.json'
    write(path, plan)
    plan_sha = sha(path)
    photo, metadata = capture['photo'], capture['metadata']
    display_files = ()
    if capture['display'] is not None:
        display = stage / 'entry-display.jpg'
        copyfile(capture['display'], display)
        display_files = (display, write_display_manifest(photo, metadata, display, sha(display), plan_sha, stage))
    wait_for_entry_photo_clock(progress, metadata)
    remote = f'setup/tasks/carton-sync-pilot/{out.name}'
    logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote), stage / 'mkdir.log', 20)
    filenames = {
        'tools/execute_carton_sync_pilot.py': 'execute_carton_sync_pilot.py',
        'tools/carton_sync_session.py': 'carton_sync_session.py',
        'tools/carton_sync_tracking.py': 'carton_sync_tracking.py',
        'uwa_cell_motion/uwa_cell_motion/object_following.py': 'object_following.py',
        'tools/execute_return_home.py': 'return_home_helpers.py',
        'tools/return_home_model.py': 'return_home_model.py',
        'tools/lightweight_hardware_model.py': 'lightweight_hardware_model.py',
        'uwa_cell_tasks/uwa_cell_tasks/motion_review.py': 'air_review_store.py',
    }
    files = []
    for source, name in filenames.items():
        target = stage / name
        copyfile(REPO / source, target)
        files.append(target)
    upload(remote + '/', path, stage / 'upload.log', *files, *display_files, photo, metadata)
    command = n100('''source "$1/scripts/control_env.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 "$2/execute_carton_sync_pilot.py" --plan "$2/plan.json" --sha256 "$3" \
  --session "$4" --capture-after "$5" --photo "$2/$6" --metadata "$2/$7"
''', CELL, remote, plan_sha, status['session_id'], capture['after'], photo.name, metadata.name)
    with (stage / 'n100-execution.log').open('w') as log:
        with subprocess.Popen(command, cwd=WORKSPACE, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            for line in child.stdout:
                log.write(line)
                log.flush()
                if line.startswith('WAITING_FOR_MOTION_REVIEW '):
                    result['review_id'] = line.split()[-1]
                    draft_path = out / 'pilot-review.json'
                    draft = json.loads(draft_path.read_bytes())
                    draft.update(motion_review_submitted=True, review_id=result['review_id'],
                                 execution_plan_sha256=plan_sha)
                    write(draft_path, draft)
                    progress.update('pilot_review', 'Inspect the current carton and full path in Motion Review.', result=result)
                elif line.startswith('REVIEW_ACCEPTED_MOTION '):
                    progress.update('pilot_review', 'Motion Review approved. Checking the frozen start on N100.', result=result)
                elif line.startswith('SYNC_PHASE '):
                    event = json.loads(line.removeprefix('SYNC_PHASE '))
                    (out / 'motion-may-have-run').touch()
                    progress.update('pilot_motion', event['phase'].replace('_', ' ') + ' · ' + event['state'], result=result)
            code = child.wait()
    raw = logged_command(n100('cat -- "$1/execution.json"', remote), stage / 'result.log', 20, separate_stdout=True)
    execution = json.loads(raw)
    write(stage / 'result.json', execution)
    result['artifacts']['sync_execution'] = 'execution/result.json'
    if code or execution.get('success') is not True:
        raise RuntimeError('Carton synchronization did not complete: ' + str(execution.get('error', 'See Safety log')))
    return dict(remote_run=remote, phase=execution['phase'], tracking=execution['tracking'])
