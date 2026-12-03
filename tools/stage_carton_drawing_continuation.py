"""Upload the checked dry-run bundle and relay N100 Motion Review progress."""

from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import shutil
import subprocess
import time

from run_carton_program import (
    CELL, REPO, WORKSPACE, capture_oak, carton_camera, load_json,
    logged_command, n100, offline_tool, upload, wait_for_entry_photo_clock,
)
from run_return_home import sha, write


def _file_sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        while chunk := stream.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def prepare_display_jpeg(photo, stage):
    """Pre-scale the 48-MP OAK4 photo on ROSmini so N100 does not decode it."""
    display = stage / 'entry-display.jpg'
    try:
        from PIL import Image
        with Image.open(photo) as image:
            image.thumbnail((1920, 1440))
            image.convert('RGB').save(display, format='JPEG', quality=91)
        return display, _file_sha256(display)
    except (ImportError, OSError, ValueError):
        return None, None


def write_display_manifest(photo, metadata, display, display_sha256, plan_sha256, stage):
    manifest = stage / 'entry-display.json'
    write(manifest, dict(
        schema_version=1,
        entry_state_sha256=plan_sha256,
        original_sha256=_file_sha256(photo),
        metadata_sha256=_file_sha256(metadata),
        display_sha256=display_sha256,
    ))
    return manifest


def capture_review_photo(out, source, *, display_dir=None):
    focus = load_json(source / 'camera-session.json')['optics']['focus']
    camera = carton_camera(out, focus)
    after = time.time()
    try:
        camera.start()
        photo, metadata = capture_oak(out, 'drawing-held', camera)
    finally:
        camera.stop()
    target_dir = display_dir if display_dir is not None else photo.parent
    display, display_sha256 = prepare_display_jpeg(photo, target_dir)
    return dict(photo=photo, metadata=metadata, after=after, display=display, display_sha256=display_sha256)


def stage_and_run(progress, result, source, status, *, pre_captured=None):
    out = progress.output
    stage = out / 'execution'
    stage.mkdir()
    plan_path = stage / 'plan.json'
    force = result['force_comparison']
    force_file = out / 'static-force-comparison.json'
    if not force_file.is_file():
        force_file = stage / 'force-comparison.json'
        write(force_file, force)
    remote = f'setup/tasks/carton-drawing-continuation/{out.name}'

    def _build_dispatch():
        logged_command(offline_tool(
            'build_carton_drawing_dispatch.py', '--package', out / 'drawing',
            '--snapshot', out / 'n100-snapshot.json', '--speed-percent', status['settings']['speed_percent'],
            '--force-comparison', force_file, '--output', plan_path,
        ), stage / 'dispatch.log', 120)

    def _mkdir_remote():
        logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote),
                       stage / 'mkdir.log', 20)

    with ThreadPoolExecutor(max_workers=2) as pool:
        dispatch_future = pool.submit(_build_dispatch)
        if pre_captured is None:
            progress.update('drawing_review', 'Capturing a current OAK4 photo for Motion Review.', result=result)
            capture_future = pool.submit(capture_review_photo, out, source, display_dir=stage)
            dispatch_future.result()
            capture = capture_future.result()
            _mkdir_remote()
        else:
            capture = pre_captured
            mkdir_future = pool.submit(_mkdir_remote)
            dispatch_future.result()
            mkdir_future.result()

    photo, metadata, after = capture['photo'], capture['metadata'], capture['after']
    plan = load_json(plan_path)
    if plan['grasp_binding']['run_id'] != source.name:
        raise ValueError('Drawing qualification does not match the held carton.')
    if plan.get('force_comparison') != force:
        plan['force_comparison'] = force
        plan_path.write_text(json.dumps(plan, allow_nan=False, separators=(',', ':')) + '\n')

    plan_sha = sha(plan_path)
    display_files = ()
    if capture.get('display') is not None and capture.get('display_sha256'):
        manifest = write_display_manifest(
            photo, metadata, capture['display'], capture['display_sha256'], plan_sha, stage,
        )
        display_files = (capture['display'], manifest)

    wait_for_entry_photo_clock(progress, metadata)
    helpers_dir = stage / 'helpers'
    helpers_dir.mkdir()
    helper_paths = []
    for source_path, name in (
            (REPO / 'tools/carton_drawing_limits.py', 'carton_drawing_limits.py'),
            (REPO / 'tools/execute_carton_air_demo.py', 'execute_carton_air_demo.py'),
            (REPO / 'tools/execute_return_home.py', 'return_home_helpers.py'),
            (REPO / 'tools/return_home_model.py', 'return_home_model.py'),
            (REPO / 'tools/lightweight_hardware_model.py', 'lightweight_hardware_model.py'),
            (REPO / 'uwa_cell_tasks/uwa_cell_tasks/motion_review.py', 'air_review_store.py')):
        dst = helpers_dir / name
        shutil.copyfile(source_path, dst)
        helper_paths.append(dst)
    upload(remote + '/', helper_paths[0], stage / 'upload-helpers.log', *helper_paths[1:])
    upload(remote + '/', plan_path, stage / 'upload-plan.log', *display_files, photo, metadata)
    command = n100('''source "$1/scripts/control_env.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 "$2/execute_carton_air_demo.py" --plan "$2/plan.json" --sha256 "$3" \
    --session "$4" --after-lift "$5" --photo "$2/standard.png" --metadata "$2/metadata.json"
''', CELL, remote, plan_sha, status['session_id'], after)
    with (stage / 'execution.log').open('w') as stream:
        with subprocess.Popen(command, cwd=WORKSPACE, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            for line in child.stdout:
                stream.write(line)
                stream.flush()
                if line.startswith('WAITING_FOR_MOTION_REVIEW '):
                    message = ('Review required. Inspect the flagged force change and current carton in Motion Review.'
                               if force['exceeded'] else 'Approve the complete dry run in Motion Review.')
                    progress.update('drawing_review', message, result=dict(result, review_id=line.split()[-1]))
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
