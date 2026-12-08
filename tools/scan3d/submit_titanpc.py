"""Run bounded GPU scan3d reconstruction jobs on titanpc sharing uwa-compute/gpu.lock."""
import io
import json
from pathlib import Path
import shlex
import subprocess
import tarfile
from uuid import uuid4


HOST = 'uwa-ubuntu22'
REMOTE_ROOT = '/media/ubuntu22/RAID1_L/uwa-scan3d'
GPU_LOCK = '/media/ubuntu22/RAID1_L/uwa-compute/gpu.lock'
WORKER_PATH = Path(__file__).resolve().with_name('reconstruct_worker.py')


def _ssh(command, *, data=None, timeout=900):
    return subprocess.run(
        ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10',
         '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=3', HOST, command],
        input=data, capture_output=True, timeout=timeout, check=True,
    )


def run_remote_reconstruction(bundle_dir, output_dir, *, mode='auto_cuboid', two_pose=False,
                              job_id=None, timeout_s=900):
    bundle_dir = Path(bundle_dir).resolve()
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    jid = job_id or ('scan3d-' + uuid4().hex[:12])
    remote_job = f'{REMOTE_ROOT}/jobs/{jid}'

    archive = io.BytesIO()
    with tarfile.open(fileobj=archive, mode='w:gz') as tar:
        tar.add(WORKER_PATH, arcname='reconstruct_worker.py')
        tar.add(bundle_dir / 'scan_bundle.json', arcname='bundle/scan_bundle.json')
        images_dir = bundle_dir / 'images'
        if images_dir.is_dir():
            for item in sorted(images_dir.iterdir()):
                if item.is_file():
                    tar.add(item, arcname=f'bundle/images/{item.name}')

    _ssh(f'mkdir -p {shlex.quote(remote_job)} && tar -xzf - -C {shlex.quote(remote_job)}',
         data=archive.getvalue(), timeout=120)

    two_pose_flag = '--two-pose' if two_pose else ''
    remote_cmd = f"""set -euo pipefail
export HF_HOME={REMOTE_ROOT}/models/hf
export TORCH_HOME={REMOTE_ROOT}/models/torch
export TMPDIR={REMOTE_ROOT}/.tmp
export XDG_CACHE_HOME={REMOTE_ROOT}/.cache
export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
export OMP_NUM_THREADS=6
mkdir -p {shlex.quote(remote_job)}/output
flock {shlex.quote(GPU_LOCK)} timeout --signal=TERM --kill-after=15s {int(timeout_s)}s \\
  nice -n 10 {REMOTE_ROOT}/env/bin/python -u {shlex.quote(remote_job)}/reconstruct_worker.py \\
  --bundle {shlex.quote(remote_job)}/bundle --output {shlex.quote(remote_job)}/output \\
  --mode {shlex.quote(mode)} {two_pose_flag} --device cuda \\
  > {shlex.quote(remote_job)}/worker.log 2>&1
"""
    _ssh('bash -s', data=remote_cmd.encode(), timeout=timeout_s + 30)

    fetch = _ssh(f'tar -czf - -C {shlex.quote(remote_job)}/output .', timeout=180)
    with tarfile.open(fileobj=io.BytesIO(fetch.stdout), mode='r:gz') as tar:
        tar.extractall(output_dir, filter='data')
    return json.loads((output_dir / 'accuracy_report.json').read_text(encoding='utf-8'))
