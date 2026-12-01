#!/usr/bin/env python3
"""Use the measured PRO layout in every phase of a carton offline plan."""

import argparse
import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory


REPO = Path(__file__).resolve().parents[1]
DESCRIPTION = 'uwa_cell_description'
PRO_LAYOUT = REPO / DESCRIPTION / 'config/cell_layout_pro_offline.yaml'


def isolated_prefix(directory):
    """Present the selected layout through the existing ROS package lookup."""
    installed = Path(get_package_share_directory(DESCRIPTION))
    packages = directory / 'share/ament_index/resource_index/packages'
    packages.mkdir(parents=True)
    (directory / 'COLCON_IGNORE').touch()
    (packages / DESCRIPTION).touch()
    share = directory / 'share' / DESCRIPTION
    share.mkdir()
    for path in installed.iterdir():
        if path.name != 'config':
            (share / path.name).symlink_to(path.resolve())
    configuration = share / 'config'
    configuration.mkdir()
    for path in (installed / 'config').iterdir():
        if path.name != 'cell_layout_calibrated.yaml':
            (configuration / path.name).symlink_to(path.resolve())
    (configuration / 'cell_layout_calibrated.yaml').symlink_to(PRO_LAYOUT.resolve(strict=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('observations', 'object-pose', 'output'):
        parser.add_argument('--' + name, required=True, type=Path)
    parser.add_argument('--program', default='carton-supported-weigh-v1')
    parser.add_argument('--weigh', action='store_true')
    args = parser.parse_args()
    out = args.output.resolve()
    prefix = out / 'model-prefix'
    observations = args.observations.resolve(strict=True)
    pose = args.object_pose.resolve(strict=True)
    out.mkdir(parents=True, exist_ok=False)
    isolated_prefix(prefix)
    source_modules = (DESCRIPTION, 'uwa_cell_gazebo', 'uwa_cell_tasks', 'uwa_cell_motion')
    env = dict(os.environ, AMENT_PREFIX_PATH=os.pathsep.join((str(prefix), os.environ.get('AMENT_PREFIX_PATH', ''))),
               PYTHONPATH=os.pathsep.join([*(str(REPO / package) for package in source_modules),
                                           os.environ.get('PYTHONPATH', '')]),
               ROS_DOMAIN_ID='74', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               UWA_PROTECTION_BACKEND='minimal', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    # The layout is a new geometry version, so this proof starts with an empty
    # catalog. Existing candidate and production references remain available.
    cmd = [sys.executable, str(REPO / 'tools/run_carton_reuse_plan.py'), '--program', args.program,
           '--observations', str(observations), '--object-pose', str(pose),
           '--trajectory-catalog', str(out / 'catalog'), '--output', str(out / 'plan')]
    if args.weigh:
        cmd.append('--weigh')
    return subprocess.run(cmd, env=env).returncode


if __name__ == '__main__':
    raise SystemExit(main())
