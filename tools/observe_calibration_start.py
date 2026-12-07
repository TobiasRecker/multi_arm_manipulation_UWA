#!/usr/bin/env python3
"""Export the active model and current joints for camera-program planning."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from uwa_cell_motion.common import config, dump, joint_names, ROBOT_IDS
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_motion.hardware_state import signature, require_domain
from uwa_cell_control.parallel_scan import collision_signature
from uwa_cell_tasks.motion_review import ReviewStore

_DEFAULT_HARDWARE_PROBLEM = HardwareProblem


def released_area(expected=None):
    return ReviewStore().status()


def observe(output):
    require_domain('hardware')
    status = released_area()
    speed_percent = (status.get('settings') or {}).get('speed_percent')
    runtime = Path.home() / 'uwa-ur-runtime'
    if os.environ.get('UWA_MINIMAL_RUNTIME'):
        runtime = Path(os.environ['UWA_MINIMAL_RUNTIME'])
    elif os.environ.get('UWA_MINIMAL_INSTALL'):
        runtime = Path(os.environ['UWA_MINIMAL_INSTALL']).parent
    repo = runtime / 'src/multi_arm_manipulation_UWA'
    cfg = config(repo / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml')
    output.mkdir(parents=True, exist_ok=True)
    if HardwareProblem is _DEFAULT_HARDWARE_PROBLEM:
        from lightweight_hardware_model import lightweight_hardware_problem
        problem = lightweight_hardware_problem(output / 'model-context', cfg, repo / 'config/hardware_inventory.yaml')
    else:
        problem = HardwareProblem(output / 'model-context', cfg, repo / 'config/hardware_inventory.yaml')
    tree = ET.fromstring(problem.description)
    for mesh in tree.iter('mesh'):
        path = Path(mesh.get('filename').removeprefix('file://'))
        mesh.set('filename', 'sha256:' + hashlib.sha256(path.read_bytes()).hexdigest())
    context = dict(config=cfg, inventory=problem.inventory, hardware_binding=problem.binding,
        hardware_signature=signature(problem, 'hardware'), model_signature=problem.signature,
        mesh_sha256=problem.spheres.geometry.assets,
        canonical_collision_signature=collision_signature(ET.tostring(tree, encoding='unicode')))
    from uwa_cell_tasks.minimal_snapshot import observe as shared_snapshot
    observation = shared_snapshot()
    if observation.get('model_signature') != problem.signature:
        raise ValueError('Shared C++ collision model differs from the observation planning model')
    records = {}
    start = {j: 0. for names in problem.names.values() for j in names}
    for rid in ROBOT_IDS:
        sample = observation['arms'][rid]['samples'][-1]
        records[rid] = dict(q=sample['actual_q'], v=sample.get('actual_qd', [0.] * 6),
                            device_stamp=sample['device_timestamp_s'],
                            received=sample['received_monotonic_s'])
        start.update(zip(joint_names(rid), sample['actual_q']))
    dump(output / 'snapshot.json', dict(schema_version=1, execution_mode='hardware', start=start,
        source_records=records, hardware_binding=problem.binding, protection_backend='minimal',
        source='Shared C++ actual joint snapshot; no stationarity or native-mode test',
        area_session=status['session_id'],
        **({'speed_percent': speed_percent} if speed_percent is not None else {}),
        tool_policy='unobserved fingers: full opening envelope; zero is a model coordinate'))
    dump(output / 'model-context.json', context)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    observe(parser.parse_args().output)
