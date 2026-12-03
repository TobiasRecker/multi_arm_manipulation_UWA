"""Bind a qualified drawing continuation to its frozen controller groups and preview."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from prepare_carton_drawing_1to1_review import (
    DEFAULT_HW_CONFIG, DEFAULT_INVENTORY, build_preview_urdf, sha256_file, verify_hardware_package,
)
from return_home_model import model_identity
from uwa_cell_description.configuration import joint_names
from uwa_cell_motion.common import config
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_tasks.reviewed_carton import check_boundaries


def build(package, snapshot, speed_percent):
    with TemporaryDirectory(prefix='drawing-dispatch-') as directory:
        problem = HardwareProblem(Path(directory), config(DEFAULT_HW_CONFIG), DEFAULT_INVENTORY)
        identity = model_identity(problem)
        if snapshot['model_identity'] != identity:
            raise ValueError('The N100 and ROSmini collision models differ.')
        proof, groups, start, end, proof_sha, phase_sha = verify_hardware_package(package, problem)
        bound = proof['bound_held_run']
        if not bound or not proof['continuation'] or groups[-1]['phase'] != 'return_box':
            raise ValueError('Expected a held carton continuation ending in the upright working pose.')
        preview_urdf = build_preview_urdf(problem, package, groups, proof)
    root = ET.fromstring(preview_urdf)
    tip = ET.SubElement(root.find("link[@name='left_rear_tool0']"), 'visual', name='virtual_drawing_tip')
    ET.SubElement(tip, 'origin', xyz=f"0 0 {proof['pen_length_m']}")
    ET.SubElement(ET.SubElement(tip, 'geometry'), 'sphere', radius='.004')
    ET.SubElement(ET.SubElement(tip, 'material', name='virtual_drawing_tip'), 'color', rgba='0 0.9 1 1')
    preview_urdf = ET.tostring(root, encoding='unicode')
    parked_names = joint_names('left_front')
    for group in groups:
        parked = group['trajectories'].pop('left_front')
        for point in parked['points']:
            if (any(abs(q - start[j]) > 1e-10 for j, q in zip(parked_names, point['positions']))
                    or any(abs(x) > 1e-10 for x in point['velocities'] + point['accelerations'])):
                raise ValueError('Left front must stay parked throughout the drawing continuation.')
        group['arms'].remove('left_front')
    arms = ['left_rear', 'right_front', 'right_rear']
    check_boundaries(dict(start=start, groups=groups), start, end, arms)
    lift_proof = Path(bound['run_dir']) / 'plan/weigh-plan/proof.json'
    if sha256_file(lift_proof) != bound['weigh_proof_sha256']:
        raise ValueError('The held carton lift proof changed after drawing qualification.')
    jaws = json.loads(lift_proof.read_bytes())['nominal_contact_joints']
    preview = dict(start=dict(start, **jaws), groups=groups, robot_description=preview_urdf,
                   duration_s=proof['total_duration_s'])
    return dict(version=1, kind='carton_drawing_continuation', physical_tool=False, model_identity=identity,
                speed_percent=speed_percent, start=start, end=end, phases=groups, preview=preview,
                duration_s=proof['total_duration_s'], grasp_binding=bound,
                qualification_sha256=proof_sha, phase_sha256=phase_sha)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--snapshot', type=Path, required=True)
    parser.add_argument('--speed-percent', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plan = build(args.package, json.loads(args.snapshot.read_bytes()), args.speed_percent)
    args.output.write_text(json.dumps(plan, allow_nan=False) + '\n')
