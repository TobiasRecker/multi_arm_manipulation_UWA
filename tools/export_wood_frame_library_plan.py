#!/usr/bin/env python3
"""Publish the archived wood assembly with its two audited adaptive phases."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from compare_wood_frame_ik_sampling import (
    FIXED_KNOTS, HOLDERS, RecordedWoodPhase, WoodModel, load_recording, model_scene, sha256,
)
from uwa_cell_motion.adaptive_ik import sample_adaptive_ik
from uwa_cell_tasks.contact_drawing import controller_spline
from uwa_cell_tasks.core import configuration, seal, write_json


def promoted_plan(archive):
    plan, description, layout, _ = load_recording(archive)
    phases = []
    audit = dict(plan['audit'])
    checked = {}
    with TemporaryDirectory(prefix='wood-library-') as directory:
        model = WoodModel(Path(directory), description, layout, model_scene(plan['scene']))
        config_path = (Path(__file__).resolve().parents[1] / 'uwa_cell_tasks/config/carton_drawing_fast.yaml')
        cfg = configuration(config_path)
        limits = tuple(cfg[key] for key in ('joint_velocity_rad_s', 'joint_acceleration_rad_s2', 'joint_jerk_rad_s3'))
        if list(model.names) != plan['joint_names']:
            raise ValueError('The archived controller joint names differ from the model')
        for entry in plan['phases']:
            if entry['id'] not in FIXED_KNOTS:
                phases.append(entry)
                continue
            phase = RecordedWoodPhase(model, entry, plan['grasp']['object_to_tcp'])
            samples = sample_adaptive_ik(phase.start, phase.solve, phase.tangent, phase.accepts_interpolation)
            proof = phase.audit(samples, limits)
            rows = [phase.row(s, q) for s, q in zip(samples.progress, samples.joints, strict=True)]
            rows[0], rows[-1] = phase.begin.copy(), phase.end.copy()
            times, values, _, _ = controller_spline(np.asarray(rows).tolist(), samples.progress, limits, entry['id'])
            poses = [
                (model.chains[HOLDERS[0]].forward(model.state(row, phase.finger)) @ phase.inverse[HOLDERS[0]]
                 if phase.carrying else model.scene['beam']['target_pose'])
                for row in values[:, 0]
            ]
            phases.append(dict(entry, time_s=times, positions=values[:, 0], velocities=values[:, 1],
                               accelerations=values[:, 2], beam_poses=poses, gripper_positions=[phase.finger] * len(times)))
            audit['samples'] += proof['model_checks'] - (2 * len(entry['time_s']) - 1)
            audit['max_grasp_position_error_m'] = max(audit['max_grasp_position_error_m'], proof['max_closure_m'])
            audit['max_grasp_angle_error_rad'] = max(audit['max_grasp_angle_error_rad'], proof['max_closure_rad'])
            if phase.carrying:
                audit['three_arm_overlap_s'] = proof['three_arm_overlap_s']
            checked[entry['id']] = dict(proof, ik_requests=samples.ik_calls)
    for first, following in zip(phases, phases[1:]):
        if not np.allclose(first['positions'][-1], following['positions'][0], atol=1e-9, rtol=0):
            raise ValueError(f"{first['id']} does not join {following['id']}")
        if not np.allclose(first['beam_poses'][-1], following['beam_poses'][0], atol=1e-8, rtol=0):
            raise ValueError(f"{first['id']} loses the workpiece at its join")
        if abs(first['gripper_positions'][-1] - following['gripper_positions'][0]) > 1e-9:
            raise ValueError(f"{first['id']} changes gripper position at its join")
    audit['model_duration_s'] = sum(float(entry['time_s'][-1]) for entry in phases)
    return seal(dict(plan, phases=phases, audit=audit,
                     promotion=dict(source_plan_sha256=plan['sha256'], adaptive_phases=checked,
                                    profile_sha256=sha256(config_path.read_bytes()), model_only=True)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.archive.resolve()):
        parser.error('write the published plan outside the archive')
    plan = promoted_plan(args.archive)
    write_json(args.output, plan)
    print(f"{len(plan['phases'])} phases, {plan['audit']['model_duration_s']:.6f} s, {plan['sha256']}")


if __name__ == '__main__':
    main()
