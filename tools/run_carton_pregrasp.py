#!/usr/bin/env python3
"""Explicit unloaded RF-then-RR approach; no entry, fingers or loaded motion."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from uwa_cell_tasks.hardware_carton_approach import checked_problem
from uwa_cell_tasks.minimal_reviewed_execution import run_bundle
from uwa_cell_tasks.reviewed_carton import (
    add_review_arguments, check_review_arguments, carton_representation, check_boundaries,
    compile_groups, file_hash, preview_model, retime, speed_envelope, write_bundle,
)
from uwa_cell_motion.common import joint_names, dump, arm_velocity_limit
from uwa_cell_motion.hardware_state import require_domain, signature
from uwa_cell_gazebo.charuco_views import Chain

REPO = Path(__file__).resolve().parents[1]


def reviewed_command(args, phase, problem, source, start, end, selected, make_parts, output, report,
                     binding, scene, end_phase, extra_collision=None):
    from prepare_carton_open_entry import shell_boxes
    if args.execute and not args.reviewed:
        tcp = args.tcp_speed_m_s or .25/3
        envelope = speed_envelope(problem, selected, args.command_velocity, tcp)
        parts = {arm: [retime(part, arm, envelope) for part in trajectories]
                 for arm, trajectories in make_parts().items()}
        groups, attempts = compile_groups(problem, start, parts, args.command_velocity, extra_collision)
        bundle = dict(phase=phase, groups=groups, joint_limit_rad_s=args.command_velocity,
                      tcp_limit_m_s=tcp, coordination_attempts=attempts)
        return run_bundle(problem, bundle, args, output, report, end_phase=end_phase)
    if args.prepare_reviewed:
        started = time.monotonic()
        envelope = speed_envelope(problem, selected, args.command_velocity, args.tcp_speed_m_s)
        parts = {arm: [retime(part, arm, envelope) for part in trajectories]
                 for arm, trajectories in make_parts().items()}
        groups, attempts = compile_groups(problem, start, parts, args.command_velocity, extra_collision)
        for group in groups:
            for arm, trajectory in group['trajectories'].items():
                envelope.check_trajectory(arm, trajectory['points'])
        check_boundaries(dict(start=start, groups=groups), start, end, selected)
        preview = preview_model(problem, output)
        carton = carton_representation(binding, scene, shell_boxes)
        write_bundle(args.prepare_reviewed, phase, problem, start, groups, attempts, source, preview,
                     carton, args.command_velocity, args.tcp_speed_m_s, REPO/'tools')
        report.update(success=True, phase='PREPARED_FOR_REVIEW', reviewed_bundle=str(args.prepare_reviewed),
                      reviewed_sha256=file_hash(args.prepare_reviewed), preparation_s=time.monotonic()-started,
                      duration_s=sum(g['duration_s'] for g in groups), coordination=[g['arms'] for g in groups],
                      coordination_attempts=attempts)
        dump(output/'result.json', report)
        return 0
    raise ValueError('Hardware execution uses the reviewed minimal bundle path (--execute)')


def main(argv=None, *, prechecked_problem=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--evidence', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--inventory', type=Path, default=REPO/'config/hardware_inventory.yaml')
    p.add_argument('--command-velocity', type=float, default=.1)
    p.add_argument('--arm', choices=['right_front','right_rear'], help='One unloaded phase only; default both serially')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--reset-unloaded', action='store_true')
    p.add_argument('--start-ros-programs', action='store_true', help='Explicit one-time unloaded ROS startup after geometry compilation, under all four holds; no native safety acknowledgement')
    add_review_arguments(p)
    args = p.parse_args(argv)
    check_review_arguments(p,args)
    if not (args.prepare_reviewed or args.reviewed) and args.tcp_speed_m_s is not None:
        p.error('Configurable TCP speed requires the reviewed approach')
    if args.execute and not args.reset_unloaded: p.error('Explicit --reset-unloaded required for this unloaded commissioning sequence')
    if args.start_ros_programs and not args.execute:p.error('--start-ros-programs requires --execute')
    root = args.output.resolve(); root.mkdir(parents=True, exist_ok=False)
    if args.execute and args.reviewed:
        from uwa_cell_tasks.minimal_reviewed_execution import lightweight_reviewed_problem, run_bundle as minimal_run_bundle
        evidence_dir = args.evidence.resolve()
        evidence = json.loads((evidence_dir/'evidence.json').read_text())
        if (evidence.get('artifact_type') != 'offline_hardware_pregrasp_evidence' or
            evidence.get('executable') is not False or evidence.get('hardware_plan') is not False or
            evidence.get('status') != 'GEOMETRIC_PATH_FOUND' or not evidence.get('saved_start_valid')):
            raise ValueError('Successful non-executable offline pregrasp evidence required')
        problem, lightweight_bundle = lightweight_reviewed_problem(
            args.reviewed, args.reviewed_sha256, 'high', args.evidence/'evidence.json',
            evidence['configuration'], args.inventory, REPO/'tools')
        problem.pregrasp_evidence = evidence
        problem.supplemental_signature = evidence['model_signature']
    elif prechecked_problem is not None:
        base_problem, carton_problem = prechecked_problem
        evidence = json.loads((args.evidence.resolve()/'evidence.json').read_text())
        problem = copy.copy(base_problem)
        problem.base_collision = base_problem.collision
        problem.collision = carton_problem.collision
        problem.spheres = carton_problem.spheres
        problem.supplemental_signature = evidence['model_signature']
        problem.pregrasp_evidence = evidence
    else:
        problem = checked_problem(root/'model', args.evidence, args.inventory, command_velocity=args.command_velocity)
    model_scene_build_s = time.monotonic()-model_started
    evidence = problem.pregrasp_evidence; path = evidence['path']; expected = dict(evidence['saved_start'])
    binding=json.loads(Path(evidence['inputs']['object_pose']['path']).read_text())
    anchor=Chain(problem.original_description,'world','right_front_base_link').forward({})
    if binding.get('binding_kind')=='per_arm_camera':
        from uwa_cell_tasks.hardware_registration import validate_per_arm_binding
        validate_per_arm_binding(problem.original_description,binding)
        if not np.allclose(binding['T_world_object_candidate'],evidence['world_object_candidate'],atol=1e-9,rtol=0):
            raise ValueError('Carton obstacle and per-arm camera binding differ')
    elif ('T_world_anchor_current' not in binding or
        not np.allclose(binding['T_world_anchor_current'],anchor,atol=1e-9,rtol=0) or
        not np.allclose(binding['T_world_object_candidate'],evidence['world_object_candidate'],atol=1e-9,rtol=0)):
        raise ValueError('Object pose must explicitly use the current right-front model anchor; old frozen world pose is not an execution target')
    selected=[args.arm] if args.arm else ['right_front','right_rear']
    reviewed=bool(args.prepare_reviewed or args.reviewed or args.execute)
    if path['kind'] not in ('serial_direct','simultaneous_direct') and not (path['kind']in ('single_arm_via_upright','rrt_detour')and (len(selected)==1 or reviewed)):
        raise ValueError('Expected direct or explicitly checked single-arm upright pregrasp path')
    if not args.reviewed and any(not 0<args.command_velocity<=arm_velocity_limit(problem.cfg,r) for r in selected):
        raise ValueError('Command speed must not exceed a selected arm cap')
    required_names=[j for r in selected for j in joint_names(r)]
    if path['joint_names']!=required_names or len(path['waypoints'][-1])!=len(required_names) or not np.isfinite(path['waypoints'][-1]).all():
        raise ValueError('Exactly the selected unloaded six-joint endpoints required')
    end=dict(zip(path['joint_names'],path['waypoints'][-1]))
    # Only a high pregrasp, not contact insertion, is permitted by this runner.
    for goal in evidence['goals'].values():
        pre = np.asarray(goal['tool0_pregrasp']); entry = np.asarray(goal['theoretical_tool0_entry'])
        if not np.allclose(pre[:3, :3], entry[:3, :3]) or not np.allclose((pre-entry)[:2, 3], 0) or pre[2, 3]-entry[2, 3] < .149:
            raise ValueError('First unloaded physical approach requires >=150mm vertical pregrasp')
    for arm in selected:
        actual=Chain(problem.original_description,'world',arm+'_tool0').forward(dict(expected,**end))
        wanted=np.asarray(evidence['goals'][arm]['tool0_pregrasp'])
        if (np.linalg.norm(actual[:3,3]-wanted[:3,3])>1e-4 or
            Rotation.from_matrix(actual[:3,:3]@wanted[:3,:3].T).magnitude()>1e-4):
            raise ValueError('Saved joint endpoint does not match the high pregrasp frame')
    report = dict(hardware_signature=signature(problem,'hardware'),success=False, phase='OFFLINE_CHECK', arm_commands=[], finger_commands=[],
                  loaded_motion=False, command_velocity_rad_s=args.command_velocity,
                  segments=[],
                  base_guard_signature=problem.signature, supplemental_object_signature=problem.supplemental_signature)
    record = root/'result.json'
    def save():dump(record, report)
    save()
    if reviewed:
        if lightweight_bundle is not None:
            check_boundaries(lightweight_bundle, expected, dict(expected, **end), selected)
            return minimal_run_bundle(problem, lightweight_bundle, args, root, report,
                                      end_phase='AT_HIGH_PREGRASP_HELD_NO_CONTACT')
        from run_carton_open_entry import timed_primitive
        from uwa_cell_motion.carton_paths import joint_segment
        def parts():
            result={}
            for arm in selected:
                indexes=[path['joint_names'].index(j) for j in joint_names(arm)]
                vertices=np.asarray(path['waypoints'])[:,indexes]
                moves=[(a,b) for a,b in zip(vertices,vertices[1:]) if np.max(abs(a-b))>1e-12]
                if moves:
                    result[arm]=[timed_primitive(joint_segment(a,b),a,args.command_velocity,
                                                 problem.cfg['acceleration_limit_rad_s2']) for a,b in moves]
                else:
                    # A timed constant command retains the participating arm in the group.
                    point=dict(positions=vertices[0].tolist(),velocities=[0.]*6,accelerations=[0.]*6)
                    result[arm]=[dict(duration_s=.1,waypoints=vertices[[0,-1]].tolist(),
                                      points=[dict(point,time=0.),dict(point,time=.1)])]
            return result
        scene=json.loads(Path(evidence['inputs']['contact_scene']['path']).read_text())
        return reviewed_command(args,'high',problem,args.evidence/'evidence.json',expected,dict(expected,**end),selected,parts,root,
                                report,binding,scene,'AT_HIGH_PREGRASP_HELD_NO_CONTACT')
    for index, arm in enumerate(selected):
        request = problem.normalize(dict(start=expected, goals={arm:[end[j] for j in joint_names(arm)]}))
        initial = [expected[j] for j in joint_names(arm)]
        geometric_path=path['waypoints'] if path['kind']in ('single_arm_via_upright','rrt_detour')else [initial,request['target']]
        if not all(problem.edge(request,a,b)for a,b in zip(geometric_path,geometric_path[1:])):raise ValueError('Fresh full-cell path verification failed')
        trajectory=problem.time_parameterize(request,geometric_path)
        planned=root/(arm+'-planned-trajectory.json')
        dump(planned,dict(executable=False,hardware_plan=False,request=request,trajectory=trajectory,
                          supplemental_object_signature=problem.supplemental_signature))
        report['segments'].append(dict(arm=arm, request=request, geometric_path=geometric_path,
            planned_trajectory=str(planned),nominal_duration_s=trajectory['duration_s'],executed=False))
        expected.update(zip(joint_names(arm), request['target']))
    report.update(success=True, phase='OFFLINE_CHECKED_NOT_EXECUTED'); save(); return 0


if __name__ == '__main__':raise SystemExit(main())
