#!/usr/bin/env python3
"""Prepare a current carton review with exact saved controller groups offline."""

import argparse
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
import time
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from run_carton_cycle import REPO, Workflow, atomic_json, prepare_approach, resolve_recipe, task_components
from carton_trajectory_catalog import TrajectoryCatalog, trajectory_sha256
from prepare_carton_pregrasp import fingerprint, targets
from prepare_carton_open_entry import shell_boxes
from run_carton_open_entry import timed_primitive
from uwa_cell_calibration.model import CollisionModel, set_origin
from match_cooperative_handling.rigid_object import rigid
from uwa_cell_control.parallel_scan import collision_signature
from uwa_cell_control.scan_separation import mesh_vertices
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.carton_paths import joint_segment, solve_near
from uwa_cell_motion.common import config, joint_names
from uwa_cell_motion.geometry import SphereModel, aabb_separated, sphere_aabb
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_tasks.hardware_carton_approach import open_carton_collision
from uwa_cell_tasks.hardware_posture import branch_allowed
from uwa_cell_tasks.hardware_registration import validate_per_arm_binding
from uwa_cell_tasks.motion_review import START_PERCENT, caps, percent
from uwa_cell_tasks.timing import retime_trajectory_group, timing_efficiency
from uwa_cell_tasks.reviewed_carton import (
    ARMS, START_TOLERANCE, TRACKING_TOLERANCE, _joint_boxes, carton_representation,
    center_radii, check_boundaries, checker_identity, compile_groups, file_hash, preview_model,
    prove_group, retime, speed_envelope, write_bundle,
)


INVENTORY = REPO / 'config/hardware_inventory.yaml'
CONFIG = REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'


def read(path):
    return json.loads(Path(path).read_bytes())


def bound_read(receipt):
    raw = Path(receipt['path']).read_bytes()
    if sha256(raw).hexdigest() != receipt['sha256']:
        raise ValueError('Saved source changed')
    return json.loads(raw)


def load_reference(ref, phase, speed, tcp):
    bundle = bound_read(ref['source'])
    evidence = ref['context']['evidence']
    original_plan = bound_read(evidence)
    if (bundle['schema_version'] != 2 or bundle['phase'] != phase
            or bundle['source_sha256'] != evidence['sha256']
            or bundle['joint_limit_rad_s'] != speed or bundle['tcp_limit_m_s'] != tcp
            or trajectory_sha256(bundle['groups']) != ref['trajectory_sha256']):
        raise ValueError('Saved controller data, task source or configured speed differs')
    return bundle, original_plan


def snapshot(problem, observations):
    start = {}
    minimal = observations.get('protection_backend') == 'minimal'
    for arm, names in problem.names.items():
        obs = observations['arms'][arm]
        if not obs['samples'] or (not minimal and obs.get('stationary_observed') is not True):
            raise ValueError('Saved stationary state unavailable: ' + arm)
        sample = obs['samples'][-1]
        if not minimal and (sample['robot_mode'], sample['safety_mode'], sample['runtime_state']) not in {
                (7, 1, 1), (7, 1, 2)}:
            raise ValueError('Saved native state unsuitable: ' + arm)
        q = np.asarray(sample['actual_q'])
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('Malformed saved joints: ' + arm)
        start.update(zip(names[:6], q))
        start.update({j: 0. for j in names[6:]})
    return start


def mesh_file(uri):
    location = urlsplit(uri)
    if location.scheme != 'file' or location.netloc:
        raise ValueError('Expected a local collision mesh')
    return Path(unquote(location.path))


def high_scene(out, problem, binding, scene, need_open, actual):
    root = ET.fromstring(problem.description)
    pose = rigid(binding['T_world_object_candidate'])
    poses = dict.fromkeys(ARMS, pose)
    if binding.get('binding_kind') == 'per_arm_camera':
        poses = {arm: np.asarray(transform) for arm, transform in
                 validate_per_arm_binding(problem.original_description, binding).items()}
    else:
        anchor = Chain(problem.original_description, 'world', 'right_front_base_link').forward({})
        if not np.allclose(binding['T_world_anchor_current'], anchor, atol=1e-9, rtol=0):
            raise ValueError('Current carton localization uses a different cell anchor')
    for index, transform in enumerate(poses.values()):
        suffix = ('_' + str(index)) if index else ''
        name = 'pregrasp_carton_static' + suffix
        link = ET.SubElement(root, 'link', name=name)
        for shape in scene['shapes']:
            uri = shape['uri']
            if file_hash(mesh_file(uri)) != shape['sha256']:
                raise ValueError('Carton collision mesh changed')
            collision = ET.SubElement(link, 'collision')
            ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh', filename=uri)
        joint = ET.SubElement(root, 'joint', name='pregrasp_carton_anchor' + suffix, type='fixed')
        ET.SubElement(joint, 'parent', link='world')
        ET.SubElement(joint, 'child', link=name)
        set_origin(joint, transform)
    description = ET.tostring(root, encoding='unicode')
    problem.base_collision = problem.collision
    collision = CollisionModel(description, out / 'moveit')
    with (out / 'moveit/robot.srdf').open() as file:
        srdf = ET.parse(file).getroot()
    for item in ET.parse(problem.directory / 'moveit/robot.srdf').findall('disable_collisions'):
        collision.scene.allowed_collision_matrix.set_entry(item.get('link1'), item.get('link2'), True)
        srdf.append(item)
    ET.ElementTree(srdf).write(out / 'moveit/robot.srdf', encoding='unicode')
    # The staged binding hashes the exact same XML string written by the legacy planner.
    (out / 'moveit/robot.urdf').write_text(description)
    if need_open or not collision.check(actual)[0]:
        collision, meshes = open_carton_collision(problem, description, out / 'open-carton-moveit')
    else:
        meshes = None
    if not collision.check(actual)[0]:
        raise ValueError('Current measured start collides with the carton or cell')
    problem.collision = collision
    return poses, meshes, collision_signature(description)


def scene_scope(problem, binding, scene, inputs, checker, speed, tcp, open_meshes):
    base = ET.fromstring(problem.description)
    meshes = {n.get('filename'): file_hash(mesh_file(n.get('filename')))
              for n in base.findall('./link/collision/geometry/mesh')}
    return dict(checker_sha256=checker['sha256'], proof_implementation_sha256=file_hash(__file__),
                hardware_binding=problem.binding, model_signature=problem.signature,
                collision_meshes=meshes, allowed_pairs_sha256=file_hash(problem.directory / 'moveit/robot.srdf'),
                speed_rad_s=speed, tcp_m_s=tcp, open_task_meshes=open_meshes,
                contact_design_sha256=inputs['contact_design']['sha256'],
                carton_shapes=[s['sha256'] for s in scene['shapes']],
                object_frames=binding.get('world_object_by_arm', {}),
                object_pose=binding['T_world_object_candidate'])


def carton_box(poses, scene):
    points = np.concatenate([mesh_vertices(mesh_file(s['uri'])) for s in scene['shapes']])
    world = np.concatenate([points @ T[:3, :3].T + T[:3, 3] for T in map(np.asarray, poses.values())])
    return np.array([np.nextafter(world.min(axis=0), -np.inf), np.nextafter(world.max(axis=0), np.inf)])


def sweep_boxes(problem, group, open_task):
    """AABBs over the complete body volumes and each controller Bernstein interval."""
    geometry = problem.spheres
    if open_task:
        # The task-specific FCL scene checks the carton against the verified
        # open tool; the original proof still covers all openings vs the cell.
        if not hasattr(problem, 'reuse_task_spheres'):
            problem.reuse_task_spheres = SphereModel(problem.collision.carton.description,
                problem.names, problem.cfg['sphere_spacing_m'])
        geometry = problem.reuse_task_spheres
    boxes = {}
    for arm in problem.names:
        state = dict(group['start'])
        names = joint_names(arm)
        q = np.array([state[name] for name in names])
        trajectory = group['trajectories'].get(arm)
        intervals = _joint_boxes(trajectory, problem.cfg['joint_check_step_rad']) if trajectory else [(q, q, q)]
        radii = center_radii(geometry, arm)
        links = np.asarray(geometry.links[arm])
        members = [links == link for link in dict.fromkeys(links)]
        intervals_boxes = []
        for anchor, lo, hi in intervals:
            state.update(zip(names, anchor))
            world, _ = geometry.planning_world(state)
            expansion = radii @ (np.maximum(anchor - lo, hi - anchor) + TRACKING_TOLERANCE)
            total = geometry.radii[arm] + expansion
            intervals_boxes.extend(sphere_aabb(world[arm][member], total[member]) for member in members)
        boxes[arm] = np.asarray(intervals_boxes).tolist()
    return boxes


def same_scope(first, second):
    pose_keys = {'object_frames', 'object_pose'}
    return {k: v for k, v in first.items() if k not in pose_keys} == {
        k: v for k, v in second.items() if k not in pose_keys}


def sweep_clear(boxes, object_box, members):
    if set(boxes) != set(members):
        return False
    for boxes_by_arm in boxes.values():
        bounds = np.asarray(boxes_by_arm)
        if (bounds.ndim != 3 or bounds.shape[1:] != (2, 3) or not len(bounds)
                or not np.isfinite(bounds).all() or np.any(bounds[:, 0] > bounds[:, 1])
                or not all(aabb_separated(box, object_box, 0.) for box in bounds)):
            return False
    return True


def end_state(group):
    result = dict(group['start'])
    if set(group['arms']) != set(ARMS) or set(group['trajectories']) != set(ARMS):
        raise ValueError('Saved high group does not move both right arms together')
    for arm, trajectory in group['trajectories'].items():
        for point in (trajectory['points'][0], trajectory['points'][-1]):
            if any(np.max(np.abs(point[key])) > 1e-9 for key in ('velocities', 'accelerations')):
                raise ValueError('Saved group does not end and start at rest')
        result.update(zip(joint_names(arm), trajectory['points'][-1]['positions'], strict=True))
    return result


def _retime_reused_group(problem, group, speed, *, tcp=None, scope=None):
    """Feed an unnecessarily slow reused group through the shared TOPP retime.

    Probe/approach/retreat groups keep their reviewed contact timing. Anything
    that cannot be certified against the current cell is returned unchanged so
    existing reuse certificates stay valid.
    """
    trajectories = group.get('trajectories')
    if not isinstance(trajectories, dict) or not trajectories:
        return group, None, False
    if str(group.get('phase', '')).startswith(('probe_', 'approach_', 'retreat_', 'reverse_')):
        return group, None, False
    if any(not isinstance(tr, dict) or not tr.get('points') for tr in trajectories.values()):
        return group, None, False
    tcp_limit = float(tcp if tcp is not None else .25 * float(speed) / .3)
    try:
        envelope = speed_envelope(problem, list(trajectories), float(speed), tcp_limit)
    except (AttributeError, KeyError, TypeError, ValueError):
        return group, None, False
    eff = timing_efficiency(trajectories, float(speed), duration_s=group.get('duration_s'),
                            envelope=envelope)
    if not eff['slow_warning']:
        return group, eff, False
    acc_lim = float(problem.cfg['acceleration_limit_rad_s2'])
    jerk_lim = float(problem.cfg.get('jerk_limit_rad_s3', 2.0))
    new_trajs, eff_new, retimed = retime_trajectory_group(
        trajectories, (float(speed), acc_lim, jerk_lim), envelope=envelope)
    if not retimed:
        return group, eff, False
    proof, error = prove_group(problem, group['start'], new_trajs, float(speed))
    if error:
        return group, eff, False
    duration = max(float(tr['duration_s']) for tr in new_trajs.values())
    group = dict(group, trajectories=new_trajs, duration_s=duration)
    proof = dict(proof, timing_efficiency=eff_new)
    if isinstance(scope, dict):
        proof['reusable_high'] = dict(
            command_sha256=trajectory_sha256([group]), scope=scope,
            sweep=sweep_boxes(problem, group, scope.get('open_task_meshes') is not None))
    return dict(group, proof=proof), eff_new, True


def qualify_prefix(problem, group, scope, box, speed):
    tcp = scope.get('tcp_m_s') if isinstance(scope, dict) else None
    group, _, retimed = _retime_reused_group(problem, group, speed, tcp=tcp, scope=scope)
    envelope = speed_envelope(problem, ARMS, speed)
    eff = timing_efficiency(group['trajectories'], speed, duration_s=group.get('duration_s'), envelope=envelope)
    if (eff['slow_warning'] and not str(group.get('phase', '')).startswith(('probe_', 'approach_', 'retreat_', 'reverse_'))):
        acc_lim = float(problem.cfg['acceleration_limit_rad_s2'])
        jerk_lim = float(problem.cfg.get('jerk_limit_rad_s3', 2.0))
        new_trajs, eff_new, retimed = retime_trajectory_group(
            group['trajectories'], (float(speed), acc_lim, jerk_lim), envelope=envelope)
        if retimed:
            proof_retimed, err_retimed = prove_group(problem, group['start'], new_trajs, speed)
            if not err_retimed:
                duration = max(float(tr['duration_s']) for tr in new_trajs.values())
                group = dict(group, trajectories=new_trajs, duration_s=duration)
                command = trajectory_sha256([group])
                proof_retimed['timing_efficiency'] = eff_new
                proof_retimed['reusable_high'] = dict(
                    command_sha256=command, scope=scope,
                    sweep=sweep_boxes(problem, group, scope['open_task_meshes'] is not None))
                return dict(group, proof=proof_retimed), 'rechecked'
    command = trajectory_sha256([group])
    certificate = group['proof'].get('reusable_high', {})
    if (certificate.get('command_sha256') == command
            and same_scope(certificate.get('scope', {}), scope)
            and (certificate['scope'] == scope or sweep_clear(certificate['sweep'], box, problem.names))):
        # The current carton was unchanged or entirely outside every arm hull.
        proof = dict(group['proof'], reusable_high=dict(certificate, scope=scope))
        return dict(group, proof=proof), 'rechecked' if retimed else 'reused'
    proof, error = prove_group(problem, group['start'], group['trajectories'], speed)
    if error:
        raise ValueError('Saved high group rejected by current geometry: ' + error)
    proof['reusable_high'] = dict(command_sha256=command, scope=scope,
        sweep=sweep_boxes(problem, group, scope['open_task_meshes'] is not None))
    return dict(group, proof=proof), 'rechecked'


def connector(problem, junction, goals, design, envelope, speed):
    problem.chains = {a: Chain(problem.original_description, 'world', a + '_tool0') for a in ARMS}
    end = dict(junction)
    parts = {}
    for arm in ARMS:
        names = joint_names(arm)
        target = np.asarray(goals[arm]['tool0_pregrasp'])
        start = [junction[name] for name in names]
        actual = problem.chains[arm].forward(junction)
        error = (np.linalg.norm(actual[:3, 3] - target[:3, 3]),
                 Rotation.from_matrix(actual[:3, :3] @ target[:3, :3].T).magnitude())
        q = (start if max(error) <= 1e-7 else solve_near(problem, arm, junction, target, start).tolist())
        if not branch_allowed(q, design.get('elbow_signs', {}).get(arm)):
            raise ValueError('Saved connection cannot keep the required grasp branch')
        end.update(zip(names, q, strict=True))
        if q != start:
            parts[arm] = [retime(timed_primitive(joint_segment(start, q), start, speed,
                problem.cfg['acceleration_limit_rad_s2']), arm, envelope)]
        else:
            times = (0., .1)
            parts[arm] = [dict(joint_names=names, duration_s=times[-1], waypoints=[start, start],
                points=[dict(time=t, positions=start, velocities=[0.]*6, accelerations=[0.]*6) for t in times])]
    if end == junction:
        return [], end
    groups, _ = compile_groups(problem, junction, parts, speed)
    if any(set(group['arms']) != set(ARMS) for group in groups):
        raise ValueError('No checked parallel connector to the current high pose')
    return groups, end


def group_row(group, kind, ref=None):
    return dict(kind=kind, duration_s=group['duration_s'], trajectory_sha256=trajectory_sha256([group]),
                **({'reference_run': ref['run_id'], 'reference_status': ref['status']} if ref else {}))


def _pose_distance(ref, target_pose):
    """Maximum grasp-wall midpoint displacement (m) between saved and target carton poses."""
    if not isinstance(ref, dict):
        return float('inf')
    poses = ref.get('poses') or ()
    if not poses:
        return float('inf')
    try:
        saved = rigid(poses[0])
        target = rigid(target_pose)
    except (KeyError, TypeError, ValueError):
        return float('inf')
    # Measure displacement at both end-wall grasp midpoints (origin is bottom corner).
    walls = np.array([[0.0, 0.171, 0.0], [0.404, 0.171, 0.0]], dtype=float)
    saved_walls = walls @ saved[:3, :3].T + saved[:3, 3]
    target_walls = walls @ target[:3, :3].T + target[:3, 3]
    wall_shift_m = float(np.max(np.linalg.norm(saved_walls - target_walls, axis=1)))
    rotation_rad = float(Rotation.from_matrix(saved[:3, :3].T @ target[:3, :3]).magnitude())
    return wall_shift_m + 0.05 * rotation_rad


def saved_prefixes(candidates, target_pose=None):
    """Order saved prefixes: spatially closest carton pose first (if given), then longest prefix."""
    prefixes = []
    for ref, nominal, groups, _ in candidates:
        distance = _pose_distance(ref, target_pose) if target_pose is not None else 0.
        duration = 0.
        for count, group in enumerate(groups, start=1):
            duration += group['duration_s']
            prefixes.append((distance, duration, ref, nominal, groups[:count]))
    if target_pose is None:
        prefixes.sort(key=lambda item: item[1], reverse=True)
    else:
        prefixes.sort(key=lambda item: (round(item[0], 9), -item[1]))
    return [(duration, ref, nominal, groups) for _, duration, ref, nominal, groups in prefixes]


def freeze_high(flow, groups, problem, evidence, joint, tcp):
    out = flow.out
    target = out / 'review-high.json'
    prepared = out / 'prepared-high'
    prepared.mkdir()
    source = out / 'high-plan/evidence.json'
    preview = preview_model(problem, prepared)
    write_bundle(target, 'high', problem, evidence['saved_start'], groups, [], source, preview,
                 carton_representation(read(evidence['inputs']['object_pose']['path']),
                                       read(evidence['inputs']['contact_scene']['path']), shell_boxes),
                 joint, tcp, REPO / 'tools')
    atomic_json(prepared / 'result.json', dict(success=True, phase='PREPARED_FOR_REVIEW',
                reviewed_sha256=file_hash(target), coordination=[g['arms'] for g in groups],
                duration_s=sum(g['duration_s'] for g in groups)))


def prepare_reused_high(flow, args, recipe, pregrasp, refs, joint, tcp, rejected):
    high = flow.out / 'high-plan'
    high.mkdir()
    inputs = {name: fingerprint(path) for name, path in dict(
        observations=args.observations, object_pose=args.object_pose,
        contact_design=recipe / 'contacts.json', contact_scene=recipe / 'scene.json',
        config=args.config, inventory=INVENTORY).items()}
    binding, scene = (bound_read(inputs[k]) for k in ('object_pose', 'contact_scene'))
    if scene['asset_id'] != 'carton_avocado_v1':
        raise ValueError('Unexpected carton asset')
    design = bound_read(inputs['contact_design'])['candidate']
    problem = HardwareProblem(high / 'model', config(args.config), INVENTORY)
    actual = snapshot(problem, bound_read(inputs['observations']))
    checker = checker_identity(REPO / 'tools')
    candidates = []
    for ref in refs:
        try:
            bundle, old = load_reference(ref, 'high', joint, tcp)
            nominal = bundle['start']
            if set(nominal) != set(actual) or not all(abs(nominal[k]-v) <= START_TOLERANCE for k, v in actual.items()):
                raise ValueError('Saved start does not match all four measured arm states')
            parallel_prefix = []
            for group in bundle['groups']:
                if set(group['arms']) != set(ARMS):
                    break
                parallel_prefix.append(group)
            if not parallel_prefix:
                raise ValueError('Saved high motion has no parallel prefix')
            candidates.append((ref, nominal, parallel_prefix, old))
        except (KeyError, OSError, TypeError, ValueError) as error:
            rejected.append(dict(reference_run=ref['run_id'], reason=str(error)))
    if not candidates:
        return None
    # If an eligible archive required verified open jaws, retain that stricter
    # task assumption for all candidates tested against this current scene.
    poses, open_meshes, model = high_scene(high, problem, binding, scene,
        any(old.get('open_right_grippers_required') for _, _, _, old in candidates), actual)
    goal_frames = {arm: targets(problem.original_description, design['contacts'], pose, pregrasp,
        object_to_tool0=design.get('object_to_tool0'))[arm] for arm, pose in poses.items()}
    scope = scene_scope(problem, binding, scene, inputs, checker, joint, tcp, open_meshes)
    object_box = carton_box(poses, scene)
    envelope = speed_envelope(problem, ARMS, joint, tcp)
    qualified_groups = {}
    target_pose = rigid(binding['T_world_object_candidate'])
    for _, ref, nominal, archive in saved_prefixes(candidates, target_pose=target_pose):
        try:
            junction = nominal
            prefix, rows, stops = [], [], [nominal]
            for group in archive:
                if group['start'] != junction:
                    raise ValueError('Saved nominal controller junction changed')
                junction = end_state(group)
                key = id(group)
                if key not in qualified_groups:
                    qualified_groups[key] = qualify_prefix(problem, group, scope, object_box, joint)
                qualified, kind = qualified_groups[key]
                prefix.append(qualified)
                rows.append(group_row(group, kind, ref))
                stops.append(junction)
            connector_groups, end = connector(problem, junction, goal_frames, design, envelope, joint)
            groups = prefix + connector_groups
            rows.extend(group_row(group, 'new') for group in connector_groups)
            check_boundaries(dict(start=nominal, groups=groups), nominal, end, ARMS)
            for group in groups:
                for arm, trajectory in group['trajectories'].items():
                    envelope.check_trajectory(arm, trajectory['points'])
        except (KeyError, OSError, TypeError, ValueError) as error:
            rejected.append(dict(reference_run=ref['run_id'], groups=len(archive), reason=str(error)))
            continue
        names = [j for arm in ARMS for j in joint_names(arm)]
        waypoints = [[state[j] for j in names] for state in (*stops, end)]
        evidence = dict(schema_version=1, artifact_type='offline_hardware_pregrasp_evidence',
            executable=False, hardware_plan=False, motion_ready=False, device_commands=[],
            status='GEOMETRIC_PATH_FOUND', saved_start_valid=True, saved_start=nominal,
            selected=list(ARMS), world_object_candidate=binding['T_world_object_candidate'], goals=goal_frames,
            attempts=[], open_right_grippers_required=open_meshes is not None,
            open_gripper_mesh_sha256=open_meshes, model_signature=model,
            mesh_sha256=problem.spheres.geometry.assets, thresholds=problem.thresholds(),
            configuration=problem.cfg, inputs=inputs, source=fingerprint(__file__),
            path=dict(kind='simultaneous_direct', joint_names=names, waypoints=waypoints))
        certificates = dict(groups=rows, actual_start=actual)
        evidence['trajectory_reuse'] = certificates
        atomic_json(high / 'evidence.json', evidence)
        atomic_json(flow.out / 'planned-high.json', dict(planned_only=True, segments=[dict(final_positions=end)]))
        freeze_high(flow, groups, problem, evidence, joint, tcp)
        return rows, scope
    return None


def prepare_entry(flow, refs, scope, joint, tcp, rejected):
    out = flow.out
    source = out / 'entry-plan/result.json'
    high = out / 'high-plan/evidence.json'
    current = read(high)
    start = read(out / 'planned-high.json')['segments'][-1]['final_positions']
    binding = bound_read(current['inputs']['object_pose'])
    scene = bound_read(current['inputs']['contact_scene'])
    for ref in refs:
        try:
            bundle, old = load_reference(ref, 'entry', joint, tcp)
            if (scope is None or scope != bundle.get('trajectory_reuse_scope')
                    or bundle['start'] != start or old.get('success') is not True):
                raise ValueError('Entry requires the same current scene, carton pose and high endpoint')
            check_boundaries(dict(start=start, groups=bundle['groups']), start, old['final_positions'], ARMS)
        except (KeyError, OSError, TypeError, ValueError) as error:
            rejected.append(dict(reference_run=ref['run_id'], reason=str(error)))
            continue
        old['inputs'] = {str(p): file_hash(p) for p in (
            high, out / 'planned-high.json', Path(current['inputs']['object_pose']['path']),
            Path(current['inputs']['contact_scene']['path']), REPO / 'tools/prepare_carton_open_entry.py')}
        source.parent.mkdir()
        atomic_json(source, old)
        prepared = out / 'prepared-entry'
        prepared.mkdir()
        problem = HardwareProblem(prepared / 'model', current['configuration'], INVENTORY)
        preview = preview_model(problem, prepared)
        target = out / 'review-entry.json'
        write_bundle(target, 'entry', problem, start, bundle['groups'], [], source, preview,
            carton_representation(binding, scene, shell_boxes), joint, tcp, REPO / 'tools')
        atomic_json(prepared / 'result.json', dict(success=True, phase='PREPARED_FOR_REVIEW',
            duration_s=sum(g['duration_s'] for g in bundle['groups']), coordination=[g['arms'] for g in bundle['groups']]))
        return [group_row(group, 'reused', ref) for group in bundle['groups']]
    flow.phase('plan_entry', 'prepare_carton_open_entry.py', '--evidence', high.parent,
               '--approach', out / 'planned-high.json', '--planned-start', '--output', source.parent)
    flow.phase('prepare_entry', 'run_carton_open_entry.py', '--plan', source,
               '--prepare-reviewed', out / 'review-entry.json', '--command-velocity', joint,
               '--tcp-speed-m-s', tcp, '--output', out / 'prepared-entry')
    return [group_row(group, 'new') for group in read(out / 'review-entry.json')['groups']]


def prepare_weigh(flow, args):
    if args.weigh:
        flow.phase('plan_weigh', 'prepare_carton_weigh.py', '--plan', flow.out,
                   '--output', flow.out / 'weigh-plan')
        flow.report['weighing_requested'] = True


def certify_fresh_approach(flow, args, recipe, joint, tcp):
    """Attach reusable_high sweep certificates and entry scope to a newly planned approach."""
    high_bundle_path = flow.out / 'review-high.json'
    entry_bundle_path = flow.out / 'review-entry.json'
    evidence_path = flow.out / 'high-plan/evidence.json'
    high_bundle = read(high_bundle_path)
    evidence = read(evidence_path)
    inputs = {name: fingerprint(path) for name, path in dict(
        observations=args.observations, object_pose=args.object_pose,
        contact_design=recipe / 'contacts.json', contact_scene=recipe / 'scene.json',
        config=args.config, inventory=INVENTORY).items()}
    binding, scene = (bound_read(inputs[k]) for k in ('object_pose', 'contact_scene'))
    cert_dir = flow.out / 'high-plan/reuse-cert'
    cert_dir.mkdir(exist_ok=True)
    problem = HardwareProblem(cert_dir / 'model', config(args.config), INVENTORY)
    actual = snapshot(problem, bound_read(inputs['observations']))
    _, open_meshes, model = high_scene(cert_dir, problem, binding, scene,
        bool(evidence.get('open_right_grippers_required')), actual)
    if (model != evidence.get('model_signature')
            or open_meshes != evidence.get('open_gripper_mesh_sha256')):
        return
    checker = checker_identity(REPO / 'tools')
    scope = scene_scope(problem, binding, scene, inputs, checker, joint, tcp, open_meshes)
    updated_groups = []
    for group in high_bundle['groups']:
        if set(group['arms']) == set(ARMS):
            proof = dict(group['proof'])
            proof['reusable_high'] = dict(
                command_sha256=trajectory_sha256([group]), scope=scope,
                sweep=sweep_boxes(problem, group, open_meshes is not None))
            updated_groups.append(dict(group, proof=proof))
        else:
            updated_groups.append(group)
    atomic_json(high_bundle_path, dict(high_bundle, groups=updated_groups))
    high_res = flow.out / 'prepared-high/result.json'
    if high_res.is_file():
        atomic_json(high_res, dict(read(high_res), reviewed_bundle=str(high_bundle_path),
                                   reviewed_sha256=file_hash(high_bundle_path)))
    entry_bundle = read(entry_bundle_path)
    atomic_json(entry_bundle_path, dict(entry_bundle, trajectory_reuse_scope=scope))
    entry_res = flow.out / 'prepared-entry/result.json'
    if entry_res.is_file():
        atomic_json(entry_res, dict(read(entry_res), reviewed_bundle=str(entry_bundle_path),
                                    reviewed_sha256=file_hash(entry_bundle_path)))


def plan(flow, args):
    speed = START_PERCENT if args.speed_percent is None else percent(args.speed_percent)
    joint, tcp = caps(speed)
    flow.report['offline_inputs'] = {k: fingerprint(getattr(args, k)) for k in ('observations', 'object_pose')}
    recipe, pregrasp = resolve_recipe(flow, args)
    program = flow.report.get('program', {}).get('id')
    catalog = TrajectoryCatalog(args.trajectory_catalog)
    refs = {}
    rejected = {p: [] for p in ('high', 'entry')}
    for phase in rejected:
        try:
            refs[phase] = catalog.candidates(program, phase, statuses={'real_executed', 'offline_qualified'}) if program else []
        except (KeyError, OSError, TypeError, ValueError) as error:
            refs[phase] = []
            rejected[phase].append(dict(reason='Reference catalog unavailable: ' + str(error)))
    started = time.monotonic()
    result = None
    if refs['high']:
        try:
            result = prepare_reused_high(flow, args, recipe, pregrasp, refs['high'], joint, tcp, rejected['high'])
            if result:
                high, scope = result
                entry = prepare_entry(flow, refs['entry'], scope, joint, tcp, rejected['entry'])
                target = flow.out / 'review-entry.json'
                atomic_json(target, dict(read(target), trajectory_reuse_scope=scope))
                result_path = flow.out / 'prepared-entry/result.json'
                atomic_json(result_path, dict(read(result_path), reviewed_bundle=str(target), reviewed_sha256=file_hash(target)))
                prepare_weigh(flow, args)
        except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
            rejected['high'].append(dict(reason=str(error)))
            result = None
    if result is None:
        for name in ('high-plan', 'entry-plan', 'planned-high.json', 'prepared-high',
                     'prepared-entry', 'review-high.json', 'review-entry.json', 'weigh-plan'):
            artifact = flow.out / name
            if artifact.exists():
                artifact.rename(artifact.with_name('attempted-' + name))
        prepare_approach(flow, args, joint, tcp, recipe, args.observations, args.object_pose, pregrasp)
        certify_fresh_approach(flow, args, recipe, joint, tcp)
        prepare_weigh(flow, args)
        high, entry = ([group_row(group, 'new') for group in read(flow.out / f'review-{phase}.json')['groups']]
                       for phase in ('high', 'entry'))
    rows = high + entry
    flow.report.update(success=True, phase='OFFLINE_APPROACH_PREPARED', speed_percent=speed,
        review_bundles=[str(p) for p in task_components(flow.out)[1]],
        trajectory_reuse=dict(phases={p: dict(groups=g, rejected=rejected[p])
            for p, g in (('high', high), ('entry', entry))},
            planning_s=time.monotonic()-started,
            planned_duration_s=sum(r['duration_s'] for r in rows),
            reused_duration_s=sum(r['duration_s'] for r in rows if r['kind'] != 'new'),
            proof_reused_duration_s=sum(r['duration_s'] for r in rows if r['kind'] == 'reused')))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--program')
    source.add_argument('--recipe', type=Path)
    for name in ('observations', 'object-pose', 'output', 'trajectory-catalog'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--speed-percent', type=float)
    parser.add_argument('--path-budget-s', type=float)
    parser.add_argument('--weigh', action='store_true')
    args = parser.parse_args()
    args.observations, args.object_pose = args.observations.resolve(), args.object_pose.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    report = dict(success=False, execute=False, started_wall=datetime.now().astimezone().isoformat(),
                  started_monotonic_s=time.monotonic(), events=[], loaded_motion=False)
    flow = Workflow(out, report)
    try:
        plan(flow, args)
    except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        report.update(phase='OFFLINE_APPROACH_REJECTED', error=str(error))
    flow.save()
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
