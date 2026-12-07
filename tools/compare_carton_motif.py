#!/usr/bin/env python3
"""Replace the near-side circle in an offline proof with a closed metric stroke."""

import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np

import plan_carton_drawing_1to1 as drawing
from carton_workpiece import load_carton_workpiece, load_grip_binding
from uwa_cell_tasks.workpiece_paths import SurfacePolyline


FACE = 'y_max'
CIRCLE_PHASE = 'draw_y_max'
KNOT_SPACING_M = .002


def load_reference(reference, hold_path):
    directory = reference / 'hardware_0p1'
    proof = json.loads((directory / 'proof.json').read_bytes())
    if (not proof['success'] or proof['executable'] or proof['robot_commands_sent']
            or proof['worker_arm'] != drawing.WORKER or proof['pen_length_m'] != drawing.PEN_LENGTH_M
            or proof['limits'] != drawing.drawing_limits(proof['speed_percent'])):
        raise ValueError('The reference must be a qualified offline drawing with the same tool and limits')
    base_description = (reference / 'model/moveit/robot.urdf').read_text()
    if drawing.collision_signature(base_description) != proof['model_signature']:
        raise ValueError('The archived cell geometry differs from the reference proof')
    bound = proof['bound_held_run']
    if bound['kind'] != 'offline_grasp_lift':
        raise ValueError('The reference must be bound to a modeled workpiece and lift')
    asset = load_carton_workpiece(bound['workpiece']['asset_id'])
    hold = json.loads(hold_path.read_bytes())
    grip = load_grip_binding(hold['grip'], asset)
    if (asset.to_record() != bound['workpiece'] or grip.to_record() != bound['grip']
            or grip.to_record()['grasp_offsets'] != proof['grasp_offsets']):
        raise ValueError('The held carton or its grips differ from the reference')
    records = []
    for item in proof['phases']:
        phase = item['id']
        if not phase.isidentifier():
            raise ValueError(f'Invalid reference phase name {phase!r}')
        data = (directory / f'{phase}.json').read_bytes()
        if hashlib.sha256(data).hexdigest() != proof['controller_files'][phase]:
            raise ValueError(f'{phase}: controller data differ from the reference proof')
        record = json.loads(data)
        if record['id'] != phase or record['duration_s'] != item['duration_s']:
            raise ValueError(f'{phase}: mismatched reference proof')
        records.append(record)
    ids = [record['id'] for record in records]
    index = ids.index(CIRCLE_PHASE)
    if ids.count(CIRCLE_PHASE) != 1 or ids[index - 1:index + 2] != ['approach_y_max', CIRCLE_PHASE, 'retract_y_max']:
        raise ValueError('Expected a separate near-side approach, circle and retract')
    if records[0]['start'] != hold['start']:
        raise ValueError('The reference starts at a different bound lift state')
    for prev, current in zip(records, records[1:]):
        if prev['end'] != current['start']:
            raise ValueError(f'{current["id"]}: reference phase boundary differs')
    return proof, asset, hold, records, index


def open_reference_model(reference, proof, hold):
    env = reference / 'model/env-moveit'
    original = env / 'orig_robot.urdf'
    config = drawing.config(drawing.REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml')
    model_cfg = dict(
        env_urdf_path=env / 'robot.urdf',
        orig_env_urdf_path=original,
        held_urdf_path=reference / 'held-fcl/held-model/robot.urdf',
        base_srdf_path=reference / 'model/moveit/robot.srdf',
        sphere_spacing_m=float(config['sphere_spacing_m']),
        names_map={arm: [*drawing.joint_names(arm), f'{arm}_robotiq_85_left_knuckle_joint']
                   for arm in drawing.ROBOT_IDS},
        dimensions=proof['measured_carton']['dimensions_nominal_m'],
        initial=hold['T_world_object_center'],
        tcp_offsets={arm: np.eye(4) for arm in drawing.ROBOT_IDS},
        offsets=proof['grasp_offsets'],
        nominal_jaws=hold['nominal_contact_joints'],
        held_above_table=True,
    )
    if any(hold['start'][joint] != q for joint, q in hold['nominal_contact_joints'].items()):
        raise ValueError('Closed jaw values differ from the lift endpoint')
    drawing._init_audit_worker(model_cfg)
    teacher = drawing._AUDIT_WORKER_CTX['teacher']
    teacher.problem.original_description = original.read_text()
    teacher.speed_percent = proof['speed_percent']
    teacher.audit_worker_cfg = model_cfg
    return teacher


def motif_geometry(asset, motif, teacher, circle, names):
    if not isinstance(motif, dict) or motif.get('face') != FACE:
        raise ValueError('Use a closed metric stroke on the near face y_max')
    if not isinstance(motif.get('points_uv_m'), list):
        raise ValueError('The motif requires a list of points_uv_m in metres')
    points = np.asarray(SurfacePolyline(motif['points_uv_m']).points_uv_m)
    if not np.array_equal(points[0], points[-1]):
        raise ValueError('The motif must close at the checked contact point')
    _, values = drawing.phase_controller_arrays(circle, names)
    columns = [index for index, joint in enumerate(names) if joint not in drawing.joint_names(drawing.WORKER)]
    if not np.allclose(values[:, 0, columns], values[0, 0, columns], rtol=0., atol=1e-10) or np.any(
        np.abs(values[:, 1:, columns]) > 1e-10
    ):
        raise ValueError('The holders and parked arm must remain stationary during the original stroke')
    frame = asset.feature(FACE)
    axes = [frame.u_axis, np.cross(frame.outward, frame.u_axis)]
    extent = np.abs(axes) @ (np.asarray(asset.dimensions_m) / 2)
    edge = float(min(extent - np.max(np.abs(points), axis=0)))
    if edge < 0.:
        raise ValueError('The motif extends past the near face')
    holder = drawing.HOLDERS[0]
    pose = teacher.problem.chains[holder].forward(circle['start']) @ np.linalg.inv(teacher.offsets[holder])
    local = [frame.tool_pose(point) for point in points]
    target = [pose @ tip for tip in local]
    return points, local, target, edge


def plan_strokes(teacher, circle, names, points, local, target):
    model = drawing.DrawingModel.__new__(drawing.DrawingModel)
    model.p = teacher.problem
    model.worker = drawing.WORKER
    model.pen_length = drawing.PEN_LENGTH_M
    envelope = drawing.drawing_envelope(teacher.problem, drawing.ROBOT_IDS, teacher.speed_percent)
    for key, goal in [('start', target[0]), ('end', target[-1])]:
        reached = model.actual_tip(circle[key])
        if (np.linalg.norm(reached[:3, 3] - goal[:3, 3]) > 1e-7
                or np.linalg.norm(reached[:3, :3] - goal[:3, :3]) > 1e-7):
            raise ValueError(f'Motif {key} must use the archived contact pose')
    planned, tasks = [], []
    prev = circle['start']
    for index, (a, b) in enumerate(zip(target, target[1:]), 1):
        length = np.linalg.norm(points[index] - points[index - 1])
        count = max(6, 1 + int(np.ceil(length / KNOT_SPACING_M)))
        states = model.line_states(prev, a, b, count=count)
        if index == len(target) - 1:
            if max(abs(states[-1][joint] - circle['end'][joint]) for joint in names) > 1e-6:
                raise ValueError('The motif does not return to the archived IK branch')
            states[-1] = circle['end']
        phase = f'draw_y_max_motif_edge_{index:02d}'
        record, samples = drawing.qualify_controller_phase(teacher, phase, states, prev, envelope=envelope, audit=False)
        stroke = [tip[:3, 3] for tip in local[index - 1:index + 1]]
        record['face'] = FACE
        record['stroke_local_m'] = [point.tolist() for point in stroke]
        planned.append(record)
        tasks.append((phase, record['start'], names, samples, FACE, stroke))
        prev = record['end']
    if planned[0]['start'] != circle['start'] or planned[-1]['end'] != circle['end']:
        raise ValueError('Replacement changed an archived phase boundary')
    return planned, tasks


def compare(reference, hold_path, motif_path, output):
    begun = perf_counter()
    proof, asset, hold, records, index = load_reference(reference, hold_path)
    motif = json.loads(motif_path.read_bytes())
    loaded = perf_counter()
    teacher = open_reference_model(reference, proof, hold)
    model_loaded = perf_counter()
    names = [joint for arm in drawing.ROBOT_IDS for joint in drawing.joint_names(arm)]
    circle = records[index]
    points, local, target, edge = motif_geometry(asset, motif, teacher, circle, names)
    planned, tasks = plan_strokes(teacher, circle, names, points, local, target)
    fitted = perf_counter()
    for record, task in zip(planned, tasks, strict=True):
        record.update(drawing.audit_controller_samples(teacher, *task, worker_rotation=target[0][:3, :3]))
    audited = perf_counter()
    output.mkdir(parents=True, exist_ok=False)
    sequence = []
    for record in records[:index] + planned + records[index + 1:]:
        phase = record['id']
        same = phase in proof['controller_files']
        if same:
            path = reference / 'hardware_0p1' / f'{phase}.json'
            digest = proof['controller_files'][phase]
        else:
            path = output / f'{phase}.json'
            drawing.write_json(path, record)
            digest = drawing.sha256_file(path)
        sequence.append(dict(id=phase, path=str(path), sha256=digest,
                             proof='reference_reused' if same else 'checked_new',
                             duration_s=record['duration_s']))
    drawing.write_json(output / 'reuse-manifest.json', dict(
        executable=False, robot_commands_sent=False, reference=str(reference),
        held_grasp=str(hold_path), model_signature=proof['model_signature'],
        limits=proof['limits'], phases=sequence,
    ))
    duration = sum(row['duration_s'] for row in planned)
    report = dict(
        executable=False, robot_commands_sent=False, success=True, reference=str(reference),
        asset_id=asset.asset_id, face=FACE, motif=motif,
        motif_size_mm=(1000 * np.ptp(points, axis=0)).tolist(), minimum_motif_edge_mm=1000 * edge,
        reference_phases=len(records), reused_phases=len(records) - 1, replaced_phase=CIRCLE_PHASE,
        new_stroke_phases=len(planned), replacement_seams_match_reference=True,
        holders_and_parked_arm_remain_stationary=True,
        old_stroke_duration_s=circle['duration_s'], new_stroke_duration_s=duration,
        old_total_duration_s=proof['total_duration_s'], new_total_duration_s=sum(row['duration_s'] for row in sequence),
        new_checked_samples=sum(row['checked_samples'] for row in planned),
        minimum_motif_neighbor_gap_m=min(row['minimum_neighbor_gap_m'] for row in planned),
        max_motif_deviation_mm=1000*max(row['virtual_task_error_m'] for row in planned),
        wall_s=dict(load_reference=loaded - begun, load_model=model_loaded - loaded,
                    local_ik_and_controller=fitted - model_loaded, audit=audited - fitted,
                    export=perf_counter() - audited, total=perf_counter() - begun),
    )
    drawing.write_json(output / 'report.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for flag in ('reference', 'hold', 'motif', 'output'):
        parser.add_argument(f'--{flag}', required=True, type=Path)
    args = parser.parse_args()
    try:
        report = compare(args.reference.resolve(), args.hold.resolve(),
                         args.motif.resolve(), args.output.resolve())
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
