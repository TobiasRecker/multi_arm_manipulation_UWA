"""Offline transfer of the three-face drawing program to a bound workpiece."""

import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

import plan_carton_drawing_1to1 as drawing
from carton_tolerance_connector import plan_start_connector
from carton_tolerance_retarget import _ArmKinematics
from carton_workpiece import load_grip_binding
from match_cooperative_handling.rigid_object import rigid


TRANSFER_FACES = {
    'present_z_min': ('y_max', 'z_min'),
    'present_y_min': ('z_min', 'y_min'),
    'return_from_y_min': ('y_min', 'z_min'),
    'return_box': ('z_min', 'y_max'),
}


def minimum_pattern_edge(asset):
    """Check that each metric stroke lies within the nominal workpiece face."""
    half = np.asarray(asset.dimensions_m) / 2
    margins = []
    for face in drawing.SURFACES:
        frame = asset.feature(face)
        u = np.asarray(frame.u_axis)
        v = np.cross(frame.outward, u)
        extent = np.abs([u, v]) @ half
        margins.extend(extent - drawing.CIRCLE_RADIUS_M)
        if face == 'z_min':
            recipe = json.loads((drawing.REPO / 'docs/examples/nikolaus_surface_path.json').read_bytes())
            points = recipe['surfaces'][face]['points_uv_m']
            margins.extend(extent - np.max(np.abs(points), axis=0))
    edge = float(min(margins))
    if edge < 0.:
        raise ValueError(f'{asset.asset_id}: the metric drawing extends beyond a workpiece face')
    return edge


def bound_model_start(asset, hold, problem):
    """Validate the modeled lift endpoint before using it in another program."""
    offsets = load_grip_binding(hold['grip'], asset).offsets
    start = {name: float(value) for name, value in hold['start'].items()}
    jaws = {name: float(value) for name, value in hold['nominal_contact_joints'].items()}
    pose = rigid(hold['T_world_object_center'])
    if set(start) != set().union(*problem.names.values()) or not np.isfinite(list(start.values())).all():
        raise ValueError('The modeled lift must provide a complete four-arm state')
    if set(jaws) != {problem.names[arm][6] for arm in drawing.HOLDERS} or not np.isfinite(list(jaws.values())).all():
        raise ValueError('The modeled lift must provide both closed jaw positions')
    for arm, offset in offsets.items():
        actual = problem.chains[arm].forward(start)
        expected = pose @ offset
        residual = np.linalg.inv(expected) @ actual
        if (np.linalg.norm(residual[:3, 3]) > drawing.FIXED_GRIP_TRANSLATION_M
                or Rotation.from_matrix(residual[:3, :3]).magnitude() > drawing.FIXED_GRIP_ROTATION_RAD):
            raise ValueError(f'{arm}: modeled lift endpoint disagrees with its fixed grip')
    return start, jaws, pose, offsets


def draw(asset, hold, reference, output, *, seed_reference=True, workers=None):
    """Run the ordinary drawing planner on an explicitly modeled held carton."""
    output = Path(output)
    args = SimpleNamespace(output=output, keep_holding=True, audit_workers=workers,
                           reference_only=True)
    drawing.plan_and_qualify(args, workpiece=asset, model_hold=hold,
                             retarget_reference=Path(reference) if seed_reference else None)
    return json.loads((output / 'hardware_0p1/proof.json').read_bytes())


def _move_start(start, names, values):
    return dict(start, **dict(zip(names, map(float, values), strict=True)))


def _differentiate_cartesian(kinematics, values, evaluation):
    jacobian = evaluation[1]
    qdot = values[:, 1, :]
    velocity = (jacobian @ qdot[:, :, None])[:, :, 0]
    acceleration = (jacobian @ values[:, 2, :, None])[:, :, 0]
    return velocity, acceleration + kinematics.bias_acceleration(evaluation, qdot)


def _continue_geometry(kinematics, q, original, target):
    """Try direct local IK, then bridge the geometric change in bounded steps."""
    try:
        return kinematics.solve(q, target)
    except (ValueError, np.linalg.LinAlgError):
        shift = target[:, :3, 3] - original[:, :3, 3]
        rotation = original[:, :3, :3].transpose(0, 2, 1) @ target[:, :3, :3]
        rotvec = Rotation.from_matrix(rotation).as_rotvec()
        intermediate = original.copy()
        for fraction in np.linspace(0., 1., 25)[1:]:
            intermediate[:, :3, 3] = original[:, :3, 3] + fraction * shift
            intermediate[:, :3, :3] = original[:, :3, :3] @ Rotation.from_rotvec(fraction * rotvec).as_matrix()
            q, evaluation = kinematics.solve(q, intermediate)
        return q, evaluation


def _work_shift(phase_id, seconds, poses, displacement, angular, angular_rate):
    """Keep the metric surface path and blend between feature displacements at rest."""
    if phase_id not in TRANSFER_FACES:
        face = next((side for side in ('y_max', 'y_min') if phase_id.endswith(side)), 'z_min')
        shift = poses[:, :3, :3] @ displacement[face]
        velocity = np.cross(angular, shift)
        return shift, velocity, np.cross(angular_rate, shift) + np.cross(angular, velocity)

    first, last = TRANSFER_FACES[phase_id]
    start = poses[0, :3, :3] @ displacement[first]
    change = poses[-1, :3, :3] @ displacement[last] - start
    duration = seconds[-1]
    u = seconds[:, None] / duration
    return (start + (10*u**3 - 15*u**4 + 6*u**5) * change,
            (30*u**2 - 60*u**3 + 30*u**4) * change / duration,
            (60*u - 180*u**2 + 120*u**3) * change / duration**2)


def _local_shift(seconds, carton, angular, angular_rate, translation):
    from carton_local_repair import translation_window

    window, local_offset, frame = translation
    weight, speed, acceleration = translation_window(seconds, window).T[:, :, None]
    if frame == 'world':
        center = (window[1] + window[2]) / 2
        direction = carton[np.argmin(abs(seconds - center)), :3, :3] @ local_offset
        return weight * direction, speed * direction, acceleration * direction

    direction = carton[:, :3, :3] @ local_offset
    direction_rate = np.cross(angular, direction)
    direction_acceleration = np.cross(angular_rate, direction) + np.cross(angular, direction_rate)
    return (weight * direction,
            speed * direction + weight * direction_rate,
            acceleration * direction + 2 * speed * direction_rate + weight * direction_acceleration)


def _retarget(case, teacher, phase, displacement, *, local_translation=None):
    names = case.names
    phase_id = phase['id']
    seconds, old = drawing.phase_controller_arrays(phase, names)
    adapted = old.copy()
    first = drawing.HOLDERS[0]
    first_values = old[:, :, case.columns[first]]
    first_model = case.kinematics[first]
    first_eval = first_model.evaluate(first_values[:, 0, :])
    first_pose = first_eval[0]
    carton = first_pose @ case.old_carton_from_holder
    velocity, acceleration = _differentiate_cartesian(first_model, first_values, first_eval)
    worker_shift, worker_rate, worker_accel = _work_shift(phase_id, seconds, carton, displacement,
                                                         velocity[:, 3:], acceleration[:, 3:])
    if local_translation is not None:
        point, rate, accel = _local_shift(seconds, carton, velocity[:, 3:], acceleration[:, 3:], local_translation)
        carton[:, :3, 3] += point
        first_pose = first_pose.copy()
        first_pose[:, :3, 3] += point
        velocity[:, :3] += rate
        acceleration[:, :3] += accel
        worker_shift = worker_shift + point
        worker_rate = worker_rate + rate
        worker_accel = worker_accel + accel

    for arm, model in case.kinematics.items():
        cols = case.columns[arm]
        original = old[:, :, cols]
        original_eval = model.evaluate(original[:, 0, :])
        if arm in drawing.HOLDERS:
            target = carton @ teacher.offsets[arm]
            lever = target[:, :3, 3] - first_pose[:, :3, 3]
            cross = np.cross(velocity[:, 3:], lever)
            twist = velocity.copy()
            twist[:, :3] += cross
            twist_rate = acceleration.copy()
            twist_rate[:, :3] += np.cross(acceleration[:, 3:], lever) + np.cross(velocity[:, 3:], cross)
        else:
            target = original_eval[0].copy()
            target[:, :3, 3] += worker_shift
            twist, twist_rate = _differentiate_cartesian(model, original, original_eval)
            twist[:, :3] += worker_rate
            twist_rate[:, :3] += worker_accel
        try:
            q, new_eval = _continue_geometry(model, original[:, 0, :], original_eval[0], target)
            jacobian = new_eval[1]
            qdot = np.linalg.solve(jacobian, twist[:, :, None])[:, :, 0]
            qddot = np.linalg.solve(jacobian, (twist_rate - model.bias_acceleration(new_eval, qdot))[:, :, None])[:, :, 0]
        except (ValueError, np.linalg.LinAlgError) as error:
            raise ValueError(f'{phase_id} {arm}: {error}') from error
        adapted[:, 0, cols] = q
        adapted[:, 1, cols] = qdot
        adapted[:, 2, cols] = qddot

    parked = case.columns['left_front']
    adapted[:, 0, parked] = [teacher.start[names[column]] for column in parked]
    adapted[:, 1:, parked] = 0.
    adapted[[0, -1], 1:] = 0.
    return seconds, adapted


def _prepare_record(case, teacher, phase_id, seconds, values, previous):
    start = _move_start(teacher.start, case.names, values[0, 0])
    if previous is not None:
        if max(abs(start[joint] - previous[joint]) for joint in case.names) > 1e-6:
            raise ValueError(f'{phase_id}: adapted phase does not join the previous phase')
        start = dict(previous)
        values[0, 0] = [start[joint] for joint in case.names]
    end = _move_start(start, case.names, values[-1, 0])
    trajectories = {}
    for arm, cols in case.columns.items():
        points = [dict(time=float(t), positions=row[0].tolist(), velocities=row[1].tolist(),
                       accelerations=row[2].tolist())
                  for t, row in zip(seconds, values[:, :, cols], strict=True)]
        trajectories[arm] = dict(joint_names=drawing.joint_names(arm), duration_s=float(seconds[-1]), points=points)
    source = dict(id=phase_id, start=start, end=end, duration_s=float(seconds[-1]), trajectories=trajectories)
    peaks = drawing._spline_derivative_peaks(BPoly.from_derivatives(seconds, values), seconds)
    limits = {1: case.limits['joint_rad_s'], 2: case.limits['acceleration_rad_s2'], 3: drawing.JERK_RAD_S3}
    record, samples = drawing._retime_controller_phase_uniform(
        source, case.names, start, case.limits, case.envelope,
        retime=any(peaks[order] > limit for order, limit in limits.items()),
    )
    new_times, new_values = drawing.phase_controller_arrays(record, case.names)
    curve = BPoly.from_derivatives(new_times, new_values)
    bounds = np.asarray([teacher.problem.collision.bounds[joint] for joint in case.names])
    if np.any(curve.c < bounds[:, 0] - 1e-10) or np.any(curve.c > bounds[:, 1] + 1e-10):
        raise ValueError(f'{phase_id}: controller interpolation exceeds a joint position limit')
    face, stroke = drawing.drawing_mark(phase_id, teacher.dimensions)
    limiter = max(limits, key=lambda order: peaks[order] / limits[order])
    record.update(reference_duration_s=float(seconds[-1]), retimed=record['duration_s'] != float(seconds[-1]),
                  original_timing_limit=dict(derivative_order=limiter, value=peaks[limiter], limit=limits[limiter]))
    return record, (phase_id, record['start'], case.names, samples, face, stroke)


def _surface_displacement(proof, asset):
    dimensions = np.asarray(proof['measured_carton']['dimensions_nominal_m'], dtype=float)
    return {face: np.asarray(asset.feature(face).origin_m) - np.eye(3)[axis]*sign*dimensions[axis]/2
            for face, (axis, sign) in drawing.SURFACES.items()}


def _case_from_reference(reference, teacher, model):
    path, records = drawing.checked_reference(reference, teacher, allow_workpiece_transfer=True)
    proof = json.loads(path.read_bytes())
    names = model.names
    return SimpleNamespace(
        names=names, phases={phase['id']: phase for phase, _ in records}, proof=proof,
        limits=drawing.drawing_limits(teacher.speed_percent),
        envelope=drawing.drawing_envelope(teacher.problem, drawing.ROBOT_IDS, teacher.speed_percent),
        columns={a: [names.index(j) for j in drawing.joint_names(a)] for a in drawing.ROBOT_IDS},
        kinematics={a: _ArmKinematics(teacher.problem.chains[a], drawing.joint_names(a))
                    for a in (*drawing.HOLDERS, drawing.WORKER)},
        old_carton_from_holder=np.linalg.inv(proof['grasp_offsets'][drawing.HOLDERS[0]]),
        old_offsets={a: np.asarray(transform) for a, transform in proof['grasp_offsets'].items()},
    )


def _repair_transfer(case, teacher, phase_id, tasks, displacement):
    from carton_local_repair import SCREEN_STEP_S, repair_window

    original, _ = tasks[phase_id]
    source = case.phases[phase_id]
    seconds, values = _retarget(case, teacher, source, displacement)
    curve = BPoly.from_derivatives(seconds, values)
    stamps = np.linspace(0., seconds[-1], int(np.ceil(seconds[-1] / SCREEN_STEP_S)) + 1)
    hits = []
    for timestamp, sample in zip(stamps, curve(stamps), strict=True):
        try:
            drawing.audit_controller_samples(teacher, phase_id, original['start'], case.names, [sample])
        except ValueError:
            hits.append(timestamp)
    if not hits:
        raise ValueError(f'{phase_id}: transfer conflict was not located at the screening interval')
    window = repair_window(seconds[-1], hits)
    # Anchor either holder near its old pose through the interference window.
    # The shift can travel with the carton and fades to zero at the
    # same phase junctions. Both new object-to-tool bindings stay fixed.
    for scale in (1., .5, 1.5):
        for holder in reversed(drawing.HOLDERS):
            offset = scale * (case.old_offsets[holder][:3, 3] - teacher.offsets[holder][:3, 3])
            for frame in ('carton', 'world'):
                try:
                    seconds, values = _retarget(case, teacher, source, displacement,
                                                local_translation=(window, offset, frame))
                    record, task = _prepare_record(case, teacher, phase_id, seconds, values, original['start'])
                    record.update(local_translation_m=offset.tolist(), translation_frame=frame,
                                  translation_anchor_arm=holder, reference_translation_window_s=list(window))
                    record.update(drawing.audit_controller_samples(teacher, *task))
                    return record, task
                except (ValueError, np.linalg.LinAlgError):
                    continue
    raise ValueError(f'{phase_id}: local adjustment did not resolve transfer')


def retarget_reference(asset, teacher, model, reference):
    """Adapt and requalify every controller phase, then bind the checked entry."""
    case = _case_from_reference(reference, teacher, model)
    displacement = _surface_displacement(case.proof, asset)
    tasks = {}
    previous = None
    for pid, phase in case.phases.items():
        seconds, values = _retarget(case, teacher, phase, displacement)
        record, task = _prepare_record(case, teacher, pid, seconds, values, previous)
        tasks[pid] = record, task
        previous = record['end']

    entry = tasks['approach_y_max'][0]['start']
    if max(abs(entry[joint] - previous[joint]) for joint in case.names) > 1e-6:
        raise ValueError('Adapted drawing path does not return to its upright entry')
    failures = {}
    drawing._audit_phase_records(teacher, list(tasks.values()), failures=failures)
    for pid, error in failures.items():
        if pid not in TRANSFER_FACES:
            raise error
    for pid, error in failures.items():
        try:
            tasks[pid] = _repair_transfer(case, teacher, pid, tasks, displacement)
        except ValueError as repair_error:
            raise ValueError(f'{error}. {repair_error}') from error
        tasks[pid][0]['before_repair_error'] = str(error)

    def working_arm_route(held, pose, start, target):
        worker_names = drawing.joint_names(drawing.WORKER)
        q0 = np.array([start[name] for name in worker_names])
        q1 = np.array([target[name] for name in worker_names])
        route = drawing._plan_worker_route(model, held.problem, pose, start, q0, q1)
        return [_move_start(start, worker_names, q) for q in route]

    case.proof = dict(case.proof, speed_percent=teacher.speed_percent)
    connector = plan_start_connector(case, teacher, teacher.start, entry, worker_route=working_arm_route)
    records = connector + [record for record, _ in tasks.values()]
    def utilization(record):
        demand = record['original_timing_limit']
        return demand['value'] / demand['limit']

    limiting_phase = max((p for p, _ in tasks.values()), key=utilization)
    return records, dict(kind='workpiece_transfer', reused_phases=0, retargeted_phases=len(tasks),
                         reference=str(reference), connector_phases=[p['id'] for p in connector],
                         retimed_phases=[p['id'] for p, _ in tasks.values() if p['retimed']],
                         corrected_phases=[p['id'] for p, _ in tasks.values() if 'local_translation_m' in p],
                         original_timing_limiter=dict(phase=limiting_phase['id'],
                                                      **limiting_phase['original_timing_limit']))
