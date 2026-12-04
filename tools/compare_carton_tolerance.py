#!/usr/bin/env python3
"""Build an offline tolerance corridor for Turn and draw held carton."""

import argparse
import copy
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import hashlib
from itertools import product
import json
import multiprocessing
from pathlib import Path
import time
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlparse

import numpy as np
from scipy.interpolate import BPoly

import plan_carton_drawing_1to1 as drawing
from carton_tolerance_bounds import KinematicBounds
from carton_tolerance_corridor import ControllerFamily, CorridorCheck, ParameterBox, seam_error
from carton_tolerance_retarget import CartonToleranceRetarget
from compare_carton_interaction import CartonCase, summarize
from published_motion import PACKAGE

REFERENCE = PACKAGE / 'program-library/published-repeat-check'
INPUTS = ('model/env-moveit/robot.urdf', 'model/env-moveit/orig_robot.urdf',
          'held-fcl/held-model/robot.urdf', 'model/moveit/robot.srdf')
PARAMETER_LIMITS_M = (.0088, .002)
CHALLENGES_MM = ((0, 0), (-2, 0), (2, 0), (-4.4, 0), (4.4, 0), (-8.8, 0), (8.8, 0),
                 (0, -2), (0, 2), *product((-2, 2), (-2, 2)), *product((-8.8, 8.8), (-2, 2)))


def model_files(reference):
    files = {reference / item for item in INPUTS}
    for name in INPUTS[:3]:
        root = ET.parse(reference / name)
        for mesh in root.findall('.//collision/geometry/mesh'):
            uri = urlparse(mesh.get('filename'))
            if uri.scheme != 'file':
                raise ValueError('Collision model requires archived file-backed meshes')
            files.add(Path(unquote(uri.path)))
    return {str(path): drawing.sha256_file(path) for path in sorted(files)}


def check_case(reference, weigh_proof):
    case = CartonCase(reference, weigh_proof)
    if len(case.phases) != 26:
        raise ValueError('Expected the complete 26-phase drawing continuation')
    return case


def derivative_peaks(times, values):
    return drawing._spline_derivative_peaks(BPoly.from_derivatives(times, values), times)


def candidate_arrays(family, length, grip):
    values = [(pid, phase.values(length, grip)) for pid, phase in family.phases.items()]
    failed = seam_error(values + [values[0]])
    if failed:
        raise ValueError(f'Controller seam error {failed}')
    return values


def diagnostic(case, family, length, grip):
    start = time.perf_counter()
    try:
        candidates = candidate_arrays(family, length, grip)
    except ValueError as error:
        return dict(length_mm=1000 * length, grip_y_mm=1000 * grip, error=str(error))
    build_s = time.perf_counter() - start
    speed_limit = case.limits['joint_rad_s']
    limiting_phase, limiting_value, limiting_joint = '', -1., ''
    for pid, values in candidates:
        speeds = abs(values[:, 1, :])
        index = np.unravel_index(np.argmax(speeds), speeds.shape)
        speed = float(speeds[index])
        if speed > limiting_value:
            limiting_phase, limiting_value, limiting_joint = pid, speed, case.names[index[-1]]
    return dict(length_mm=1000 * length, grip_y_mm=1000 * grip, local_ik_wall_s=build_s,
                peak_knot_joint_rad_s=limiting_value, limiting_phase=limiting_phase,
                limiting_joint=limiting_joint, joint_speed_at_knots_passed=limiting_value <= speed_limit)


def make_audit_teacher(case, retarget, reference, directory, length, grip, workers):
    teacher = copy.copy(case.teacher)
    proof = case.proof
    teacher.dimensions = retarget.dimensions(length)
    teacher.center_offset = np.eye(4)
    teacher.center_offset[:3, 3] = teacher.dimensions / 2
    teacher.inv_center = np.linalg.inv(teacher.center_offset)
    teacher.offsets = retarget.grasp_offsets(length, grip)
    held_path = reference / INPUTS[2]
    if length != 0.0:
        # Use the same affine X-deformation of the open collision shell as the
        # corridor bound. The revised carton corner is derived from its center.
        factor = teacher.dimensions[0] / proof['measured_carton']['dimensions_nominal_m'][0]
        tree = ET.parse(held_path)
        body = tree.find("link[@name='air_demo_carton']")
        for mesh in body.findall('collision/geometry/mesh'):
            scale = np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            scale[0] *= factor
            mesh.set('scale', ' '.join(map(str, scale)))
        held_path = directory / 'carton-variant.urdf'
        tree.write(held_path, encoding='unicode')
    teacher.audit_worker_cfg = dict(env_urdf_path=str(reference / INPUTS[0]),
                                   orig_env_urdf_path=str(reference / INPUTS[1]),
                                   held_urdf_path=str(held_path), base_srdf_path=str(reference / INPUTS[3]),
                                   sphere_spacing_m=drawing.config(
                                       drawing.REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
                                   )['sphere_spacing_m'], names_map=teacher.problem.names,
                                   dimensions=teacher.dimensions, initial=teacher.initial,
                                   tcp_offsets=teacher.tcp_offsets, offsets=teacher.offsets,
                                   nominal_jaws=teacher.nominal_jaws, held_above_table=True)
    teacher.audit_workers = workers
    if workers <= 1 and length != 0:
        # The in-process legacy validator needs the adjusted collision model too.
        drawing._init_audit_worker(teacher.audit_worker_cfg)
        teacher = drawing._AUDIT_WORKER_CTX['teacher']
    return teacher


def audit_case(case, retarget, family, reference, directory, length, grip, workers, *, interpolated):
    start = time.perf_counter()
    directory.mkdir(parents=True, exist_ok=True)
    teacher = make_audit_teacher(case, retarget, reference, directory, length, grip, workers)
    results = []
    records_with_tasks = []
    for pid, phase in family.phases.items():
        values = family.values(pid, length, grip) if interpolated else phase.values(length, grip)
        record = phase.phase_from_values(values)
        peaks = derivative_peaks(phase.times, values)
        limits = dict(zip((1, 2, 3), (case.limits['joint_rad_s'], case.limits['acceleration_rad_s2'],
                                     drawing.JERK_RAD_S3)))
        for order, limit in limits.items():
            if peaks[order] > limit + 1e-10:
                results.append(dict(phase=pid, derivative_order=order, peak=peaks[order], limit=limit))
        for arm, trajectory in record['trajectories'].items():
            try:
                case.envelope.check_trajectory(arm, trajectory['points'])
            except ValueError as error:
                results.append(dict(phase=pid, arm=arm, error=str(error)))
        face, stroke = drawing.drawing_mark(pid, teacher.dimensions)
        records_with_tasks.append((record, (pid, record['start'], case.names,
                                    drawing.interpolated_samples(phase.times, values), face, stroke)))

    report = dict(length_mm=length * 1000, grip_y_mm=grip * 1000, family_interpolant=interpolated,
                  original_timing_passed=not results, timing_violations=results)
    try:
        drawing._audit_phase_records(teacher, records_with_tasks, workers=workers)
    except ValueError as error:
        report.update(geometry_passed=False, geometry_error=str(error))
    else:
        report.update(geometry_passed=True, **summarize([record for record, _ in records_with_tasks]))
    return dict(report, wall_s=time.perf_counter() - start)



_worker_corridor = None


def make_corridor(case, family, retarget, max_depth, max_checks, required_error_budget_m=0.):
    from carton_tolerance_collision import CartonCollisionBounds

    collision = CartonCollisionBounds(case.teacher)
    kinematics = KinematicBounds(case.teacher.problem, case.names, retarget, case.envelope, case.limits)
    return CorridorCheck(case, family, kinematics, collision, max_depth=max_depth, max_checks=max_checks,
                         required_error_budget_m=required_error_budget_m)


def init_corridor_worker(reference, weigh_proof, fit_range, max_depth, max_checks, required_error_budget_m):
    global _worker_corridor
    case = check_case(reference, weigh_proof)
    retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
    family = ControllerFamily(retarget, case.phases, *fit_range)
    family.fit()
    _worker_corridor = make_corridor(case, family, retarget, max_depth, max_checks, required_error_budget_m)


def verify_phase_task(task):
    return _worker_corridor.verify_phase(*task)


def evaluate_phases(pool, tasks):
    futures = [pool.submit(verify_phase_task, task) for task in tasks]
    try:
        for future in futures:
            result = future.result()
            yield result
            if result['status'] != 'proven':
                break
    finally:
        for future in futures:
            future.cancel()


def fit_report(args, case, reference, output):
    retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
    source_files = model_files(reference)
    began = time.perf_counter()
    fit_failures = []
    for scale in (1., .5, .25, .125, .0625, .03125):
        fit_range = tuple(value * scale for value in PARAMETER_LIMITS_M)
        family = ControllerFamily(retarget, case.phases, *fit_range)
        try:
            family.fit()
        except ValueError as error:
            fit_failures.append(dict(**family.box.as_mm(), error=str(error)))
        else:
            break
    else:
        raise ValueError(f'Unable to fit a local controller family: {fit_failures[-1]["error"]}')
    fit_wall = time.perf_counter() - began
    diagnostics = [diagnostic(case, family, length / 1000, grip / 1000) for length, grip in CHALLENGES_MM]
    print(f'{len(diagnostics)} deterministic retargets at the original phase times', flush=True)
    required_error_budget_m = args.measurement_budget_mm / 1000
    verifier = make_corridor(case, family, retarget, args.max_depth, args.max_checks, required_error_budget_m)
    checks = []
    proven_box = None
    context = nullcontext()
    if args.audit_workers > 1:
        context = ProcessPoolExecutor(max_workers=min(args.audit_workers, len(case.phases)),
                                      mp_context=multiprocessing.get_context('spawn'),
                                      initializer=init_corridor_worker,
                                      initargs=(reference, args.weigh_proof, fit_range,
                                                args.max_depth, args.max_checks, required_error_budget_m))
    boxes = [ParameterBox((-length, length), (-grip, grip))
             for length, grip in ((.0088, .002), (.0044, .002), (.002, .002))]
    # The original clock has asymmetric rate reserves. Try the side with
    # observed room in both velocity and acceleration before shrinking around zero.
    boxes.append(ParameterBox((.0005, .002), (0., .0005)))
    boxes.extend(ParameterBox((-radius, radius), (-radius, radius)) for radius in (.001, .0005, .0001, 0.))
    if args.length_radius_mm is not None:
        length, grip = args.length_radius_mm / 1000, args.grip_radius_mm / 1000
        boxes = [ParameterBox((-length, length), (-grip, grip))]
    if args.length_box_mm is not None:
        boxes = [ParameterBox(tuple(value / 1000 for value in args.length_box_mm),
                              tuple(value / 1000 for value in args.grip_box_mm))]
    with context as pool:
        for box in boxes:
            if not family.box.contains(box):
                continue
            result = verifier.check(box, phase_evaluator=None if pool is None else
                                    lambda tasks: evaluate_phases(pool, tasks))
            checks.append(result)
            drawing.write_json(output / 'interval-progress.json', checks)
            print(f'{result["length_mm"]} mm length / {result["grip_y_mm"]} mm grip: {result["status"]}'
                  f' ({result["intervals"]} intervals, {result["wall_s"]:.2f} s)', flush=True)
            if result['status'] == 'proven':
                if box.length[0] < box.length[1] or box.grip[0] < box.grip[1]:
                    proven_box = box
                break

    if model_files(reference) != source_files:
        raise ValueError('The collision model changed during corridor qualification')
    metadata = dict(schema_version=1, executable=False, robot_commands_sent=False,
                    reference=str(reference), reference_proof_sha256=case.reference_sha256,
                    model_signature=case.proof['model_signature'], source_model_files=source_files,
                    command_limits=case.limits, jerk_limit_rad_s3=drawing.JERK_RAD_S3,
                    interval_settings=dict(depth=args.max_depth, checks=args.max_checks, workers=args.audit_workers,
                                           required_measurement_budget_m=required_error_budget_m),
                    nominal_duration_s=case.proof['total_duration_s'],
                    nominal_audit_wall_s=case.proof['wall_s'], fit_wall_s=fit_wall,
                    fitting_length_m=list(family.length_axis), fitting_grip_y_m=list(family.grip_axis),
                    proven_box_m=None, fit_failures=fit_failures, interval_checks=checks, individual_variants=diagnostics)
    if proven_box is not None:
        archive = output / 'controller-family.npz'
        np.savez_compressed(archive, **family.knots)
        metadata.update(proven_box_m=dict(length=proven_box.length, grip=proven_box.grip),
                        fixed_command_error_budget_m=checks[-1]['fixed_command_error_budget_m'],
                        controller_family_sha256=drawing.sha256_file(archive))
    drawing.write_json(output / 'report.json', metadata)
    return metadata, family, retarget, proven_box


def run_benchmark(args, reference, output):
    case = check_case(reference, args.weigh_proof)
    report, family, retarget, box = fit_report(args, case, reference, output)
    if args.skip_audit:
        return
    probes = [(0., 0., False), (.002, 0., False), (-.002, -.002, False)]
    if box is not None:
        probes.extend([(box.length[0], box.grip[0], True), (box.length[1], box.grip[1], True),
                       (box.length[0] - .0001, box.grip[0], False)])
    report['individual_audits'] = []
    for index, (length, grip, interpolated) in enumerate(probes):
        audit = audit_case(case, retarget, family, reference, output / 'audit' / str(index),
                           length, grip, args.audit_workers, interpolated=interpolated)
        report['individual_audits'].append(audit)
        drawing.write_json(output / 'report.json', report)
        print(f'Audit {length * 1000:g}/{grip * 1000:g} mm: geometry {audit["geometry_passed"]},'
              f' timing {audit["original_timing_passed"]} in {audit["wall_s"]:.2f} s', flush=True)



def run_individual(args, reference, output):
    if args.length_mm is None or args.grip_y_mm is None:
        raise ValueError('Specify both carton parameters for an individual offline check')
    length, grip = args.length_mm / 1000, args.grip_y_mm / 1000
    if not all(abs(value) <= limit for value, limit in zip((length, grip), PARAMETER_LIMITS_M, strict=True)):
        raise ValueError('Individual carton model is outside the pilot geometry limits')
    case = check_case(reference, args.weigh_proof)
    retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
    family = ControllerFamily(retarget, case.phases, *PARAMETER_LIMITS_M)
    variant = diagnostic(case, family, length, grip)
    if 'error' in variant:
        raise ValueError(variant['error'])
    audit = audit_case(case, retarget, family, reference, output / 'audit', length, grip,
                       args.audit_workers, interpolated=False)
    report = dict(schema_version=1, executable=False, robot_commands_sent=False,
                  reference_proof_sha256=case.reference_sha256, individual_variant=variant, individual_audit=audit)
    drawing.write_json(output / 'report.json', report)
    if audit['geometry_passed'] and audit['original_timing_passed']:
        phases = [family.phases[pid].phase_from_values(values)
                  for pid, values in candidate_arrays(family, length, grip)]
        drawing.write_json(output / 'individual-model.json', dict(report, phases=phases))

def instantiate(args, reference, output):
    begun = time.perf_counter()
    if (args.length_mm is None or args.grip_y_mm is None or args.length_error_mm is None
            or args.grip_y_error_mm is None):
        raise ValueError('Specify both measured parameters and both absolute error bounds')
    measured = args.length_mm / 1000, args.grip_y_mm / 1000
    errors = args.length_error_mm / 1000, args.grip_y_error_mm / 1000
    uncertainty = ParameterBox(*tuple((value - error, value + error)
                                      for value, error in zip(measured, errors)))
    report_file = args.instantiate.resolve()
    report = json.loads(report_file.read_bytes())
    if (report.get('schema_version') != 1 or report.get('executable') is not False
            or report.get('robot_commands_sent') is not False or report.get('proven_box_m') is None):
        raise ValueError('Report contains no verified nonzero carton corridor')
    verified_box = ParameterBox(**report['proven_box_m'])
    if not verified_box.contains(uncertainty):
        raise ValueError('Measured carton including its error bounds exceeds the verified corridor')
    error_budget = report['fixed_command_error_budget_m']
    if not np.isfinite(error_budget) or not 0 <= sum(errors) < error_budget:
        raise ValueError(f'Measurement uncertainty exceeds the fixed-command reserve of {error_budget * 1000:.4g} mm')
    case = check_case(reference, args.weigh_proof)
    if (case.reference_sha256 != report['reference_proof_sha256']
            or model_files(reference) != report['source_model_files']):
        raise ValueError('Reference controller, model or geometry changed since the corridor check')
    archive = report_file.with_name('controller-family.npz')
    if hashlib.sha256(archive.read_bytes()).hexdigest() != report['controller_family_sha256']:
        raise ValueError('Fitted controller family changed since the corridor check')
    retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
    family = ControllerFamily(retarget, case.phases, report['fitting_length_m'][-1], report['fitting_grip_y_m'][-1])
    with np.load(archive, allow_pickle=False) as arrays:
        family.knots = {pid: arrays[pid] for pid in family.phases}
    materialize = time.perf_counter()
    values = [(pid, family.values(pid, *measured)) for pid in family.phases]
    problem = seam_error(values + [values[0]])
    if problem:
        raise ValueError(f'Controller seam error {problem}')
    phases = [family.phases[pid].phase_from_values(data) for pid, data in values]
    payload = dict(schema_version=1, executable=False, robot_commands_sent=False,
                   reference_proof_sha256=case.reference_sha256,
                   corridor_sha256=drawing.sha256_file(report_file),
                   measured_carton=uncertainty.as_mm(), measured_center_mm=[v * 1000 for v in measured],
                   original_timing=True, command_limits=case.limits,
                   expected_phase_entry=phases[0]['start'],
                   preparation_wall_s=materialize - begun,
                   materialization_wall_s=time.perf_counter() - materialize, phases=phases)
    if args.start_snapshot:
        from carton_tolerance_connector import plan_start_connector
        from prepare_carton_drawing_1to1_review import extract_live_positions

        snapshot_raw = args.start_snapshot.read_bytes()
        snapshot = json.loads(snapshot_raw)
        snapshot = snapshot if 'snapshot' in snapshot else dict(snapshot=snapshot)
        start_q = extract_live_positions(snapshot)
        model_dir = output / 'start-model'
        model_dir.mkdir()
        teacher = make_audit_teacher(case, retarget, reference, model_dir, *measured, workers=1)
        payload['start_snapshot_sha256'] = hashlib.sha256(snapshot_raw).hexdigest()
        connector_start = time.perf_counter()
        payload['start_connector'] = plan_start_connector(case, teacher, start_q, phases[0]['start'])
        payload['start_connector_wall_s'] = time.perf_counter() - connector_start
    drawing.write_json(output / 'instance-model.json', payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    parser.add_argument('--weigh-proof', type=Path, help='Original weighed-lift proof if the archive was relocated')
    parser.add_argument('--output', type=Path, required=True, help='New offline result directory')
    parser.add_argument('--audit-workers', type=int, default=6)
    parser.add_argument('--max-depth', type=int, default=11)
    parser.add_argument('--max-checks', type=int, default=100000)
    parser.add_argument('--length-radius-mm', type=float, help='Check one symmetric length radius')
    parser.add_argument('--grip-radius-mm', type=float, help='Check one symmetric tangential grip radius')
    parser.add_argument('--length-box-mm', type=float, nargs=2, metavar=('MIN', 'MAX'))
    parser.add_argument('--grip-box-mm', type=float, nargs=2, metavar=('MIN', 'MAX'))
    parser.add_argument('--measurement-budget-mm', type=float, default=.01,
                        help='Combined length and grip uncertainty to reserve for each emitted trajectory')
    parser.add_argument('--skip-audit', action='store_true', help='Diagnostic run without the existing FCL cross-check')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--instantiate', type=Path, metavar='REPORT', help='Apply a verified offline corridor')
    mode.add_argument('--individual', action='store_true', help='Check one exact model variant with the existing audit')
    parser.add_argument('--start-snapshot', type=Path, help='Local four-arm joint snapshot for an offline connector')
    parser.add_argument('--length-mm', type=float, help='Length difference from nominal')
    parser.add_argument('--length-error-mm', type=float, help='Absolute bound on the length measurement error')
    parser.add_argument('--grip-y-mm', type=float, help='Measured tangential right-front grip shift')
    parser.add_argument('--grip-y-error-mm', type=float, help='Absolute bound on the grip measurement error')
    args = parser.parse_args()
    radii = args.length_radius_mm, args.grip_radius_mm
    if any(radius is not None for radius in radii):
        if args.instantiate or args.individual or any(
                radius is None or not 0 <= radius <= limit * 1000
                for radius, limit in zip(radii, PARAMETER_LIMITS_M, strict=True)):
            parser.error('Specify both corridor radii within the pilot parameter limits for a benchmark')
    requested = args.length_box_mm, args.grip_box_mm
    if any(interval is not None for interval in requested):
        if args.instantiate or args.individual or args.length_radius_mm is not None or any(
                interval is None or not -limit * 1000 <= interval[0] <= interval[1] <= limit * 1000
                for interval, limit in zip(requested, PARAMETER_LIMITS_M, strict=True)):
            parser.error('Specify both ordered corridor ranges within the pilot parameter limits for a benchmark')
    if args.start_snapshot and not args.instantiate:
        parser.error('--start-snapshot requires --instantiate')
    if not np.isfinite(args.measurement_budget_mm) or args.measurement_budget_mm < 0:
        parser.error('Measurement budget must be finite and nonnegative')
    if args.audit_workers < 1 or args.max_depth < 0 or args.max_checks < 1:
        parser.error('Check depths and budgets must be nonnegative, and worker and check counts positive')
    output = args.output.resolve()
    reference = args.reference.resolve()
    if output.is_relative_to(reference):
        parser.error('Write results outside the reference archive')
    try:
        output.mkdir(parents=True, exist_ok=False)
        if args.instantiate:
            instantiate(args, reference, output)
        elif args.individual:
            run_individual(args, reference, output)
        else:
            run_benchmark(args, reference, output)
    except (ValueError, OSError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
