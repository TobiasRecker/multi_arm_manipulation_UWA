"""Prepare and reuse explicitly measured carton program variants offline."""

import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import scipy

import plan_carton_drawing_1to1 as drawing
from carton_local_repair import repair_variant, successful_hints
from carton_tolerance_corridor import seam_error
from compare_carton_tolerance import (PARAMETER_LIMITS_M, CartonToleranceRetarget, audit_case,
                                      check_case, make_audit_teacher, model_files)
from offline_motion_proof_cache import OfflineMotionProofCache, atomic_write


DEFAULT_CACHE = drawing.REPO.parents[1] / 'setup/tasks/carton-tolerance-proof-cache'
CHECKER_MODULES = (
    'carton_local_repair', 'carton_variant_program', 'carton_tolerance_bounds', 'carton_tolerance_collision',
    'carton_tolerance_corridor', 'carton_tolerance_retarget', 'carton_drawing_limits',
    'compare_carton_interaction', 'compare_carton_tolerance', 'lightweight_hardware_model',
    'plan_carton_drawing_1to1', 'uwa_cell_calibration.model', 'uwa_cell_control.parallel_scan',
    'uwa_cell_control.scan_separation', 'uwa_cell_control.view_geometry', 'uwa_cell_gazebo.charuco_views',
    'uwa_cell_motion.carton_paths', 'uwa_cell_motion.geometry', 'uwa_cell_motion.motion_envelope',
    'uwa_cell_tasks.box_drawing', 'uwa_cell_tasks.contact_drawing', 'uwa_cell_tasks.scene',
    'uwa_cell_tasks.timing', 'uwa_cell_tasks.workpiece_paths', 'moveit.core',
)
COLLISION_LIBRARIES = ('libmoveit_collision_detection', 'libmoveit_robot_model', 'libmoveit_robot_state',
                       'libmoveit_planning_scene', 'libfcl.so', 'libgeometric_shapes', 'libassimp',
                       'liboctomap.so', 'liburdfdom')


def collision_library_hashes(moveit_extension):
    try:
        linked = subprocess.run(['ldd', moveit_extension], check=True, capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError) as error:
        raise ValueError('Unable to resolve the linked MoveIt collision libraries') from error
    libraries = {}
    for line in linked.stdout.splitlines():
        name, _, path = line.strip().partition(' => ')
        if name.startswith(COLLISION_LIBRARIES):
            library = Path(path.rsplit(' (', 1)[0])
            if not library.is_absolute():
                raise ValueError(f'Unable to resolve collision library {name}')
            libraries[name] = drawing.sha256_file(library)
    for prefix in ('libmoveit_collision_detection_fcl.so', 'libfcl.so'):
        if not any(name.startswith(prefix) for name in libraries):
            raise ValueError(f'Missing linked collision library {prefix}')
    return libraries


def reference_scope(reference, weigh_proof):
    """Verify archived controller inputs before either loading or producing a proof."""
    proof_path = reference / 'hardware_0p1/proof.json'
    proof_bytes = proof_path.read_bytes()
    proof = json.loads(proof_bytes)
    if not (proof['success'] is True and proof['executable'] is False and proof['robot_commands_sent'] is False):
        raise ValueError('The program reference must be a passed offline proof')
    phases = [row['id'] for row in proof['phases']]
    phases = phases[phases.index('approach_y_max'):phases.index('return_box') + 1]
    if len(phases) != 26 or len(set(phases)) != 26:
        raise ValueError('Expected the complete carton drawing continuation')
    for pid in phases:
        if Path(pid).name != pid or drawing.sha256_file(proof_path.with_name(f'{pid}.json')) != proof['controller_files'][pid]:
            raise ValueError(f'Archived controller data changed for {pid}')
    bound = proof['bound_held_run']
    weigh = weigh_proof if weigh_proof else Path(bound['run_dir']) / 'plan/weigh-plan/proof.json'
    if drawing.sha256_file(weigh) != bound['weigh_proof_sha256']:
        raise ValueError('The bound weigh proof changed')
    files = model_files(reference)
    for relative in ('docs/examples/nikolaus_surface_path.json',
                     'uwa_cell_motion/config/hardware_carton_supported_trend.yaml',
                     'uwa_cell_description/assets/carton_avocado_v1/physical_dimensions.json'):
        path = drawing.REPO / relative
        files[relative] = drawing.sha256_file(path)
    checker_files = {}
    for module in CHECKER_MODULES:
        spec = importlib.util.find_spec(module)
        if spec is None or not spec.origin:
            raise ValueError(f'Missing checker source for {module}')
        checker_files[module] = spec.origin
    files.update({module: drawing.sha256_file(path) for module, path in checker_files.items()})
    files.update(collision_library_hashes(checker_files['moveit.core']))
    return dict(program='carton-drawing-offline-variant', reference_sha256=hashlib.sha256(proof_bytes).hexdigest(),
                model_signature=proof['model_signature'], command_limits=proof['limits'],
                evidence_inputs=files, numpy=np.__version__, scipy=scipy.__version__)


def _bind_start(reference, weigh_proof, output, snapshot_path, entry, length, grip, case):
    """Check the caller's offline snapshot separately from the reusable phase proof."""
    if snapshot_path is None:
        return dict(status='reference_entry')
    from carton_tolerance_connector import plan_start_connector
    from prepare_carton_drawing_1to1_review import extract_live_positions

    snapshot_bytes = snapshot_path.read_bytes()
    snapshot = json.loads(snapshot_bytes)
    snapshot = snapshot if 'snapshot' in snapshot else dict(snapshot=snapshot)
    actual = extract_live_positions(snapshot)
    checked = dict(snapshot_sha256=hashlib.sha256(snapshot_bytes).hexdigest(),
                   max_joint_difference_rad=max(abs(actual[name] - entry[name]) for name in actual))
    if all(actual[name] == entry[name] for name in actual):
        return dict(checked, status='matched')
    case = case if case is not None else check_case(reference, weigh_proof)
    retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
    model_dir = output / 'start-model'
    model_dir.mkdir()
    teacher = make_audit_teacher(case, retarget, reference, model_dir, length, grip, workers=1)
    connector = plan_start_connector(case, teacher, actual, entry)
    drawing.write_json(output / 'start-connector.json', dict(executable=False, robot_commands_sent=False,
                      phases=connector, entry=entry, snapshot_sha256=checked['snapshot_sha256']))
    return dict(checked, status='connector_checked', phases=len(connector))


def prepare_variant(reference, output, length, grip, *, cache_dir=DEFAULT_CACHE, weigh_proof=None,
                    start_snapshot=None, anchor_arm='right_rear', audit_workers=6):
    began = time.perf_counter()
    if not all(abs(value) <= limit for value, limit in zip((length, grip), PARAMETER_LIMITS_M, strict=True)):
        raise ValueError('Individual carton model is outside the pilot geometry limits')
    family = reference_scope(reference, weigh_proof)
    scope = dict(family, length_m=length or 0., tangential_grip_m=grip or 0., anchor_arm=anchor_arm,
                 geometry_mode='exact_model')
    cache = OfflineMotionProofCache(cache_dir)
    scope_finished = time.perf_counter()
    cached = cache.load(scope)
    cache_finished = time.perf_counter()
    timing = dict(scope_wall_s=scope_finished - began, cache_wall_s=cache_finished - scope_finished)
    case = None
    if cached:
        proof, model = cached
        report = dict(proof['report'], cache='reused', original_check_wall_s=proof['report']['initial_checks_wall_s'])
        entry = proof['entry']
    else:
        case = check_case(reference, weigh_proof)
        retarget = CartonToleranceRetarget(case.teacher.problem, case.proof)
        hints = cache.load_hints(family)
        trials = []
        for use_hints in (True, False) if hints else (False,):
            variant, repair = repair_variant(case, retarget, reference, length, grip, anchor_arm,
                                             hints=hints if use_hints else ())
            trials.append(repair)
            audit = dict(geometry_passed=False, original_timing_passed=False, wall_s=0.,
                         geometry_error='Unable to repair an observed collision continuously')
            if repair['success']:
                sequence = list(variant.values.items())
                if failure := seam_error(sequence + [sequence[0]]):
                    raise ValueError(f'Controller seam changed {failure}')
                audit = audit_case(case, retarget, variant, reference, output / f'audit-{len(trials)}',
                                   length, grip, audit_workers, interpolated=False, controller_values=variant.values)
            if audit['geometry_passed'] and audit['original_timing_passed']:
                break
        timing['repair_checks_wall_s'] = sum(trial['wall_s'] for trial in trials)
        timing['full_audit_wall_s'] = audit['wall_s']
        report = dict(schema_version=1, executable=False, robot_commands_sent=False, cache='new_proof',
                      reference_proof_sha256=case.reference_sha256, individual_audit=audit, repair_attempts=trials,
                      individual_variant=dict(length_mm=1000 * length, grip_y_mm=1000 * grip),
                      initial_checks_wall_s=time.perf_counter() - cache_finished)
        if not (audit['geometry_passed'] and audit['original_timing_passed']):
            drawing.write_json(output / 'report.json', dict(report, timing=timing))
            return report
        phases = [variant.phases[pid].phase_from_values(values) for pid, values in variant.values.items()]
        entry = phases[0]['start']
        model = json.dumps(dict(schema_version=1, executable=False, robot_commands_sent=False,
                                expected_phase_entry=entry, phases=phases,
                                reference_proof_sha256=case.reference_sha256, command_limits=case.limits,
                                geometry=report['individual_variant'],
                                grasp_offsets=trials[-1]['measured_grasp_offsets']),
                           separators=(',', ':'), allow_nan=False).encode() + b'\n'
        if reference_scope(reference, weigh_proof) != family:
            raise ValueError('The offline inputs changed while the program was being checked')
        cache.save(scope, report, entry, model)
        if new_hints := successful_hints(trials[-1], anchor_arm):
            cache.save_hints(family, new_hints)
    start_begun = time.perf_counter()
    report['start_binding'] = _bind_start(reference, weigh_proof, output, start_snapshot, entry, length, grip, case)
    timing['start_binding_wall_s'] = time.perf_counter() - start_begun
    atomic_write(output / 'individual-model.json', model)
    timing['total_wall_s'] = time.perf_counter() - began
    drawing.write_json(output / 'report.json', dict(report, timing=timing))
    return report
