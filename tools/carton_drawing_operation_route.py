"""Select a checked held-carton drawing route using the pen operation profile."""

import json
import time

import numpy as np

import plan_carton_drawing_1to1 as drawing
from carton_drawing_limits import drawing_envelope
from carton_interaction_poses import PoseAdjustment, WorkerKinematics, retarget_stationary_phases
from carton_pen_operations import pen_orientation_variants, resolve_pen_operation
from compare_carton_interaction import (
    CartonCase, OPPOSITE_WORK, find_transfer, opposite_work_on_nearby_winding, qualified_reversal,
)
from uwa_cell_motion.operation_route import (
    CheckedConnection, PhaseVariant, RejectedConnection, select_operation_route,
)
from uwa_cell_tasks.reviewed_carton import check_boundaries


TRANSFERS = ('present_z_min', 'present_y_min', 'return_from_y_min', 'return_box')
GEOMETRY_CHECKS_PER_EDGE = 350
COMPLETE_ALTERNATIVES = 2


class _DrawingCase(CartonCase):
    """Use the same offline interpolation/checks on an already bound continuation."""

    def __init__(self, teacher, records):
        self.teacher = teacher
        self.phases = {record['id']: record for record in records}
        self.names = tuple(name for arm in drawing.ROBOT_IDS for name in drawing.joint_names(arm))
        self.worker_names = tuple(drawing.joint_names(drawing.WORKER))
        self.dimensions = teacher.dimensions
        self.envelope = drawing_envelope(teacher.problem, drawing.ROBOT_IDS, teacher.speed_percent)
        self.worker_bounds = np.array([teacher.collision.bounds[j] for j in self.worker_names])


def _roll_target(tool, local_rotation):
    """Rotate the flange about the calibrated pen tip on its own axis."""
    target = tool.copy()
    target[:3, :3] = tool[:3, :3] @ local_rotation
    target[:3, 3] += (tool[:3, 2] - target[:3, 2]) * drawing.PEN_LENGTH_M
    return target


def _phase_variant(key, records, *, roll_rad=0.):
    return PhaseVariant(key, records[0]['start'], records[-1]['end'],
                        sum(record['duration_s'] for record in records),
                        dict(records=records, roll_rad=roll_rad))


def _bottom_variants(case, phase_ids, resolved, diagnostics, preferred_seed):
    records = [case.phases[pid] for pid in phase_ids]
    original = records[0]['start']
    worker = WorkerKinematics(case.teacher)
    start_q = case.worker(original)
    entry = worker.chain.forward(original)
    before = case.worker(case.phases[TRANSFERS[0]]['start'])
    after = case.worker(case.phases[TRANSFERS[1]]['end'])
    elbow, wrist = start_q[2], start_q[4]
    seeds = (start_q, before, after, start_q + [0., elbow, -2. * elbow, elbow, 0., 0.],
             start_q + [0., 0., 0., np.pi, -2. * wrist, np.pi])
    candidates = []
    rotations = tuple(pen_orientation_variants(entry[:3, :3], resolved))
    for rotation, roll_rad in rotations:
        local = entry[:3, :3].T @ rotation
        target = _roll_target(entry, local)
        for seed in seeds:
            try:
                try:
                    q = worker.solve(target, seed, max_change=2. * np.pi)
                except ValueError:
                    q = drawing.solve_near(case.teacher.problem, drawing.WORKER, original, target, seed)
                    q = worker.solve(target, q)
            except ValueError:
                continue
            nearby = [winding for anchor in (before, (before + after) / 2.)
                      for winding in drawing.expand_periodic_branches(q, anchor, case.worker_bounds)[:2]]
            for winding in nearby:
                if (np.max(np.abs(winding - start_q)) < 1e-5 or
                        any(np.max(np.abs(winding - saved[2])) < 1e-5 for saved in candidates)):
                    continue
                # The incoming start is fixed. The opposite work block may
                # use an equivalent joint winding if its whole curve fits.
                nearby_end = drawing.expand_periodic_branches(after, winding, case.worker_bounds)[0]
                score = np.max(np.abs(winding - before)) + np.max(np.abs(winding - nearby_end))
                candidates.append((float(score), roll_rad, winding, local, rotation))
    diagnostics['roll_samples'] = [roll_rad for _, roll_rad in rotations]
    diagnostics['station_candidates'] = len(candidates)
    ordered = sorted(candidates, key=lambda item: item[0])
    # Preserve the previous/next elbow family when it can reach this surface.
    # The weakest local cost alone underestimates the time of a branch change.
    coherent = [item for item in ordered if np.sign(before[2]) == np.sign(item[2][2]) == np.sign(after[2])]
    nominal = [item for item in coherent if item[1] == 0.]
    rolled = [item for item in coherent if item[1] != 0.]
    if preferred_seed is not None:
        q = worker.solve(entry, preferred_seed)
        preferred = (0., 0., q, np.eye(3), entry[:3, :3])
        ordered = [preferred, *rolled, *nominal, *ordered]
    else:
        ordered = [*nominal[:1], *rolled[:1], *coherent, *ordered]
    variants, attempted = [], []
    failures = diagnostics.setdefault('station_rejections', [])
    for _, roll, q, local, rotation in ordered:
        if len(variants) >= COMPLETE_ALTERNATIVES or len(attempted) >= 6:
            return variants
        if any(np.max(np.abs(q - old)) < 1e-5 for old in attempted):
            continue
        attempted.append(q)
        state = dict(original, **dict(zip(case.worker_names, q, strict=True)))

        def adjusted_target(pose):
            return _roll_target(pose, local)

        try:
            paths = retarget_stationary_phases(case, phase_ids, PoseAdjustment(), state,
                                               tool_target=adjusted_target)
            qualified = []
            for pid, (states, knots) in paths.items():
                face, stroke = drawing.drawing_mark(pid, case.dimensions)
                record, samples = drawing.qualify_controller_phase(
                    case.teacher, pid, states, states[0], face, stroke, knots=knots,
                    envelope=case.envelope, audit=False,
                )
                record.update(drawing.audit_controller_samples(
                    case.teacher, pid, states[0], case.names, samples, face, stroke,
                    worker_rotation=rotation,
                ))
                qualified.append(record)
        except ValueError as error:
            failures.append(dict(roll_rad=roll, reason=str(error)))
            continue
        variants.append(_phase_variant(f'bottom_{len(variants) + 1}', qualified, roll_rad=roll))
    return variants


def _seed_position(case, path, phase_id):
    hardware = path / 'hardware_0p1'
    proof_path = hardware / 'proof.json'
    proof = json.loads(proof_path.read_bytes())
    if (proof.get('success') is not True or proof.get('executable') is not False
            or proof.get('robot_commands_sent') is not False
            or proof['model_signature'] != case.teacher.problem.signature
            or proof['worker_arm'] != drawing.WORKER or proof['pen_length_m'] != drawing.PEN_LENGTH_M
            or not np.array_equal(proof['measured_carton']['dimensions_nominal_m'], case.dimensions)
            or any(not np.allclose(proof['grasp_offsets'][arm], case.teacher.offsets[arm], atol=1e-9, rtol=0.)
                   for arm in drawing.HOLDERS)):
        raise ValueError('The drawing operation seed reference differs from the bound model or grip')
    phase_path = hardware / f'{phase_id}.json'
    if drawing.sha256_file(phase_path) != proof['controller_files'][phase_id]:
        raise ValueError('Drawing operation seed phase changed since qualification')
    record = json.loads(phase_path.read_bytes())
    return case.worker(record['start']), drawing.sha256_file(proof_path)


def _same_state(case, left, right):
    return all(abs(left[j] - right[j]) <= 1e-9 for j in case.names)


def _breakdown(records, resolved):
    duration = sum(record['duration_s'] for record in records)
    return dict(asset_id=resolved['asset_id'], operation=resolved['operation'],
                asset_revision=resolved['asset_revision'], freedoms=resolved['freedoms'],
                selection='reference_retained', selected_duration_s=duration,
                reference_duration_s=duration)


def choose_drawing_operation_route(teacher, records, *, reference_only=False, seed_reference=None):
    """Compare complete checked alternatives with the already qualified incumbent."""
    begun = time.monotonic()
    resolved = resolve_pen_operation('draw')
    diagnostics = _breakdown(records, resolved)
    if reference_only:
        diagnostics.update(selection='nominal', reason='Reference-only comparison requested')
        return records, diagnostics

    case = _DrawingCase(teacher, records)
    phase_ids = list(case.phases)
    if not all(pid in case.phases for pid in TRANSFERS):
        diagnostics['reason'] = 'Reference has no matching four-presentation sequence'
        return records, diagnostics
    first, middle, away_end, last = (phase_ids.index(pid) for pid in TRANSFERS)
    if middle - first < 2 or away_end - middle < 2 or last != away_end + 1:
        diagnostics['reason'] = 'Reference drawing blocks do not match the operation adapter'
        return records, diagnostics
    bottom_ids = phase_ids[first + 1:middle]
    away_ids = phase_ids[middle + 1:away_end]
    if tuple(away_ids) != OPPOSITE_WORK:
        diagnostics['reason'] = 'Opposite drawing block differs from the checked reference format'
        return records, diagnostics
    preferred_seed = None
    if seed_reference is not None:
        preferred_seed, digest = _seed_position(case, seed_reference, bottom_ids[0])
        diagnostics['seed_reference'] = dict(path=str(seed_reference), proof_sha256=digest)
    print('Qualifying held drawing operation alternatives', flush=True)
    bottom = _bottom_variants(case, bottom_ids, resolved, diagnostics, preferred_seed)
    reference = _phase_variant('reference', records)
    checked_variants, attempts, edge_checks = [reference], [], 0
    for variant in bottom:
        attempt = dict(variant=variant.key, roll_rad=variant.payload['roll_rad'])
        try:
            far_entry, far_records = opposite_work_on_nearby_winding(case, variant.exit)
            edge_checks += 1
            incoming, in_checks = find_transfer(case, TRANSFERS[0], case.phases[TRANSFERS[0]]['start'],
                                                variant.entry, PoseAdjustment(), PoseAdjustment(),
                                                GEOMETRY_CHECKS_PER_EDGE)
            edge_checks += 1
            outgoing, out_checks = find_transfer(case, TRANSFERS[1], variant.exit, far_entry,
                                                PoseAdjustment(), PoseAdjustment(), GEOMETRY_CHECKS_PER_EDGE)
            edge_checks += 2
            a, b = incoming[0], outgoing[0]
            c = qualified_reversal(case, TRANSFERS[2], b)
            d = qualified_reversal(case, TRANSFERS[3], a)
            far = [far_records.get(pid, case.phases[pid]) for pid in away_ids]
            chosen = [*records[:first], a, *variant.payload['records'], b,
                      *far, c, d, *records[last + 1:]]
            if phase_ids != [record['id'] for record in chosen]:
                raise ValueError('Selected drawing operation changes a required phase ID')
            groups = [dict(record, arms=list(record['trajectories'])) for record in chosen]
            check_boundaries(dict(start=chosen[0]['start'], groups=groups), reference.entry,
                             reference.exit, drawing.ROBOT_IDS)
            full = _phase_variant(variant.key, chosen, roll_rad=variant.payload['roll_rad'])
            checked_variants.append(full)
            attempt.update(status='qualified', duration_s=full.duration_s,
                           transfer_methods=[incoming[1].method, outgoing[1].method],
                           transfer_checks=[in_checks, out_checks])
        except ValueError as error:
            attempt.update(status='rejected', reason=str(error))
        attempts.append(attempt)
        print(f"Drawing option {variant.key}: {attempt.get('duration_s', attempt.get('reason'))}", flush=True)

    def boundary(request):
        if not _same_state(case, request.start, request.end):
            return RejectedConnection('Candidate changes exact drawing boundaries')
        return CheckedConnection(0.)

    result = select_operation_route([checked_variants], start=reference.entry, end=reference.exit,
                                    check_connection=boundary)
    diagnostics.update(route_status=result.status, edge_checks=edge_checks,
                       geometry_checks_per_edge=GEOMETRY_CHECKS_PER_EDGE,
                       qualified_station_variants=len(bottom), attempts=attempts,
                       wall_s=time.monotonic() - begun)
    winner = result.route.variants[0]
    if winner.duration_s >= reference.duration_s - 1e-6:
        return records, diagnostics
    diagnostics.update(selection='qualified_alternative', selected_duration_s=winner.duration_s,
                       selected_variant_keys=[winner.key],
                       selected_roll_rad={'z_min': winner.payload['roll_rad'], 'y_min': 0.})
    return winner.payload['records'], diagnostics
