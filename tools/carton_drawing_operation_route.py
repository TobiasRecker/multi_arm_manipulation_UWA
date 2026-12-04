"""Select a checked held-carton drawing route using the pen operation profile."""

import time

import numpy as np

import plan_carton_drawing_1to1 as drawing
from carton_drawing_limits import drawing_envelope, drawing_limits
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
EDGE_BUDGET = 14
GEOMETRY_CHECKS_PER_EDGE = 350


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


def _bottom_variants(case, phase_ids, resolved, diagnostics):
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
            expanded = drawing.expand_periodic_branches(q, (before + after) / 2., case.worker_bounds)
            for winding in expanded[:2]:
                if (np.max(np.abs(winding - start_q)) < 1e-5 or
                        any(np.max(np.abs(winding - saved[2])) < 1e-5 for saved in candidates)):
                    continue
                score = np.max(np.abs(winding - before)) + np.max(np.abs(winding - after))
                candidates.append((float(score), roll_rad, winding, local, rotation))
    diagnostics['roll_samples'] = [roll_rad for _, roll_rad in rotations]
    diagnostics['station_candidates'] = len(candidates)
    variants = [_phase_variant('bottom_reference', records)]
    failures = diagnostics.setdefault('station_rejections', [])
    for _, roll, q, local, rotation in sorted(candidates, key=lambda item: item[0])[:6]:
        if len(variants) >= 4:
            break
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
        variants.append(_phase_variant(f'bottom_{len(variants)}', qualified, roll_rad=roll))
    return variants


def _away_variants(case, phase_ids, bottom_variants):
    reference = [case.phases[pid] for pid in phase_ids]
    variants = [_phase_variant('away_reference', reference)]
    for bottom in bottom_variants:
        try:
            entry, replacements = opposite_work_on_nearby_winding(case, bottom.exit)
        except ValueError:
            continue
        if replacements and not any(_same_state(case, entry, variant.entry) for variant in variants):
            records = [replacements[pid] for pid in phase_ids]
            variants.append(_phase_variant(f'away_{len(variants)}', records))
    return variants


def _same_state(case, left, right):
    return all(abs(left[j] - right[j]) <= 1e-9 for j in case.names)


def _breakdown(records, resolved):
    duration = sum(record['duration_s'] for record in records)
    return dict(asset_id=resolved['asset_id'], operation=resolved['operation'],
                asset_revision=resolved['asset_revision'], freedoms=resolved['freedoms'],
                selection='reference_retained', selected_duration_s=duration,
                reference_duration_s=duration)


def choose_drawing_operation_route(teacher, records, *, reference_only=False):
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
    bottom = _bottom_variants(case, bottom_ids, resolved, diagnostics)
    away = _away_variants(case, away_ids, bottom)
    return_bottom = [PhaseVariant(f'return_{variant.key}', variant.exit, variant.exit, 0.) for variant in bottom]
    start = case.phases[TRANSFERS[0]]['start']
    end = case.phases[TRANSFERS[-1]]['end']
    velocities = drawing_limits(teacher.speed_percent)['joint_rad_s']
    transfers = {}

    def checked(request):
        pid = TRANSFERS[request.boundary]
        source = case.phases[pid]
        if _same_state(case, source['start'], request.start) and _same_state(case, source['end'], request.end):
            return CheckedConnection(source['duration_s'], source)
        try:
            opposite = TRANSFERS[3 - request.boundary]
            reverse = next((record for record in transfers.get(opposite, ())
                            if _same_state(case, request.start, record['end'])
                            and _same_state(case, request.end, record['start'])), None)
            if reverse is None:
                found, _ = find_transfer(case, pid, request.start, request.end,
                                         PoseAdjustment(), PoseAdjustment(), GEOMETRY_CHECKS_PER_EDGE)
                record = found[0]
            else:
                record = qualified_reversal(case, pid, reverse)
            if not (_same_state(case, request.start, record['start'])
                    and _same_state(case, request.end, record['end'])):
                raise ValueError('Controller transition does not join the selected states')
            transfers.setdefault(pid, []).append(record)
        except ValueError as error:
            return RejectedConnection(str(error))
        return CheckedConnection(record['duration_s'], record)

    def lower_bound(request):
        travel = max(abs(request.start[j] - request.end[j]) for j in case.names)
        return max(0., travel / velocities - 1e-6)

    result = select_operation_route([bottom, away, return_bottom], start=start, end=end,
                                    check_connection=checked, lower_bound=lower_bound,
                                    max_edge_checks=EDGE_BUDGET)
    diagnostics.update(route_status=result.status, edge_checks=result.edge_checks,
                       geometry_checks_per_edge=GEOMETRY_CHECKS_PER_EDGE,
                       qualified_station_variants=[len(bottom), len(away)],
                       wall_s=time.monotonic() - begun,
                       rejected_edges=[dict(boundary=row.boundary, source=row.source_key, target=row.target_key,
                                            reason=row.reason) for row in result.rejected_connections])
    if result.route is None:
        diagnostics['reason'] = 'No complete checked alternative within the search budget'
        return records, diagnostics

    route = result.route
    btm, far, _ = route.variants
    a, b, c, d = (connection.payload for connection in route.connections)
    chosen = [*records[:first], a, *btm.payload['records'], b,
              *far.payload['records'], c, d, *records[last + 1:]]
    duration = sum(record['duration_s'] for record in chosen)
    if duration >= diagnostics['reference_duration_s'] - 1e-6:
        return records, diagnostics
    if phase_ids != [record['id'] for record in chosen]:
        raise ValueError('Selected drawing operation changes a required phase ID')
    try:
        groups = [dict(record, arms=list(record['trajectories'])) for record in chosen]
        check_boundaries(dict(start=chosen[0]['start'], groups=groups), records[0]['start'],
                         records[-1]['end'], drawing.ROBOT_IDS)
    except ValueError as error:
        diagnostics['reason'] = str(error)
        return records, diagnostics
    diagnostics.update(selection='qualified_alternative', selected_duration_s=duration,
                       selected_variant_keys=[variant.key for variant in route.variants],
                       selected_roll_rad={'z_min': btm.payload['roll_rad'], 'y_min': far.payload['roll_rad']})
    return chosen, diagnostics
