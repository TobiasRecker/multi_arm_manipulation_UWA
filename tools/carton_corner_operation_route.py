"""Connect checked carton-corner work blocks using the shared operation router."""

from dataclasses import asdict
import hashlib
import json
import time

import numpy as np

from uwa_cell_motion.operation_route import (
    CheckedConnection, PhaseVariant, RejectedConnection, select_operation_route,
)
from uwa_cell_tasks.timing import retime_trajectory_group


PREFIX_ALTERNATIVES = 4
EDGE_CHECK_BUDGET = 36


def preview_groups(sequence):
    for item in sequence:
        if item['kind'] == 'motion':
            yield item['group']
        elif 'nominal_return' in item:
            yield item['group']
            yield item['nominal_return']
        else:
            yield from (step['forward'] for step in item['steps'])
            yield from (step['reverse'] for step in reversed(item['steps']))


def _duration(sequence):
    return sum(group['duration_s'] for group in preview_groups(sequence))


def _close(a, b, names):
    return all(abs(a[joint] - b[joint]) <= 1e-9 for joint in names)


def _prefix_blocks(sequence, count):
    probes = [i for i, row in enumerate(sequence) if row['kind'] == 'probe'][:count]
    if len(probes) != count:
        raise ValueError('Expected the checked corner steps for lookahead')
    blocks, connects = [], []
    cursor = 0
    for i in probes:
        if i <= cursor or i + 1 >= len(sequence):
            raise ValueError('Corner is missing its approach or retreat')
        corner = sequence[i]['corner_id']
        before, after = sequence[i - 1], sequence[i + 1]
        if (before['kind'] != 'motion' or before['group']['phase'] != 'approach_' + corner
                or after['kind'] != 'motion' or after['group']['phase'] != 'retreat_' + corner
                or any(row['kind'] != 'motion' for row in sequence[cursor:i - 1])):
            raise ValueError('Corner motion groups do not match their checked phase boundaries')
        connects.append(tuple(sequence[cursor:i - 1]))
        blocks.append(tuple(sequence[i - 1:i + 2]))
        cursor = i + 2
    return blocks, connects, tuple(sequence[cursor:])


def _distinct_candidates(planner, candidates, before, after):
    previous, following = (planner.worker_positions(item) for item in (before, after))

    def estimated(candidate):
        q = planner.worker_positions(candidate.clear)
        return np.max(abs(previous - q)) + np.max(abs(following - q))

    ordered = sorted(candidates, key=estimated)
    seen, distinct, equivalent = set(), [], []
    for candidate in ordered:
        q = planner.worker_positions(candidate.clear)
        elbow = (q[2] + np.pi) % (2 * np.pi) - np.pi
        tag = (int(elbow >= 0.), candidate.roll_rad, tuple(np.round(candidate.outward, 4)))
        (equivalent if tag in seen else distinct).append(candidate)
        seen.add(tag)
    return distinct + equivalent


def improve_corner_prefix(planner, proof, original, operation, *, names, worker_names, check_stationary, ik_budget):
    """Choose a fully checked stationary prefix and reuse the exact verified suffix."""
    report = dict(asset_id=operation['asset_id'], operation=operation['operation'],
                  asset_revision=operation['asset_revision'], selection='reference_retained',
                  reference_duration_s=proof['nominal_duration_s'], selected_duration_s=proof['nominal_duration_s'])
    if not proof['complete']:
        report.update(selection='nominal', reason='A complete checked reference route was unavailable.')
        return dict(proof, operation_planning=report), original

    started = time.monotonic()
    count = min(4, len(proof['corner_ids']))
    blocks, reference_connects, remainder = _prefix_blocks(original, count)
    start = dict(planner.scene.start)
    suffix = remainder if count < len(proof['corner_ids']) else ()
    end = dict(start, **suffix[0]['group']['start']) if suffix else start
    reference_connects.append(() if suffix else remainder)
    stationary = set(names) - set(worker_names)
    if any(not _close(start, row, stationary)
           for block in blocks for row in (block[0]['group']['start'], block[-1]['group']['end'])):
        report['reason'] = 'The checked left-side prefix uses different holder poses.'
        return dict(proof, operation_planning=report), original

    pose = planner.object_pose(start)
    layers, verified_keys, rejected_candidates = [], [], []
    preceding = start
    before_samples, before_ik = planner.audit_samples, planner.ik_calls
    for index, block in enumerate(blocks):
        cid = block[1]['corner_id']
        entry, exit = (dict(start, **item) for item in (block[0]['group']['start'], block[-1]['group']['end']))
        reference = PhaseVariant('reference', entry, exit, _duration(block), block)
        layer = [reference]
        following = dict(start, **blocks[index + 1][0]['group']['start']) if index + 1 < count else end
        candidates = planner.approach_candidates(cid, pose, start, preceding, budget=ik_budget,
                                                  pen_operation=operation)
        for candidate in _distinct_candidates(planner, candidates, preceding, following):
            if _close(candidate.clear, entry, names):
                continue
            try:
                branch = tuple(planner.make_probe(cid, candidate))
            except ValueError as exc:
                rejected_candidates.append(dict(corner_id=cid, roll_rad=candidate.roll_rad, reason=str(exc)))
                continue
            layer.append(PhaseVariant(f'roll-{len(layer)}', dict(start, **branch[0]['group']['start']),
                                      dict(start, **branch[-1]['group']['end']), _duration(branch), branch))
            if len(layer) > PREFIX_ALTERNATIVES:
                break
        layers.append(layer)
        verified_keys.append(reference)
        preceding = exit

    def connect(request):
        original_departure = request.source is None or request.source is verified_keys[request.boundary - 1]
        original_arrival = request.target is None or request.target is verified_keys[request.boundary]
        if original_departure and original_arrival:
            steps = reference_connects[request.boundary]
            return CheckedConnection(_duration(steps), steps)
        if _close(request.start, request.end, names):
            return CheckedConnection(0., ())
        try:
            checked = check_stationary(request.boundary, request.start, request.end)
        except ValueError as exc:
            return RejectedConnection(str(exc))
        steps = tuple(dict(kind='motion', group=group) for group in checked)
        return CheckedConnection(_duration(steps), steps)

    def lower_bound(request):
        q0, q1 = (planner.worker_positions(value) for value in (request.start, request.end))
        distance = float(np.max(np.abs(q1 - q0)))
        return 0. if distance < 1e-8 else max(0., distance / planner.scene.limits['joint_rad_s'] - 1e-8)

    selection = select_operation_route(layers, start=start, end=end, check_connection=connect,
                                       lower_bound=lower_bound, max_edge_checks=EDGE_CHECK_BUDGET)
    elapsed = time.monotonic() - started
    report.update(landmark_count=count, candidate_counts=[len(layer) for layer in layers],
                  edge_checks=selection.edge_checks, edge_budget=selection.max_edge_checks,
                  route_status=selection.status, planning_s=elapsed,
                  reference_start_transfer_s=_duration(reference_connects[0]),
                  selected_start_transfer_s=_duration(reference_connects[0]),
                  rejected_candidates=rejected_candidates,
                  rejected_connections=[asdict(failure) for failure in selection.rejected_connections])
    updated = dict(proof, operation_planning=report, planning_s=proof['planning_s'] + elapsed,
                   ik_calls=proof['ik_calls'] + planner.ik_calls - before_ik,
                   controller_samples=proof['controller_samples'] + planner.audit_samples - before_samples)
    if selection.route is None:
        return updated, original
    selected = []
    for edge, variant in zip(selection.route.connections, selection.route.variants):
        selected.extend(edge.payload)
        selected.extend(variant.payload)
    selected.extend(selection.route.connections[-1].payload)
    selected.extend(suffix)
    duration = _duration(selected)
    if duration >= proof['nominal_duration_s'] - 1e-8:
        return updated, original
    groups = list(preview_groups(selected))
    if (not _close(groups[0]['start'], start, names)
            or not _close(groups[-1]['end'], original[-1]['group']['end'], names)
            or any(not _close(a['end'], b['start'], names) for a, b in zip(groups, groups[1:]))):
        raise ValueError('Operation route does not join the checked four-arm start, phases and end')
    first_edge = selection.route.connections[0]
    report.update(selection='qualified_alternative', selected_duration_s=duration,
                  selected_start_transfer_s=first_edge.duration_s,
                  start_transfer_connector_types=[
                      group['group']['qualification'].get('connector', 'checked_reference')
                      for group in first_edge.payload
                  ],
                  selected=[variant.key for variant in selection.route.variants],
                  selected_roll_rad=[variant.payload[1].get('tool_roll_rad') for variant in selection.route.variants])
    return dict(updated, nominal_duration_s=duration,
                minimum_neighbor_gap_m=min(group['qualification']['minimum_neighbor_gap_m'] for group in groups)), selected


def _cell_limits(planner):
    """Current joint/acceleration/jerk limits of the reviewed carton cell."""
    try:
        from carton_drawing_limits import JERK_RAD_S3
    except ModuleNotFoundError:  # pragma: no cover - tools dir is importable in use
        JERK_RAD_S3 = 2.
    return (float(planner.scene.limits['joint_rad_s']),
            float(planner.scene.limits['acceleration_rad_s2']),
            float(JERK_RAD_S3))


def load_qualified_reference(path, expected_sha256, planner, order, joint_names):
    """Read a content-bound virtual reference for the offline A/B replay."""
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected_sha256:
        raise ValueError('The qualified corner replay does not match its supplied SHA-256')
    plan = json.loads(raw)
    binding = planner.binding
    expected = dict(schema_version=1, kind='carton_corner_contact', scope='all', success=True, qualified=True,
                    executable=False, robot_commands_sent=False, recipe_sha256=binding['recipe_sha256'],
                    model_identity=binding['model_identity'], speed_percent=binding['speed_percent'],
                    tool_profile=binding['tool_profile'], probe_settings=planner.probe, corner_order=order,
                    limits=planner.scene.limits, grasp_binding=planner.scene.binding)
    proof = plan['proof']
    if any(plan.get(key) != value for key, value in expected.items()):
        raise ValueError('The virtual reference differs from the current task, tool, limits, model or held grip')
    if proof.get('reference_sha256') != binding['reference_sha256'] or proof.get('complete') is not True:
        raise ValueError('The virtual reference is not complete or uses different drawing evidence')
    names = tuple(plan['start'])
    if (set(names) != set(joint_names) or set(names) != set(plan['end'])
            or not _close(plan['start'], planner.scene.start, names)
            or not _close(plan['end'], planner.scene.start, names)
            or proof.get('corner_ids') != order or not np.isclose(_duration(plan['sequence']),
                                                                proof['nominal_duration_s'], rtol=0., atol=1e-8)):
        raise ValueError('The virtual reference does not match the current four-arm start, end or checked route')
    sequence = plan['sequence']
    limits = _cell_limits(planner)
    for item in sequence:
        if item.get('kind') != 'motion':
            continue
        group = item['group']
        if (group['phase'].startswith(('probe_', 'approach_', 'retreat_', 'reverse_'))
                or float(group.get('duration_s', 0.)) < 15.):
            continue
        trajectories = group.get('trajectories')
        if (not isinstance(trajectories, dict) or not trajectories
                or any(not isinstance(tr, dict) or not tr.get('points')
                       for tr in trajectories.values())):
            continue
        # A reused non-contact transfer may still be unnecessarily slow at the
        # current cell limits; retime it in the shared chord/TOPP form.
        new_trajs, eff, retimed = retime_trajectory_group(
            trajectories, limits, envelope=planner.scene.envelope)
        if retimed:
            duration = max(float(tr['duration_s']) for tr in new_trajs.values())
            group['trajectories'] = new_trajs
            group['duration_s'] = duration
            if isinstance(group.get('qualification'), dict):
                group['qualification']['timing_efficiency'] = eff
    return dict(proof, nominal_duration_s=_duration(sequence),
                input_corner_plan_sha256=expected_sha256), sequence
