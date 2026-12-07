#!/usr/bin/env python3
"""Execute the single-corner commissioning branch bound to Motion Review."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from carton_drawing_limits import drawing_envelope, drawing_limits
from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import model_identity

try:
    from air_review_store import ReviewStore
except ModuleNotFoundError:
    from uwa_cell_tasks.motion_review import ReviewStore
try:
    from return_home_helpers import approval, check_start, follow_loaded, follow_unloaded
except ModuleNotFoundError:
    from execute_return_home import approval, check_start, follow_loaded, follow_unloaded
try:
    from real_seek_contact import (
        DEFAULT_TRAVEL_M, MAX_STEP_M, MAX_STEPS, MAX_TRAVEL_M, ProbeForceSession, ProbeStep, run_checked_probe,
    )
except ModuleNotFoundError:
    from uwa_cell_tasks.real_seek_contact import (
        DEFAULT_TRAVEL_M, MAX_STEP_M, MAX_STEPS, MAX_TRAVEL_M, ProbeForceSession, ProbeStep, run_checked_probe,
    )

from std_srvs.srv import Trigger
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_gripper_control.api import endpoint
from uwa_cell_gripper_control.client import read_register_status
from uwa_cell_motion.common import config
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.minimal_execution import MinimalHardwareClient
from uwa_cell_motion.motion_envelope import MotionEnvelope
from uwa_cell_tasks.carton_review import entry_photo
from uwa_cell_tasks.reviewed_carton import check_boundaries


TASK = 'carton_corner_contact'
WORKER = 'left_rear'
HOLDERS = ('right_front', 'right_rear')
ARMS = (WORKER, *HOLDERS)
ROOT = Path('src/multi_arm_manipulation_UWA')
INVENTORY = ROOT / 'config/hardware_inventory.yaml'
HW_CONFIG = ROOT / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
MAX_FEED_M_S = .005
MAX_DEPTH_M = .003
MAX_CLEARANCE_M = .027
TRACKING_TOLERANCE_M = .00003
AXIAL_PROOF_TOLERANCE_M = .000001
CORNER_TOLERANCE_MM = 10.


def atomic_write(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def vector(values):
    positions = np.asarray(values, dtype=float)
    if positions.shape != (3,) or not np.isfinite(positions).all():
        raise ValueError('Expected a finite three-dimensional point or direction.')
    return positions


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def sha256_digest(value):
    return isinstance(value, str) and len(value) == 64 and all(ch in '0123456789abcdef' for ch in value)


def extended_probe_settings(plan, probe, travel):
    """Require the frozen geometry and recipe provenance for travel beyond the legacy cap."""
    if not finite_number(travel) or travel <= 0:
        raise ValueError('Invalid reviewed probe travel.')
    if travel <= DEFAULT_TRAVEL_M + 1e-10:
        return None
    settings = plan.get('probe_settings')
    if not isinstance(settings, dict):
        raise ValueError('Extended probe requires frozen probe settings.')
    caps = {'maximum_travel_m': MAX_TRAVEL_M, 'maximum_depth_m': MAX_DEPTH_M,
            'maximum_step_m': MAX_STEP_M, 'maximum_speed_m_s': MAX_FEED_M_S}
    if (any(not finite_number(settings.get(name)) or not 0. < settings[name] <= cap for name, cap in caps.items())
            or settings.get('threshold_n') != 4.):
        raise ValueError('Extended probe exceeds the fixed travel, depth, step, feed or force settings.')
    first = probe.get('first_possible_contact_m')
    clearance = settings.get('clearance_m')
    if (not finite_number(first) or not finite_number(clearance) or not 0. < first <= MAX_CLEARANCE_M
            or abs(first - clearance) > 1e-10 or not first < travel <= settings['maximum_travel_m'] + 1e-10
            or travel - first > settings['maximum_depth_m'] + 1e-10):
        raise ValueError('Extended probe travel must stay inside its checked clearance and depth limits.')
    binding = plan['grasp_binding']
    if (binding.get('corner_start') != 'measured_four_arm'
            or not all(sha256_digest(digest) for digest in (
                plan.get('recipe_sha256'), plan['tool_profile'].get('sha256'), binding.get('snapshot_sha256'),
            ))):
        raise ValueError('Extended probe lacks the frozen recipe, measured tool or four-arm start provenance.')
    return settings


def checked_axial_span(group, start, end, nominal_start, nominal_end, first_contact):
    """Validate the offline interpolant evidence against the native feature endpoint FK."""
    evidence = group['qualification']
    lo, hi = (evidence.get(key) for key in ('minimum_axial_travel_m', 'maximum_axial_travel_m'))
    tolerance = AXIAL_PROOF_TOLERANCE_M
    if (not finite_number(lo) or not finite_number(hi) or lo > hi
            or lo < nominal_start - tolerance or hi > nominal_end + tolerance
            or min(start, end) < lo - tolerance or max(start, end) > hi + tolerance):
        raise ValueError('Extended probe axial qualification does not enclose the checked step within its travel band.')
    if (not finite_number(evidence.get('first_possible_contact_m'))
            or abs(evidence['first_possible_contact_m'] - first_contact) > 1e-10
            or 'possible_contact_bound_mm' not in evidence):
        raise ValueError('Extended probe qualification does not bind the first possible contact.')
    bound = evidence['possible_contact_bound_mm']
    if bound is not None and (not finite_number(bound) or not 0. <= bound <= CORNER_TOLERANCE_MM):
        raise ValueError('Extended probe exceeds the qualified corner region.')
    if (bound is not None and hi < first_contact - tolerance
            or bound is None and hi > first_contact + tolerance):
        raise ValueError('Extended probe contact qualification starts outside the reviewed contact stage.')
    return bound


def check_group(group, start, envelope, *, probe=False):
    arms = group['arms']
    if set(arms) - set(ARMS) or (probe and arms != [WORKER]):
        raise ValueError('The contact path must move only the left-rear arm.')
    if not math.isfinite(group['duration_s']) or group['duration_s'] <= 0:
        raise ValueError('Invalid controller group duration.')
    evidence = group['qualification']
    gap = evidence['minimum_neighbor_gap_m']
    if (evidence['checked_samples'] < 2 or not math.isfinite(gap) or gap < .04
            or not 0 <= evidence['closure_error_m'] <= .0001
            or not 0 <= evidence['closure_error_rad'] <= .001):
        raise ValueError('The group does not carry the expected carton and cell geometry qualification.')
    check_boundaries(dict(start=start, groups=[group]), start, group['end'], arms)
    for arm, trajectory in group['trajectories'].items():
        points = trajectory['points']
        if points[0]['time'] != 0 or any(
                any(abs(v) > 1e-9 for v in point[field])
                for point in (points[0], points[-1]) for field in ('velocities', 'accelerations')):
            raise ValueError('Expected a rest-to-rest controller group.')
        envelope.check_trajectory(arm, points)
    return group['end']


def validated_pilot(plan, problem):
    """Validate the frozen branch graph before displaying an executable review."""
    if (plan.get('schema_version') != 1 or plan.get('kind') != TASK or plan.get('scope') != 'first'
            or plan.get('success') is not True or plan.get('executable') is not True
            or plan['proof'].get('upright_return') is not True
            or plan['tool_profile'].get('kind') != 'closed_gripper'
            or plan['model_identity'] != model_identity(problem)
            or not plan['grasp_binding'].get('run_id')):
        raise ValueError('Expected a qualified single-corner plan with measured gripper geometry and matching cell model.')
    start = plan['start']
    if set(start) != {joint for names in problem.names.values() for joint in names[:6]}:
        raise ValueError('Expected one start for all four arms.')
    limits = drawing_limits(plan['speed_percent'])
    if plan['limits'] != limits:
        raise ValueError('Task speed differs from the offline qualification.')
    probe_chain = Chain(problem.original_description, 'world', WORKER + '_tool0')
    offset = vector(plan['tool_profile']['tool0_point_m'])

    def physical_point(state):
        pose = probe_chain.forward(state)
        return pose[:3, :3] @ offset + pose[:3, 3]

    transport_envelope = drawing_envelope(problem, ARMS, plan['speed_percent'])
    before, after, probes = [], [], []
    state = start
    nominal = []
    for entry in plan['sequence']:
        if entry['kind'] == 'motion':
            group = entry['group']
            state = check_group(group, state, transport_envelope)
            (after if probes else before).append(group)
            nominal.append(group)
            continue
        if entry['kind'] != 'probe' or probes:
            raise ValueError('This commissioning review must contain exactly one probe.')
        probes.append(entry)
        axis = vector(entry['axis_world'])
        steps, bounds = entry['steps'], entry['corner_bounds_mm']
        if (abs(np.linalg.norm(axis) - 1.) > 1e-8 or not steps or len(steps) != len(bounds)
                or not any(type(bound) in (int, float) and 0 <= bound <= CORNER_TOLERANCE_MM for bound in bounds)
                or any(bound is not None and (type(bound) not in (int, float) or not math.isfinite(bound) or bound < 0)
                       for bound in bounds)):
            raise ValueError('Invalid axis or contact bounds in the corner qualification.')
        if entry['corner_id'] not in plan['tool_profile']['corners']:
            raise ValueError('The pilot corner has no measured geometry.')
        settings = extended_probe_settings(plan, entry, steps[-1]['distance_m'])
        step_limit = MAX_STEP_M if settings is None else settings['maximum_step_m']
        travel_limit = DEFAULT_TRAVEL_M if settings is None else settings['maximum_travel_m']
        if len(steps) > min(MAX_STEPS, math.ceil(travel_limit / MAX_STEP_M)):
            raise ValueError('Too many increments for the reviewed probe travel.')
        feed_limit = MAX_FEED_M_S if settings is None else settings['maximum_speed_m_s']
        probe_envelope = MotionEnvelope(
            problem.original_description, {WORKER: [dict(frame=WORKER + '_tool0', offset_m=offset.tolist())]},
            limits['joint_rad_s'], min(limits['tcp_m_s'], feed_limit),
        )
        origin = physical_point(state)
        if settings is not None and np.linalg.norm(vector(entry.get('feature_pre_world_m')) - origin) > TRACKING_TOLERANCE_M:
            raise ValueError('Extended probe feature preposition does not match the common start.')
        position, depth = state, 0.
        for step, bound in zip(steps, bounds, strict=True):
            new_depth = step['distance_m']
            if (not finite_number(new_depth) or not 0 < new_depth - depth <= step_limit + 1e-10
                    or new_depth > travel_limit + 1e-10):
                raise ValueError('The reviewed search exceeds its step or total travel bound.')
            reached = check_group(step['forward'], position, probe_envelope, probe=True)
            returned = check_group(step['reverse'], reached, probe_envelope, probe=True)
            if not all(abs(returned[j] - position[j]) <= 1e-9 for j in position):
                raise ValueError('Search endpoint is missing its exact checked reverse.')
            current_point, reached_point = physical_point(position), physical_point(reached)
            if np.linalg.norm(reached_point - current_point - (new_depth - depth) * axis) > TRACKING_TOLERANCE_M:
                raise ValueError('The controller endpoint does not follow the reviewed probe direction.')
            if settings is not None:
                if np.linalg.norm(reached_point - origin - new_depth * axis) > TRACKING_TOLERANCE_M:
                    raise ValueError('The controller endpoint drifts from the common probe start.')
                start_axial = float((current_point - origin) @ axis)
                end_axial = float((reached_point - origin) @ axis)
                first_contact = entry['first_possible_contact_m']
                qualified = checked_axial_span(step['forward'], start_axial, end_axial, depth, new_depth, first_contact)
                checked_axial_span(step['reverse'], end_axial, start_axial, depth, new_depth, first_contact)
                if qualified != bound:
                    raise ValueError('The displayed corner bound differs from the checked forward trajectory.')
            nominal.append(step['forward'])
            depth, position = new_depth, reached
        nominal.extend(step['reverse'] for step in reversed(steps))
    if (len(probes) != 1 or plan['proof']['corner_ids'] != [probes[0]['corner_id']]
            or any(abs(state[j] - plan['end'][j]) > 1e-9 for j in start)
            or any(abs(state[j] - start[j]) > 1e-6 for j in start)):
        raise ValueError('The reviewed pilot must end at its checked upright hold.')
    return before, probes[0], after, nominal, physical_point


def worker_gripper(client, profile):
    path = endpoint(WORKER, 'hardware') + '/read'
    status = read_register_status(path, lambda: client.service(Trigger, path, Trigger.Request()))
    registers = status['registers']
    expected = {'ACT': 1, 'STA': 3, 'FLT': 0, 'OBJ': 3, 'PRE': 255}
    position, measured = registers.get('POS'), profile['closed_position_raw']
    if (any(registers.get(key) != value for key, value in expected.items())
            or type(position) is not int or type(measured) is not int
            or not 240 <= position <= 255 or not 240 <= measured <= 255
            or abs(position - measured) > 2 or status.get('busy') is True):
        raise ValueError('The left-rear gripper does not match the measured closed, empty position.')
    return registers


def run(args):
    path = args.plan.parent / 'execution.json'
    with path.open('x') as stream:
        stream.write('{}\n')
    result = dict(success=False, dispatch_started=False, plan_sha256=args.sha256, segments=[])

    def save():
        atomic_write(path, result)

    save()
    try:
        raw = args.plan.read_bytes()
        if hashlib.sha256(raw).hexdigest() != args.sha256:
            raise ValueError('The uploaded corner plan differs from its reviewed digest.')
        plan = json.loads(raw)
        if not plan.get('executable'):
            raise ValueError('The corner preview has no physical contact qualification.')
        store = ReviewStore()
        status = store.status(TASK)
        if (status['settings'].get('speed_scope') != 'task' or not status['area_released']
                or status['session_id'] != args.session or status['settings']['speed_percent'] != plan['speed_percent']):
            raise ValueError('The work area or isolated corner-task speed settings changed.')
        problem = lightweight_hardware_problem(path.parent / 'native-model', config(HW_CONFIG), INVENTORY)
        before, probe, after, nominal, physical_point = validated_pilot(plan, problem)
        rotations = {arm: Chain(problem.original_description, 'world', arm + '_base').forward({})[:3, :3].tolist()
                     for arm in ARMS}
        image = entry_photo(args.photo, args.metadata, args.after, time.time(), entry_state_sha256=args.sha256)
        component = hashlib.sha256((args.sha256 + '/' + image['original_sha256']).encode()).hexdigest()
        corner = probe['corner_id']
        travel_m = probe['steps'][-1]['distance_m']
        first_contact = probe['first_possible_contact_m'] if travel_m > DEFAULT_TRAVEL_M + 1e-10 else None
        feed_limit = plan['probe_settings']['maximum_speed_m_s'] if first_contact is not None else MAX_FEED_M_S
        feed_limit = min(plan['limits']['tcp_m_s'], feed_limit)
        contact_band = (f'The first possible modeled contact is at {1000 * first_contact:g} mm of travel. '
                        f'The path ends {1000 * (travel_m - first_contact):g} mm beyond it. '
                        if first_contact is not None else '')
        description = (
            f'Inspect this current carton and the complete path to {corner}. The left-rear gripper must be closed '
            'and empty. Both right arms hold the carton still during contact. After each step of up to 0.5 mm, '
            f'The task reads all three forces. Search travel is limited to {1000 * travel_m:g} mm and feed to '
            f'{1000 * feed_limit:g} mm/s. '
            f'{contact_band}'
            'A 4 N change on either force channel ends the search. The preview shows the full checked stroke '
            'and return. An earlier contact uses the checked return from that step.'
        )
        preview = dict(plan['preview'], groups=nominal, image=image,
                       duration_s=sum(group['duration_s'] for group in nominal))
        meta = dict(task=TASK, stage='contact', risk='high', summary='First real carton corner contact',
                    reason=description, arms=list(ARMS), components=[component],
                    duration_s=preview['duration_s'], speed_percent=plan['speed_percent'],
                    joint_limit_rad_s=plan['limits']['joint_rad_s'], scene_session=args.session, requires_area=True,
                    capture_sha256=image['original_sha256'],
                    first_corner=corner, search_travel_m=travel_m, probe_feed_m_s=feed_limit)
        if first_contact is not None:
            meta.update(first_possible_contact_m=first_contact, permitted_depth_m=travel_m - first_contact)
        operation = f'carton-corner/{path.parent.name}/{component}'
        result['corner_id'] = corner
        trace_path = path.with_name('contact-trace.jsonl')

        def trace(event):
            with trace_path.open('a') as stream:
                stream.write(json.dumps(event, allow_nan=False) + '\n')

        with approval(store, operation, meta, preview) as ticket, motion_context():
            client = MinimalHardwareClient(problem, 'hardware', ARMS)
            try:
                client.connect()
                check_start(client, plan['start'], ARMS)
                result['worker_gripper'] = worker_gripper(client, plan['tool_profile'])
                save()
                store.begin_component(ticket, component, 'contact')

                def check_motion(group):
                    store.check_active(ticket, component, 'contact')
                    check_start(client, group['start'], ARMS)

                def send(group):
                    check_motion(group)
                    segment = dict(phase=group['phase'], arms=group['arms'], executed=False)
                    result['segments'].append(segment)
                    result['dispatch_started'] = True
                    save()
                    print('CORNER_PHASE ' + json.dumps(dict(phase=group['phase'], state='running')), flush=True)
                    if len(group['arms']) > 1:
                        follow_loaded(client, group, segment)
                    else:
                        follow_unloaded(client, group, segment)
                    client.wait(lambda: all(not (client.protection_status or {}).get('arms', {}).get(arm, {}).get(
                        'action_active') for arm in group['arms']), timeout=3.)
                    check_start(client, group['end'], ARMS)
                    segment['measured_contact_point_world_m'] = physical_point(client.positions).tolist()
                    save()
                    print('CORNER_PHASE ' + json.dumps(dict(phase=group['phase'], state='done')), flush=True)

                for group in before:
                    send(group)
                steps = [ProbeStep(**step) for step in probe['steps']]
                preposition = physical_point(client.positions)
                observed_points = {0.: preposition}
                forward_depth = {id(step.forward): step.distance_m for step in steps}
                bounds = dict(zip((step.distance_m for step in steps), probe['corner_bounds_mm'], strict=True))

                def probe_send(group):
                    send(group)
                    if id(group) in forward_depth:
                        observed_points[forward_depth[id(group)]] = physical_point(client.positions)

                def contact_position(last_free, stopped):
                    measured = observed_points[stopped]
                    start_point = observed_points[last_free]
                    limit = bounds[stopped]
                    index = next(i for i, step in enumerate(steps) if step.distance_m == stopped)
                    previous = steps[index].forward['start']
                    target = steps[index].forward['end']
                    departure_mm = 1000 * max(np.linalg.norm(measured - physical_point(target)),
                                               np.linalg.norm(start_point - physical_point(previous)))
                    bound = limit + departure_mm if limit is not None else None
                    return dict(within_tolerance=bound is not None and bound <= CORNER_TOLERANCE_MM,
                                corner_id=corner, max_corner_error_mm=bound,
                                force_threshold_interval_world_m=[start_point.tolist(), measured.tolist()],
                                estimated_feature_position_world_m=((start_point + measured) / 2).tolist())

                with ProbeForceSession(INVENTORY, rotations, probe['axis_world'], trace=trace) as force:
                    report = run_checked_probe(steps, send=probe_send, check_start=check_motion, force=force,
                                               contact_position=contact_position, trace=trace,
                                               max_travel_m=(plan['probe_settings']['maximum_travel_m']
                                                             if first_contact is not None else DEFAULT_TRAVEL_M))
                result['probe'] = report
                save()
                if not report['retracted'] and not report.get('at_preposition'):
                    raise RuntimeError(report.get('error') or 'The checked probe retreat could not be confirmed.')
                for group in after:
                    send(group)
            finally:
                client.destroy_node()
        result.update(success=True, completed_at=time.time(), phase='CARTON_CORNER_ATTEMPT_COMPLETED',
                      contact_confirmed=result['probe']['outcome'] == 'contact_found')
    except BaseException as error:
        result['error'] = str(error) or 'Contact attempt interrupted.'
        raise
    finally:
        save()
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('plan', 'photo', 'metadata'):
        parser.add_argument('--' + name, type=Path, required=True)
    for name in ('sha256', 'session'):
        parser.add_argument('--' + name, required=True)
    parser.add_argument('--after', type=float, required=True)
    print(json.dumps(run(parser.parse_args())))
