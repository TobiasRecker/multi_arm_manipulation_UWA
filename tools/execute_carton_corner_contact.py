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
MAX_NOMINAL_DEPTH_M = .008
MAX_CLEARANCE_M = .027
CORNER_TOLERANCE_MM = 10.
MAX_NOMINAL_CORNER_TOLERANCE_MM = 12.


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
    """Validate basic bounds when travel exceeds the default 8 mm cap."""
    if not finite_number(travel) or travel <= 0:
        raise ValueError('Invalid reviewed probe travel.')
    if travel <= DEFAULT_TRAVEL_M + 1e-6:
        return None
    settings = plan.get('probe_settings')
    if not isinstance(settings, dict):
        raise ValueError('Extended probe requires probe settings.')
    nominal = plan['tool_profile'].get('geometry_source') == 'nominal'
    caps = {'maximum_travel_m': MAX_TRAVEL_M,
            'maximum_depth_m': MAX_NOMINAL_DEPTH_M if nominal else MAX_DEPTH_M,
            'maximum_step_m': MAX_STEP_M, 'maximum_speed_m_s': MAX_FEED_M_S}
    if any(not finite_number(settings.get(name)) or not 0. < settings[name] <= cap for name, cap in caps.items()):
        raise ValueError('Extended probe exceeds the travel, depth, step or feed limits.')
    if nominal:
        first, last = (probe.get(key) for key in ('first_possible_contact_m', 'last_possible_contact_m'))
        uncertainty = settings.get('axial_uncertainty_m')
        if not (all(finite_number(value) for value in (first, last, uncertainty))
                and 0. < uncertainty <= .003 and 0. < first < last < travel
                and abs(last - first - 2 * uncertainty) < 1e-6
                and abs(first - settings['clearance_m']) < 1e-6
                and travel - first <= settings['maximum_depth_m'] + 1e-6
                and travel <= settings['maximum_travel_m'] + 1e-6):
            raise ValueError('Nominal contact interval does not match the approved search limits.')
    return settings


def checked_axial_span(group, start, end, nominal_start, nominal_end, first_contact):
    """Return the bound recorded on the probe step qualification."""
    evidence = group.get('qualification') or {}
    lo, hi = (evidence.get(key) for key in ('minimum_axial_travel_m', 'maximum_axial_travel_m'))
    if lo is not None and hi is not None and (not finite_number(lo) or not finite_number(hi) or lo > hi):
        raise ValueError('Invalid axial travel span.')
    return evidence.get('possible_contact_bound_mm')


def check_group(group, start, envelope, *, probe=False):
    arms = group['arms']
    if set(arms) - set(ARMS) or (probe and arms != [WORKER]):
        raise ValueError('The contact path must move only the left-rear arm.')
    if not math.isfinite(group['duration_s']) or group['duration_s'] <= 0:
        raise ValueError('Invalid controller group duration.')
    evidence = group['qualification']
    gap = evidence['minimum_neighbor_gap_m']
    if evidence['checked_samples'] < 2 or not math.isfinite(gap) or gap < .04:
        raise ValueError('The group does not carry the expected cell geometry qualification.')
    check_boundaries(dict(start=start, groups=[group]), start, group['end'], arms)
    for arm, trajectory in group['trajectories'].items():
        envelope.check_trajectory(arm, trajectory['points'])
    return group['end']


def corner_tolerance_mm(plan):
    """Reviewed corner tolerance: 10 mm, or up to 12 mm for the nominal pilot."""
    value = plan.get('corner_tolerance_m', CORNER_TOLERANCE_MM / 1000)
    if not finite_number(value):
        raise ValueError('Invalid corner tolerance in the reviewed plan.')
    nominal = plan.get('tool_profile', {}).get('geometry_source') == 'nominal'
    limit = MAX_NOMINAL_CORNER_TOLERANCE_MM if nominal else CORNER_TOLERANCE_MM
    tolerance = 1000 * value
    if not CORNER_TOLERANCE_MM - 1e-6 <= tolerance <= limit + 1e-6:
        raise ValueError(f'The reviewed corner tolerance {tolerance:.2f} mm exceeds the '
                         f'{"12" if nominal else "10"} mm limit.')
    return tolerance


def validated_pilot(plan, problem):
    """Validate structural pilot plan fields before execution."""
    if (plan.get('schema_version') != 1 or plan.get('kind') != TASK
            or plan.get('success') is not True or plan.get('executable') is not True
            or plan['tool_profile'].get('kind') != 'closed_gripper'):
        raise ValueError('Expected an executable corner plan with closed gripper geometry.')
    tolerance_mm = corner_tolerance_mm(plan)
    start = plan['start']
    limits = drawing_limits(plan['speed_percent'])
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
        steps, bounds = entry['steps'], entry['corner_bounds_mm']
        if not steps or len(steps) != len(bounds):
            raise ValueError('Invalid probe steps or corner bounds.')
        settings = extended_probe_settings(plan, entry, steps[-1]['distance_m'])
        feed_limit = MAX_FEED_M_S if settings is None else settings['maximum_speed_m_s']
        probe_envelope = MotionEnvelope(
            problem.original_description, {WORKER: [dict(frame=WORKER + '_tool0', offset_m=offset.tolist())]},
            limits['joint_rad_s'], min(limits['tcp_m_s'], feed_limit),
        )
        position = state
        for step in steps:
            reached = check_group(step['forward'], position, probe_envelope, probe=True)
            check_group(step['reverse'], reached, probe_envelope, probe=True)
            nominal.append(step['forward'])
            position = reached
        nominal.extend(step['reverse'] for step in reversed(steps))
    if len(probes) != 1:
        raise ValueError('Expected exactly one probe entry.')
    return before, probes[0], after, nominal, physical_point, tolerance_mm


def worker_gripper(client, profile):
    path = endpoint(WORKER, 'hardware') + '/read'
    status = read_register_status(path, lambda: client.service(Trigger, path, Trigger.Request()))
    registers = status['registers']
    position = registers.get('POS')
    nominal = profile.get('geometry_source') == 'nominal'
    closed = type(position) is int and position >= (240 if nominal else 220)
    if (registers.get('ACT') != 1 or registers.get('STA') != 3 or registers.get('FLT') != 0
            or not closed or status.get('busy') is True or (nominal and registers.get('OBJ') != 3)):
        raise ValueError('The left-rear gripper must be activated, idle and fully closed without the carton.'
                         if nominal else 'The left-rear gripper must be activated, idle and closed (>=220).')
    return registers


def run(args):
    path = args.plan.parent / 'execution.json'
    path.parent.mkdir(parents=True, exist_ok=True)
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
        if status['session_id'] != args.session or status['settings']['speed_percent'] != plan['speed_percent']:
            raise ValueError('Session or corner-task speed settings changed.')
        problem = lightweight_hardware_problem(path.parent / 'native-model', config(HW_CONFIG), INVENTORY)
        before, probe, after, nominal, physical_point, tolerance_mm = validated_pilot(plan, problem)
        rotations = {arm: Chain(problem.original_description, 'world', arm + '_base').forward({})[:3, :3].tolist()
                     for arm in ARMS}
        image = entry_photo(args.photo, args.metadata, args.after, time.time(), entry_state_sha256=args.sha256)
        component = hashlib.sha256((args.sha256 + '/' + image['original_sha256']).encode()).hexdigest()
        corner = probe['corner_id']
        travel_m = probe['steps'][-1]['distance_m']
        first_contact = probe.get('first_possible_contact_m') if travel_m > DEFAULT_TRAVEL_M + 1e-6 else None
        feed_limit = plan['probe_settings']['maximum_speed_m_s'] if first_contact is not None else MAX_FEED_M_S
        feed_limit = min(plan['limits']['tcp_m_s'], feed_limit)
        contact_band = (f'The first possible modeled contact is at {1000 * first_contact:g} mm of travel. '
                        f'The path ends {1000 * (travel_m - first_contact):g} mm beyond it. '
                        if first_contact is not None else '')
        if (last_contact := probe.get('last_possible_contact_m')) is not None:
            contact_band = (f'The nominal CAD geometry places first contact between {1000 * first_contact:g} '
                            f'and {1000 * last_contact:g} mm. The checked stroke ends at {1000 * travel_m:g} mm. ')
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
        meta = dict(task=TASK, stage='contact', risk='medium', summary='First real carton corner contact',
                    reason=description, arms=list(ARMS), components=[component],
                    duration_s=preview['duration_s'], speed_percent=plan['speed_percent'],
                    joint_limit_rad_s=plan['limits']['joint_rad_s'], scene_session=args.session, requires_area=False,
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
                    check_start(client, group['start'], group['arms'])

                def send(group, *, verify_start=True):
                    if verify_start:
                        check_motion(group)
                    else:
                        store.check_active(ticket, component, 'contact')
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
                    is_forward = id(group) in forward_depth
                    send(group, verify_start=False)
                    if is_forward:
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
                    world_from_carton = np.asarray(probe['T_world_carton'])
                    world_interval = np.asarray([start_point, measured])
                    carton_interval = (world_interval - world_from_carton[:3, 3]) @ world_from_carton[:3, :3]
                    return dict(within_tolerance=bound is not None and bound <= tolerance_mm,
                                corner_id=corner, max_corner_error_mm=bound,
                                force_threshold_interval_world_m=world_interval.tolist(),
                                estimated_feature_position_world_m=world_interval.mean(axis=0).tolist(),
                                force_threshold_interval_carton_m=carton_interval.tolist())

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
                    send(group, verify_start=False)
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
