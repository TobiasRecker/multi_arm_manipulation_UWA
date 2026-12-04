#!/usr/bin/env python3
"""Execute the reviewed finite 100 mm pilot on the active N100 minimal runtime."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import sys
import time

try:
    from air_review_store import ReviewStore, SYNC_TASK, caps
    from return_home_helpers import approval, check_start, follow_loaded
except ModuleNotFoundError:
    from uwa_cell_tasks.motion_review import ReviewStore, SYNC_TASK, caps
    from execute_return_home import approval, check_start, follow_loaded

from carton_sync_session import CONTROLLER, CartonSyncSession
from carton_sync_tracking import ARMS, HOLDERS, PILOT_FOREARM_FLANGE_MIN_M, WORKER, pilot_command_limits
from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import model_identity
from uwa_cell_motion.common import config, dump
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.minimal_execution import MinimalHardwareClient
from uwa_cell_motion.protection_backend import minimal_enabled
from uwa_cell_tasks.carton_review import entry_photo
from uwa_cell_tasks.reviewed_carton import check_boundaries, speed_envelope


ROOT = Path('src/multi_arm_manipulation_UWA')


def stage_event(phase, state):
    print('SYNC_PHASE ' + json.dumps(dict(phase=phase, state=state)), flush=True)


def native_validate(plan, problem):
    limits = plan['command_limits']
    speed, tcp = caps(plan['speed_percent'])
    if (limits != pilot_command_limits(speed, tcp) or
            plan['model_identity'] != model_identity(problem) or plan['protection_signature'] != problem.signature):
        raise ValueError('The task profile or N100 cell model differs from the frozen pilot.')
    groups = plan['phases']
    check_boundaries(dict(start=plan['start'], groups=groups), plan['start'], plan['end'], ARMS)
    entry = groups[:plan['cartesian_phase_index']]
    sequence = [(group['phase'], tuple(group['arms'])) for group in entry]
    if (sequence not in ([('enter_standoff', (WORKER,))],
                         [('reposition_held_carton', HOLDERS), ('enter_standoff', (WORKER,))]) or
            plan.get('mock_review', {}).get('forearm_flange_m', 0.) < PILOT_FOREARM_FLANGE_MIN_M):
        raise ValueError('The pilot needs separately checked transfer and left-rear entry phases.')
    envelope = speed_envelope(problem, ARMS, speed, tcp)
    for group in groups:
        for arm, trajectory in group['trajectories'].items():
            envelope.check_trajectory(arm, trajectory['points'])


def require_external_control():
    sys.path.insert(0, str((ROOT / 'scripts').resolve()))
    from ur_bringup import load_arms
    from ur_cell_power import status

    inventory = load_arms(ROOT / 'config/hardware_inventory.yaml')
    with ThreadPoolExecutor(max_workers=len(ARMS)) as pool:
        results = list(pool.map(status, (inventory[arm] for arm in ARMS)))
    unavailable = [f"{row['arm']} ({row['code']})" for row in results
                   if row['code'] != 'ready' or row['ros_reverse_connected'] is not True]
    if unavailable:
        raise ValueError('Verify External Control in UWA Robot Power for ' + ', '.join(unavailable))


def execute_approved(client, store, ticket, component, plan, directory, result, save):
    client.connect()
    check_start(client, plan['start'], ARMS)
    store.check_active(ticket, component)
    client.activate(ARMS)
    check_start(client, plan['start'], ARMS)
    session = CartonSyncSession(client, plan['preview']['robot_description'], plan['reference'], plan['command_limits'])
    result['controller_profiles'] = session.prepare(directory)
    save()
    check_start(client, plan['start'], ARMS)
    store.begin_component(ticket, component)
    split = plan['cartesian_phase_index']
    groups = plan['phases']
    for group in groups[:split]:
        store.check_active(ticket, component)
        phase = group['phase']
        segment = dict(phase=phase, executed=False)
        result['segments'].append(segment)
        save()
        stage_event(phase, 'running')
        follow_loaded(client, group, segment)
        client.wait(lambda: all(not (client.protection_status or {}).get('arms', {}).get(arm, {}).get('action_active')
                                for arm in ARMS), timeout=3.)
        save()
        stage_event(phase, 'done')
    store.check_active(ticket, component)
    check_start(client, groups[split]['start'], ARMS)
    generation = session.protection_generation()
    try:
        session.switch(CONTROLLER, session.jtc, generation, result['cartesian_activated'])
        check_start(client, groups[split]['start'], ARMS)
        store.check_active(ticket, component)
        stage_event('track_at_100_mm', 'running')
        session.follow(generation, result)
        stage_event('stop_upright_open', 'holding')
        session.switch(session.jtc, CONTROLLER, generation, result['joint_control_restored'])
    except BaseException:
        pending = [arm for arm in result['cartesian_activated'] if arm not in result['joint_control_restored']]
        if pending:
            try:
                session.switch(session.jtc, CONTROLLER, generation, result['joint_control_restored'], arms=pending)
            except (RuntimeError, TimeoutError) as error:
                result['handoff_retained'] = str(error)
        raise
    finally:
        save()


def run(args):
    if not minimal_enabled():
        raise ValueError('This pilot uses the N100 minimal hardware runtime.')
    raw = args.plan.read_bytes()
    plan = json.loads(raw)
    if (hashlib.sha256(raw).hexdigest() != args.sha256 or plan.get('kind') != SYNC_TASK or
            plan.get('version') != 1):
        raise ValueError('The exact frozen 100 mm pilot plan is required.')
    directory = args.plan.parent
    result_path = directory / 'execution.json'
    result = dict(success=False, plan_sha256=args.sha256, segments=[], cartesian_activated=[], joint_control_restored=[])
    with result_path.open('x') as handle:
        json.dump(result, handle)

    def save():
        dump(result_path, result)

    try:
        store = ReviewStore()
        status = store.status(SYNC_TASK)
        if not status['area_released'] or status['session_id'] != args.session:
            raise ValueError('The released work area differs from the pilot preparation.')
        problem = lightweight_hardware_problem(directory / 'native-model', config(
            ROOT / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'), ROOT / 'config/hardware_inventory.yaml')
        native_validate(plan, problem)
        require_external_control()
        photo = entry_photo(args.photo, args.metadata, max(args.capture_after, status['area_released_at']),
                            time.time(), entry_state_sha256=args.sha256)
        component = hashlib.sha256(f"{args.sha256}/{photo['original_sha256']}".encode()).hexdigest()
        preview = {**plan['preview'], 'image': photo}
        mock = plan['mock_review']
        mock_note = (f"Mock observations · maximum left TCP deviation {mock['tcp_error_m'] * 1000:.2f} mm · "
                     f"maximum difference between holder-based carton positions {mock['holder_spread_m'] * 1000:.2f} mm · "
                     f"minimum checked neighboring-arm clearance {mock['neighbor_gap_m'] * 1000:.2f} mm · "
                     f"minimum left forearm-to-flange model clearance {mock['forearm_flange_m'] * 1000:.2f} mm.")
        meta = dict(task=SYNC_TASK, stage='motion', risk='high', summary='Synchronize held carton · 100 mm pilot',
                    reason=('Confirm the intact right-hand grips and the empty open Left rear gripper. Review the complete '
                            'transfer and entry, one steady rotation at a 100 mm stand-off, and the return upright. '
                            'Only Left rear moves during its entry while the right holders stay in place. '
                            'A common stop during Cartesian following ends the run. A fresh start requires a new review.\n'
                            + mock_note),
                    arms=list(ARMS), components=[component], duration_s=plan['duration_s'],
                    speed_percent=plan['speed_percent'], joint_limit_rad_s=plan['command_limits']['max_joint_velocity'],
                    scene_session=args.session, requires_area=True, capture_sha256=photo['original_sha256'])
        with approval(store, 'carton-sync/' + directory.name + '/' + args.sha256, meta, preview) as ticket:
            result['review_id'] = ticket
            require_external_control()
            with motion_context():
                client = MinimalHardwareClient(problem, 'hardware', ARMS)
                try:
                    execute_approved(client, store, ticket, component, plan, directory, result, save)
                finally:
                    client.destroy_node()
        result.update(success=True, phase='CARTON_SYNC_PILOT_COMPLETED', completed_at=time.time())
    except BaseException as error:
        result['error'] = str(error) or 'Interrupted'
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
    parser.add_argument('--capture-after', type=float, required=True)
    arguments = parser.parse_args()
    arguments.plan = arguments.plan.resolve()
    print(json.dumps(run(arguments), allow_nan=False))
