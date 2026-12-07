#!/usr/bin/env python3
"""Execute a reviewed carton pilot on the active N100 minimal runtime."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

try:
    from air_review_store import ReviewStore, SYNC_TASK, caps
    from air_review_photo import entry_photo
    from return_home_helpers import approval, check_start, follow_loaded
except ModuleNotFoundError:
    from uwa_cell_tasks.motion_review import ReviewStore, SYNC_TASK, caps
    from uwa_cell_tasks.carton_review import entry_photo
    from execute_return_home import approval, check_start, follow_loaded

from carton_sync_session import CONTROLLER, CartonSyncSession
from carton_sync_standoff import (CARTON_GRIP_FORCE_RAW, CARTON_GRIP_SPEED_RAW, DEFAULT_STANDOFF_MM,
                                  NEAR_GRASP_STANDOFFS_MM, pilot_phases, pilot_reference_matches)
from carton_sync_tracking import ARMS, HOLDERS, WORKER, pilot_command_limits
from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import model_identity
from rclpy.action import ActionClient
from scipy.spatial.transform import Rotation
from uwa_cell_gripper_control.api import CLOSE, endpoint
from uwa_cell_gripper_control.client import GripperClient
from uwa_cell_gripper_interfaces.action import GripperCommand
from uwa_cell_motion.common import config, dump
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.minimal_execution import MinimalHardwareClient
from uwa_cell_motion.protection_backend import minimal_enabled
from uwa_cell_tasks.reviewed_carton import check_boundaries, speed_envelope


ROOT = Path('src/multi_arm_manipulation_UWA')


def stage_event(phase, state):
    print('SYNC_PHASE ' + json.dumps(dict(phase=phase, state=state)), flush=True)


class MovingClosure:
    def __init__(self, client, closure, result):
        self.client, self.closure, self.result = client, closure, result
        self.action = ActionClient(client, GripperCommand, endpoint(WORKER, 'hardware') + '/operate')
        self.sent = None
        self.pending_result = None
        self.start = None
        self.orientations = deque(maxlen=16)
        if not self.action.wait_for_server(timeout_sec=5.):
            raise RuntimeError('Left-rear gripper action is unavailable.')

    def advance(self, elapsed, desired=None):
        if self.sent is None and self.closure['phase_s'] <= elapsed < self.closure['end_s']:
            goal = GripperCommand.Goal(operation=CLOSE, opening_percent=0.,
                                       force_raw=self.closure['force_raw'], speed_raw=self.closure['speed_raw'],
                                       timeout_s=15.)
            self.result['command_phase_s'] = elapsed
            self.start = time.monotonic() - elapsed
            self.sent = self.action.send_goal_async(goal, feedback_callback=self.feedback)
            self.sent.add_done_callback(self.request_result)
            stage_event('close_while_moving', 'submitted')
        if self.sent is not None and desired is not None:
            self.orientations.append((elapsed, desired[:3, :3]))
            contact = self.result.get('first_contact_report_phase_s')
            if contact is not None and 'holder_estimated_carton_speed_at_contact_rad_s' not in self.result:
                first, orientation = self.orientations[0]
                if elapsed > first:
                    angle = Rotation.from_matrix(desired[:3, :3] @ orientation.T).magnitude()
                    self.result['holder_estimated_carton_speed_at_contact_rad_s'] = float(angle / (elapsed - first))

    def feedback(self, message):
        registers = json.loads(message.feedback.status_json)['registers']
        if registers.get('PRE') == 255 and registers.get('OBJ') == 2:
            self.result.setdefault('first_contact_report_phase_s', time.monotonic() - self.start)

    def request_result(self, accepted):
        handle = accepted.result()
        if handle.accepted:
            # Request the result while following, before the server's result cache expires.
            self.pending_result = handle.get_result_async()

    def finish(self, arm_hold_phase_s):
        if self.sent is None:
            raise RuntimeError('The reviewed closing window passed before the gripper command.')
        self.client.wait(self.sent.done, timeout=3.)
        handle = self.sent.result()
        if not handle.accepted:
            raise RuntimeError('The left-rear close command was rejected.')
        self.client.wait(lambda: self.pending_result is not None, timeout=3.)
        self.client.wait(self.pending_result.done, timeout=18.)
        response = self.pending_result.result()
        answer = response.result
        self.result.update(success=answer.success, message=answer.message,
                           contact_detected=answer.contact_detected, position_raw=answer.position_raw,
                           status=json.loads(answer.status_json or '{}'), action_status=response.status)
        contact_phase = self.result.get('first_contact_report_phase_s')
        if contact_phase is not None:
            self.result['contact_reported_before_arm_hold'] = bool(contact_phase < arm_hold_phase_s)
        if not answer.success:
            detail = answer.message or f'ROS action status {response.status}, with no result message'
            raise RuntimeError('The left-rear close result was unconfirmed: ' + detail)
        if not answer.contact_detected:
            raise RuntimeError('Left rear reached its closing target without reporting contact.')


def native_validate(plan, problem):
    limits = plan['command_limits']
    speed, tcp = caps(plan['speed_percent'])
    full_grasp = plan.get('full_grasp') is True
    if (limits != pilot_command_limits(speed, tcp, full_grasp=full_grasp) or
            plan['model_identity'] != model_identity(problem) or plan['protection_signature'] != problem.signature):
        raise ValueError('The task profile or N100 cell model differs from the frozen pilot.')
    groups = plan['phases']
    check_boundaries(dict(start=plan['start'], groups=groups), plan['start'], plan['end'], ARMS)
    split = plan['cartesian_phase_index']
    entry = groups[:split]
    sequence = [(group['phase'], tuple(group['arms'])) for group in entry]
    if sequence not in ([('enter_standoff', (WORKER,))],
                         [('reposition_held_carton', HOLDERS), ('enter_standoff', (WORKER,))]):
        raise ValueError('The pilot needs separately checked transfer and left-rear entry phases.')
    standoff_mm = plan.get('pilot_standoff_mm', DEFAULT_STANDOFF_MM)
    closure = plan.get('closure')
    if plan.get('reopen_left_first') and not closure:
        raise ValueError('Reopening belongs to a reviewed moving-grasp trial.')
    periodic = pilot_phases(standoff_mm, close_on_return=bool(closure), close_mid_cycle=plan.get('close_mid_cycle'),
                            full_grasp=full_grasp)
    if [(group['phase'], tuple(group['arms'])) for group in groups[split:]] != [(phase, ARMS) for phase in periodic]:
        raise ValueError('The Cartesian phase sequence differs from the frozen pilot.')
    if closure:
        close_index = periodic.index('close_while_moving')
        phase_s = sum(group['duration_s'] for group in groups[split:split + close_index])
        end_s = phase_s + groups[split + close_index]['duration_s']
        delay = closure.get('measured_contact_delay_s')
        dispatch = end_s - delay if plan.get('close_mid_cycle') and delay is not None else phase_s
        if (standoff_mm != (30 if full_grasp else 0) or sequence != [('enter_standoff', (WORKER,))] or
                closure['arm'] != WORKER or closure['force_raw'] != CARTON_GRIP_FORCE_RAW or
                closure['speed_raw'] != CARTON_GRIP_SPEED_RAW or
                not phase_s - 1e-6 <= dispatch < end_s or
                not math.isclose(closure['phase_s'], dispatch, abs_tol=1e-6) or
                not math.isclose(closure['end_s'], end_s, abs_tol=1e-6)):
            raise ValueError('The reviewed closing command must match the left-rear closing phase.')
    if not pilot_reference_matches(plan['reference'], standoff_mm, full_grasp=full_grasp,
                                   speed_percent=plan['speed_percent']):
        raise ValueError('The Cartesian reference must retain its checked approach offsets.')
    entry_speed = min(speed, problem.cfg['command_velocity_limit_rad_s'])
    entry_envelope = speed_envelope(problem, ARMS, entry_speed, tcp)
    periodic_envelope = entry_envelope
    if full_grasp:
        # Only the synchronized Cartesian section uses the task's higher
        # command caps. Keep the common cell model and joint entry profile.
        joint_limit = limits['max_joint_velocity']
        task_cfg = dict(problem.cfg, command_velocity_limit_rad_s=joint_limit,
                        joint_velocity_limits_rad_s={arm: [joint_limit] * 6 for arm in ARMS})
        task_model = SimpleNamespace(cfg=task_cfg, original_description=problem.original_description)
        periodic_envelope = speed_envelope(task_model, ARMS, joint_limit, limits['max_linear_velocity'])
    for index, group in enumerate(groups):
        envelope = entry_envelope if index < split else periodic_envelope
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
    reopen = plan.get('reopen_left_first') is True
    if reopen:
        store.begin_component(ticket, component)
        stage_event('open_left_rear_with_arms_stationary', 'running')
        with GripperClient(WORKER) as gripper:
            opened = gripper.open(force_raw=CARTON_GRIP_FORCE_RAW, speed_raw=CARTON_GRIP_SPEED_RAW)
        result['opening'] = opened
        save()
        registers = opened['status']['registers']
        if registers.get('FLT') != 0 or not 0 <= registers.get('POS', 255) <= 25:
            raise RuntimeError('Left rear did not confirm the open target.')
        stage_event('open_left_rear_with_arms_stationary', 'done')
    client.activate(ARMS)
    closure = (MovingClosure(client, plan['closure'], result.setdefault('gripper', {}))
               if plan.get('closure') else None)
    session = CartonSyncSession(client, plan['preview']['robot_description'], plan['reference'], plan['command_limits'])
    result['controller_profiles'] = session.prepare(directory)
    save()
    if not reopen:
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
    phase_transitions = deque()
    elapsed = 0.
    for group in groups[split:]:
        phase_transitions.append((elapsed, group['phase']))
        elapsed += group['duration_s']

    def follow_phase(elapsed, desired):
        while phase_transitions and elapsed >= phase_transitions[0][0]:
            _, phase = phase_transitions.popleft()
            stage_event(phase, 'running')
        if closure:
            closure.advance(elapsed, desired)

    try:
        session.switch(CONTROLLER, session.jtc, generation, result['cartesian_activated'])
        store.check_active(ticket, component)
        session.follow(generation, result, on_phase=follow_phase)
        stage_event('stop_upright_all_held' if closure else 'stop_upright_open', 'holding')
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
    if closure:
        closure.finish(session.reference.times[-1])


def run(args):
    if not minimal_enabled():
        raise ValueError('This pilot uses the N100 minimal hardware runtime.')
    raw = args.plan.read_bytes()
    plan = json.loads(raw)
    if (hashlib.sha256(raw).hexdigest() != args.sha256 or plan.get('kind') != SYNC_TASK or
            plan.get('version') != 1):
        raise ValueError('The exact frozen contact-free pilot plan is required.')
    standoff_mm = plan.get('pilot_standoff_mm', DEFAULT_STANDOFF_MM)
    carton_raise = plan.get('pilot_carton_raise_mm', 0)
    directory = args.plan.parent
    result_path = directory / 'execution.json'
    result = dict(success=False, plan_sha256=args.sha256, pilot_standoff_mm=standoff_mm,
                  pilot_carton_raise_mm=carton_raise,
                  segments=[], cartesian_activated=[], joint_control_restored=[])
    result_path.parent.mkdir(parents=True, exist_ok=True)
    dump(result_path, result)

    def save():
        dump(result_path, result)

    try:
        store = ReviewStore()
        status = store.status(SYNC_TASK)
        if status['session_id'] != args.session:
            raise ValueError('Session changed after pilot preparation.')
        problem = lightweight_hardware_problem(directory / 'native-model', config(
            ROOT / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'), ROOT / 'config/hardware_inventory.yaml')
        native_validate(plan, problem)
        require_external_control()
        closure = plan.get('closure')
        if closure:
            with GripperClient(WORKER) as gripper:
                state = gripper.status()
            registers = state['registers']
            reopen = plan.get('reopen_left_first') is True
            expected_grip = (registers['OBJ'] == 2 and registers['POS'] > 25
                             if reopen else 0 <= registers['POS'] <= 25)
            if (not state['actuation_enabled'] or state['busy'] or not expected_grip
                    or tuple(registers[key] for key in ('ACT', 'STA', 'FLT')) != (1, 3, 0)):
                raise ValueError('The left-rear gripper does not match the reviewed starting state.')
        photo = entry_photo(args.photo, args.metadata, entry_state_sha256=args.sha256)
        component = hashlib.sha256(f"{args.sha256}/{photo['original_sha256']}".encode()).hexdigest()
        preview = {**plan['preview'], 'image': photo}
        mock = plan['mock_review']
        mock_note = (f"Mock observations · maximum left TCP deviation {mock['tcp_error_m'] * 1000:.2f} mm · "
                     f"maximum difference between holder-based carton positions {mock['holder_spread_m'] * 1000:.2f} mm · "
                     f"minimum checked neighboring-arm clearance {mock['neighbor_gap_m'] * 1000:.2f} mm · "
                     f"minimum left forearm-to-flange model clearance {mock['forearm_flange_m'] * 1000:.2f} mm.")
        if (minimum_offset := mock.get('minimum_projected_tcp_offset_m')) is not None:
            mock_note += f' Minimum projected TCP stand-off {minimum_offset * 1000:.2f} mm.'
        summary = f'Synchronize held carton · {standoff_mm} mm pilot'
        full_grasp = plan.get('full_grasp') is True
        path_note = f'Review the complete entry, steady rotation at {standoff_mm} mm, and return upright. '
        motion_note = ''
        if closure:
            summary = ('Synchronize held carton · middle of rotation' if plan.get('close_mid_cycle')
                       else 'Synchronize held carton · moving grasp')
            when = 'during steady rotation' if plan.get('close_mid_cycle') else 'during the return to upright'
            motion_note = (f'Left rear closes once {when} with '
                           f'FOR={closure["force_raw"]}, SPE={closure["speed_raw"]}. '
                           'Both right holders keep their grip. Observe pad contact and the upright hold. ')
            if full_grasp:
                summary = 'Synchronize and grasp held carton · full sequence'
                path_note = ('Left rear enters at 30 mm and advances to 20, 10, then 0 mm while the carton turns. '
                             'After closing, all three arms complete a full rotation period and settle upright. ')
            if delay := closure.get('measured_contact_delay_s'):
                motion_note += f'The command leads the target contact phase by the measured {delay:.2f} seconds. '
            if contact := mock.get('contact_samples'):
                mock_note += (f' The rigid Mock showed both pads at the mean carton pose in '
                              f'{contact["both_pads_at_mean"]} of {contact["closed"]} closed samples. ')
        elif carton_raise:
            x_angle, z_angle = plan['rotation_amplitudes_deg']
            summary += f' · raise {carton_raise} mm'
            motion_note = (f'Both right arms first raise the carton vertically by {carton_raise} mm. '
                           f'The carton turns ±{x_angle:g}° about X and ±{z_angle:g}° about Z, then stays upright at the raised height. ')
        elif standoff_mm in NEAR_GRASP_STANDOFFS_MM:
            if standoff_mm == 0:
                summary = 'Synchronize held carton · open grasp position'
            x_angle, z_angle = plan['rotation_amplitudes_deg']
            motion_note = (f'The carton turns ±{x_angle:g}° about X and ±{z_angle:g}° about Z at the current height. '
                           'Left rear stays open through the entry, rotation and upright hold. ')
        start_note = ('Confirm both right arms hold the carton. Left rear opens first while all arms stay still. '
                      'The preview illustrates the opening; the arm sequence begins after the gripper is open. '
                      if plan.get('reopen_left_first') else
                      'Confirm the intact right-hand grips and the empty open Left rear gripper. ')
        meta = dict(task=SYNC_TASK, stage='motion', risk='high' if closure else 'medium', summary=summary,
                    reason=(start_note + path_note +
                            f'{motion_note}Only Left rear moves during its entry while the right holders stay in place. '
                            'A common stop during Cartesian following ends the run. A fresh start requires a new review.\n'
                            + mock_note),
                    arms=list(ARMS), components=[component], duration_s=preview['duration_s'],
                    speed_percent=plan['speed_percent'], joint_limit_rad_s=plan['command_limits']['max_joint_velocity'],
                    tcp_limit_m_s=plan['command_limits']['max_linear_velocity'],
                    scene_session=args.session, requires_area=False, capture_sha256=photo['original_sha256'])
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
    arguments = parser.parse_args()
    arguments.plan = arguments.plan.resolve()
    print(json.dumps(run(arguments), allow_nan=False))
