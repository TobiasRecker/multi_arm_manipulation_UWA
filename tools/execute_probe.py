#!/usr/bin/env python3
"""Run one reviewed probe program on the N100 and collect the force series."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import json
import math
from pathlib import Path
import socket
import struct
import threading
import time
from uuid import uuid4

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Vector3
from unique_identifier_msgs.msg import UUID
from xacro import XacroException

from execute_return_home import (
    DEFAULT_REVIEW_TIMEOUT_S, approval, cancel_submitted_goals, check_start, follow_loaded, follow_unloaded,
    wait_for_reviewed_resume,
)
from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import model_identity
from uwa_cell_control.capture_rtde import OutputReader
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.common import config
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.minimal_execution import MinimalHardwareClient, PauseAwareClock, build_goal
from uwa_cell_tasks.carton_review import entry_photo
try:
    from probe_review_store import PROBE_TASK, ReviewStore, digest
except ModuleNotFoundError:
    from uwa_cell_tasks.motion_review import PROBE_TASK, ReviewStore, digest

try:
    from directional_probe import probe_return, validate_probe_plan
except ModuleNotFoundError:
    from uwa_cell_tasks.directional_probe import probe_return, validate_probe_plan


ROOT = Path('src/multi_arm_manipulation_UWA')
INVENTORY = ROOT / 'config/hardware_inventory.yaml'
MODEL_CONFIG = ROOT / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
SUCCESS_OUTCOMES = {'force_limit', 'travel_exhausted'}
TERMINAL_OUTCOMES = SUCCESS_OUTCOMES | {'canceled', 'measurement_unavailable', 'controller_error'}
CORNER_REVIEW_TIMEOUT_S = 30 * 60


class WrenchStream(OutputReader):
    """Independent read-only measurements. The controller owns the force decision."""

    def __init__(self, host):
        self.socket = socket.create_connection((host, 30004), timeout=2.)
        self.socket.settimeout(2.)
        try:
            if self.request(86, struct.pack('>H', 2)) != b'\x01':
                raise RuntimeError('RTDE protocol 2 rejected')
            response = self.request(
                79, struct.pack('>d', 125.) + b'timestamp,actual_q,actual_TCP_force')
            if len(response) < 2 or not response[0] or response[1:] != b'DOUBLE,VECTOR6D,VECTOR6D':
                raise RuntimeError('Probe telemetry fields unavailable')
            self.recipe = response[0]
            if self.request(83) != b'\x01':
                raise RuntimeError('Probe telemetry subscription rejected')
            self.socket.settimeout(.4)
        except BaseException:
            self.close()
            raise

    def sample(self):
        while True:
            kind, payload = self.receive()
            if kind != 85:
                continue
            if len(payload) != 105 or payload[0] != self.recipe:
                raise RuntimeError('Unexpected probe telemetry packet')
            values = struct.unpack('>13d', payload[1:])
            if not all(map(math.isfinite, values)):
                raise RuntimeError('Nonfinite probe telemetry packet')
            return dict(device_time_s=values[0], received_monotonic_s=time.monotonic(),
                        positions=values[1:7], wrench_base=values[7:])


@contextmanager
def capture_forces(profiles, arms):
    done = threading.Event()
    samples = {arm: deque(maxlen=25000) for arm in arms}
    errors = {}
    lock = threading.Lock()

    def collect(arm):
        try:
            stream = WrenchStream(profiles[arm]['ip'])
            try:
                previous = -1.
                while not done.is_set():
                    row = stream.sample()
                    if row['device_time_s'] <= previous:
                        raise RuntimeError('Probe telemetry device time did not advance')
                    previous = row['device_time_s']
                    with lock:
                        samples[arm].append(row)
            finally:
                stream.close()
        except (OSError, RuntimeError) as error:
            if not done.is_set():
                with lock:
                    errors[arm] = str(error)

    def snapshot(began, ended):
        with lock:
            return {arm: [row for row in samples[arm] if began <= row['received_monotonic_s'] <= ended]
                    for arm in arms}

    with ThreadPoolExecutor(max_workers=len(arms)) as pool:
        for arm in arms:
            pool.submit(collect, arm)
        try:
            yield snapshot, errors
        finally:
            done.set()


def force_window(rows, axis_base, began, sent, stopped, sign):
    raw = np.asarray([row['wrench_base'][:3] for row in rows], float).reshape(-1, 3)
    stamps = np.asarray([row['received_monotonic_s'] for row in rows], float)
    projected = raw @ axis_base
    tare = projected[(stamps >= began) & (stamps < sent)]
    forward = (stamps >= sent) & (stamps <= stopped)
    if len(tare) < 3 or not forward.any():
        return None
    baseline = float(np.median(tare))
    scatter = float(np.max(np.abs(np.quantile(tare, [.05, .95]) - baseline)))
    return stamps[forward], sign * (projected[forward] - baseline), scatter


def metrics(sample, rows, arm, holders, axis, rotations, began, sent, finished, point, start_q=None):
    result = {}
    q_stop = sample['stopped_positions']
    if q_stop is None:
        return result
    worker_rows = rows[arm]
    stop_point = point(q_stop)
    free_samples = [row for row in worker_rows if row['received_monotonic_s'] <= sent]
    measured_start = point(free_samples[-1]['positions']) if free_samples else None
    origin = measured_start if measured_start is not None else point(start_q) if start_q is not None else None
    result['stopped_point_world_m'] = stop_point.tolist()
    if origin is not None:
        result.update(axial_travel_at_standstill_m=float((stop_point - origin) @ axis),
                      travel_reference='native_dispatch_sample' if measured_start is not None else 'reviewed_start')
    q_hit = sample['trigger_positions']
    if sample['outcome'] != 'force_limit' or q_hit is None:
        return result
    hit_point = point(q_hit)
    result['trigger_point_world_m'] = hit_point.tolist()
    if origin is not None:
        result['axial_travel_at_trigger_m'] = float((hit_point - origin) @ axis)
    stopped_travel = float((stop_point - hit_point) @ axis)
    result['overshoot_n'] = (sample['peak_force_n'] - sample['force_threshold_n']
                             if sample['peak_force_n'] is not None else None)
    hit_stamp = sample.get('trigger_device_timestamp')
    brake_stamp = sample.get('brake_started_device_timestamp')
    stop_stamp = sample.get('stopped_device_timestamp')
    if hit_stamp is not None and brake_stamp is not None:
        result['trigger_to_brake_s'] = brake_stamp - hit_stamp
    if hit_stamp is not None and stop_stamp is not None:
        result['trigger_to_standstill_s'] = stop_stamp - hit_stamp

    # Match the worker trace by its own device timestamps. Other arms' device
    # clocks are independent, so only their N100 receipt times are compared.
    braking_travel = [float((point(row['positions']) - hit_point) @ axis) for row in worker_rows
                       if hit_stamp is not None and stop_stamp is not None
                       and hit_stamp <= row['device_time_s'] <= stop_stamp]
    result['overtravel_m'] = max(0., stopped_travel, *braking_travel)
    result['overtravel_sample_count'] = len(braking_travel) + 1
    near_hit = [row for row in worker_rows if hit_stamp is not None and
                hit_stamp - .05 <= row['device_time_s'] <= hit_stamp]
    if len(near_hit) >= 2:
        first, last = near_hit[0], near_hit[-1]
        result['approach_speed_m_s'] = float(
            (point(last['positions']) - point(first['positions'])) @ axis /
            (last['device_time_s'] - first['device_time_s']))
    if not holders:
        return result
    result['holder_corroboration'] = 'unavailable'
    if not near_hit:
        return result
    hit_host = near_hit[-1]['received_monotonic_s']
    window_start = max(sent, hit_host - .02)
    # Allow for separate 125 Hz streams and mechanical transmission lag.
    window_end = min(finished, hit_host + max(.04, result.get('trigger_to_standstill_s', 0.) + .02))
    windows = [force_window(rows[holder], rotations[holder].T @ axis, began, sent, finished, +1.)
               for holder in holders]
    if any(window is None for window in windows):
        return result
    first = max(window_start, *(w[0][0] for w in windows))
    last = min(window_end, *(w[0][-1] for w in windows))
    if first >= last:
        return result
    grid = np.unique(np.concatenate([w[0][(w[0] >= first) & (w[0] <= last)] for w in windows]))
    if not len(grid):
        return result
    total = sum(np.interp(grid, stamps, forces) for stamps, forces, _ in windows)
    peak = float(np.max(total))
    noise = sum(w[2] for w in windows)
    result.update(holder_reaction_peak_n=peak, holder_tare_scatter_n=noise,
                  holder_corroboration='confirmed' if peak >= 2. and peak > noise else 'inconclusive')
    return result


def finite(value):
    return float(value) if math.isfinite(value) else None


def positions(values):
    result = [finite(value) for value in values]
    return result if all(value is not None for value in result) else None


def run_stroke(client, arm, entry, axis_base):
    from uwa_cell_protection.srv import GetProbeStatus, PrepareProbe

    controller = ('joint_trajectory_controller' if client.mode == 'mock'
                  else 'scaled_joint_trajectory_controller')
    endpoint = f"{client.problem.profiles[arm]['namespace']}/{controller}"
    goal_id = UUID(uuid=list(uuid4().bytes))
    group = entry['group']
    threshold = entry['force_threshold_n']
    direction = Vector3(x=float(axis_base[0]), y=float(axis_base[1]), z=float(axis_base[2]))
    client.activate([arm])
    wait_for_reviewed_resume(client, [arm])
    began = time.monotonic()
    response = client.service(PrepareProbe, endpoint + '/prepare_probe',
                              PrepareProbe.Request(goal_id=goal_id, direction_base=direction,
                                                   force_threshold_n=threshold))
    if not response.success:
        raise RuntimeError(response.message)

    def status():
        response = client.service(GetProbeStatus, endpoint + '/get_probe_status',
                                  GetProbeStatus.Request(goal_id=goal_id))
        if not response.success:
            raise RuntimeError(response.message)
        return response

    deadline = time.monotonic() + 8.
    state = status()
    while state.state == 'taring' and time.monotonic() < deadline:
        client.spin_once(timeout_sec=.05)
        state = status()
    if state.state != 'ready':
        raise RuntimeError(state.message or f'Probe tare did not complete ({state.state}).')
    wait_for_reviewed_resume(client, [arm])
    goal = build_goal(group['trajectories'][arm])
    action = client.actions[arm]
    client.wait(action.server_is_ready, timeout=3.)
    start = client.get_clock().now().nanoseconds + 200_000_000
    goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec = divmod(start, 10**9)
    sent = time.monotonic()
    pending = {arm: action.send_goal_async(goal, goal_uuid=goal_id)}
    try:
        client.wait(pending[arm].done, timeout=3.)
        handle = pending[arm].result()
        if not handle.accepted:
            raise RuntimeError(f'{arm}: the prepared probe trajectory was rejected')
        result = handle.get_result_async()
        timer = PauseAwareClock()
        while not result.done():
            client.spin_once(timeout_sec=.01)
            if timer.tick(client.paused) > group['duration_s'] * 5 + 8.:
                raise TimeoutError('Probe trajectory result timed out')
        state = status()
        deadline = time.monotonic() + 5.
        while state.state not in TERMINAL_OUTCOMES and time.monotonic() < deadline:
            client.spin_once(timeout_sec=.02)
            state = status()
        if state.state not in TERMINAL_OUTCOMES:
            raise RuntimeError(f'{arm}: the probe controller did not report its final pose ({state.state}).')
        finished = time.monotonic()
    except (KeyboardInterrupt, TimeoutError):
        cancel_submitted_goals(client, pending, {}, timeout_s=1.)
        raise

    response = result.result()
    if (response.status != GoalStatus.STATUS_SUCCEEDED and state.state in SUCCESS_OUTCOMES):
        raise RuntimeError(response.result.error_string or 'Probe trajectory failed at the controller')
    fields = ('tare_force_n', 'tare_scatter_n', 'trigger_force_n', 'peak_force_n',
              'trigger_device_timestamp', 'brake_started_device_timestamp', 'stopped_device_timestamp',
              'trigger_phase_s', 'stopped_command_phase_s')
    data = {key: finite(getattr(state, key)) for key in fields}
    has_stop = data['stopped_device_timestamp'] is not None
    data.update(outcome=state.state, message=state.message, force_threshold_n=threshold,
                trigger_positions=positions(state.trigger_positions) if data['trigger_device_timestamp'] is not None else None,
                stopped_positions=positions(state.stopped_positions) if has_stop else None,
                stopped_command_positions=positions(state.stopped_command_positions) if has_stop else None,
                follow_status=response.status, forward_duration_s=finished - sent)
    return data, began, sent, finished


def series_summary(trials):
    contacts = [trial for trial in trials if trial['outcome'] == 'force_limit' and trial['expects_contact'] is not False]
    summary = dict(contacts=len(contacts), holder_confirmed=sum(
        trial.get('holder_corroboration') == 'confirmed' for trial in contacts))
    summary['holder_measurements'] = sum('holder_reaction_peak_n' in trial for trial in contacts)
    for key in ('peak_force_n', 'overshoot_n', 'overtravel_m', 'approach_speed_m_s',
                'trigger_to_brake_s', 'trigger_to_standstill_s'):
        values = np.array([trial[key] for trial in contacts if trial.get(key) is not None], float)
        if len(values):
            summary[key] = dict(min=float(values.min()), max=float(values.max()),
                                median=float(np.median(values)), sample_std=float(values.std(ddof=1))
                                if len(values) > 1 else None)
    points = np.array([trial['trigger_point_world_m'] for trial in contacts if 'trigger_point_world_m' in trial])
    if len(points) > 1:
        summary['maximum_contact_spread_m'] = max(
            float(np.linalg.norm(left - right)) for index, left in enumerate(points) for right in points[index + 1:])
    return summary


def run_sequence(client, plan, problem, result, trace_rows, save):
    arm, holders = plan['arm'], plan.get('holders', [])
    arms = [arm, *holders]
    chains = {rid: Chain(problem.original_description, 'world', rid + '_base') for rid in arms}
    rotations = {rid: chain.forward({})[:3, :3] for rid, chain in chains.items()}
    tip = Chain(problem.original_description, 'world', arm + '_tool0')
    tip_offset = np.array([*plan['tool0_point_m'], 1.])

    def point(q):
        return (tip.forward(dict(zip(problem.names[arm][:6], q, strict=True))) @ tip_offset)[:3]

    with capture_forces(problem.profiles, arms) as (samples, trace_errors):
        result['trace_errors'] = trace_errors
        completed_coupled_arms = set()
        missing_contacts = []
        for entry in plan['sequence']:
            if entry['kind'] == 'motion':
                group = entry['group']
                result['dispatch_started'] = True
                print(f'PROBE_PHASE {group["phase"]}', flush=True)
                if len(group['arms']) > 1:
                    shared_arms = completed_coupled_arms.intersection(group['arms'])
                    if shared_arms:
                        # The action result and the protection status arrive on separate channels.
                        def previous_actions_cleared():
                            channels = (client.protection_status or {}).get('arms', {})
                            return all(channels.get(rid, {}).get('action_active') is False for rid in shared_arms)

                        try:
                            client.wait(previous_actions_cleared, timeout=.5)
                        except TimeoutError:
                            pass  # follow_loaded reports any still-active controller before dispatch.
                    follow_loaded(client, group, {})
                    completed_coupled_arms = set(group['arms'])
                else:
                    follow_unloaded(client, group, {})
                    completed_coupled_arms.clear()
                continue
            completed_coupled_arms.clear()
            axis = np.asarray(entry['axis_world'], float)
            label = entry['label']
            print(f'PROBE_PHASE {label}', flush=True)
            result['dispatch_started'] = True
            stroke, began, sent, stopped = run_stroke(client, arm, entry, rotations[arm].T @ axis)
            trial = dict(label=label, expects_contact=entry['expects_contact'], **stroke)
            result['probes'].append(trial)
            trial['retreat_completed'] = False
            recoverable = (stroke['outcome'] == 'measurement_unavailable'
                           and stroke.get('stopped_device_timestamp') is not None)
            if stroke['outcome'] in SUCCESS_OUTCOMES or recoverable:
                if stroke['stopped_positions'] is None or stroke['stopped_command_phase_s'] is None:
                    raise RuntimeError('The probe result lacks the measured stop or trajectory phase for the withdrawal.')
                retreat_state = dict(entry['group']['start'])
                retreat_state.update(zip(problem.names[arm][:6], stroke['stopped_positions'], strict=True))
                retreat = probe_return(entry, retreat_state, stroke['stopped_command_phase_s'], problem=problem)
                if retreat is not None:
                    wait_for_reviewed_resume(client, [arm])
                    follow_unloaded(client, retreat, {})
                trial['retreat_completed'] = True

            try:
                # Capture and analyse after the physical withdrawal.
                rows = samples(began, stopped)
                for rid, values in rows.items():
                    trace_rows.extend(dict(arm=rid, probe=label, **row) for row in values)
                start_q = [entry['group']['start'][name] for name in problem.names[arm][:6]]
                trial.update(metrics(trial, rows, arm, holders, axis, rotations, began, sent, stopped, point, start_q))
            except (ValueError, TypeError, RuntimeError, ArithmeticError) as error:
                trial['telemetry_error'] = str(error)
            expected = {True: {'force_limit'}, False: {'travel_exhausted'}, None: SUCCESS_OUTCOMES}[entry['expects_contact']]
            result['summary'] = series_summary(result['probes'])
            save()
            if stroke['outcome'] not in expected:
                if plan.get('shared_wall_axis') and entry['expects_contact'] and stroke['outcome'] == 'travel_exhausted':
                    missing_contacts.append(label)
                    continue
                raise RuntimeError(f'{label}: {stroke["outcome"]}, expected {" or ".join(sorted(expected))}. '
                                   f'{stroke["message"]}')
        if missing_contacts:
            raise RuntimeError('No force contact within the reviewed travel at ' + ', '.join(missing_contacts) + '.')


def write(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def run(args):
    plan_path = args.plan.resolve()
    output = plan_path.parent / 'execution.json'
    result = dict(success=False, dispatch_started=False, probes=[])
    trace_rows = []
    try:
        raw = plan_path.read_bytes()
        plan = json.loads(raw)
        try:
            from uwa_cell_protection.srv import PrepareProbe
        except ImportError as error:
            raise RuntimeError('The selected N100 arm does not have the probe controller installed.') from error

        if plan.get('executable') is not True:
            raise ValueError('The probe plan must be bound to the current cell for execution.')
        problem = lightweight_hardware_problem(output.parent / 'native-probe-model', config(MODEL_CONFIG), INVENTORY)
        if plan.get('model_identity') != model_identity(problem):
            raise ValueError('The probe plan and current N100 planning model differ.')
        validate_probe_plan(plan, problem)
        arm, holders = plan['arm'], plan.get('holders', [])
        arms = [arm, *holders]
        store = ReviewStore()
        review_speed = args.review_speed_percent
        if review_speed is None:
            review_speed = store.status(PROBE_TASK)['settings']['speed_percent']
        settings = plan['settings']
        preview = plan['preview']
        image = None
        if args.photo is not None:
            image = entry_photo(args.photo, args.metadata, entry_state_sha256=digest(raw))
            preview = dict(preview, image=image)
        component = digest(raw + (image['original_sha256'].encode() if image else b''))
        meta = dict(task=PROBE_TASK, stage='motion', risk='high', arms=arms, components=[component],
                    summary='Probe the held carton' if holders else 'Directional probe',
                    reason='Review the continuous probe path, force cutoff, and checked withdrawal from each stop. '
                           f"Maximum travel {1000 * settings['max_travel_m']:g} mm. "
                           f"Requested feed {1000 * settings['speed_m_s']:g} mm/s. "
                           f"Trigger {settings['force_threshold_n']:g} N. ",
                    duration_s=preview['duration_s'], speed_percent=review_speed,
                    joint_limit_rad_s=plan['limits']['joint_rad_s'], requires_area=False)
        advance = settings.get('precontact_advance_m', 0.)
        if advance:
            meta['reason'] += f'The probe starts {1000 * advance:g} mm closer to the nominal surface. '
        if 'withdrawal_speed_m_s' in settings:
            meta['reason'] += f"Withdrawal feed limit {1000 * settings['withdrawal_speed_m_s']:g} mm/s. "
        if plan.get('shared_wall_axis'):
            meta['reason'] += 'Every stroke uses the same wall-normal approach axis in the cell. '
            if plan.get('scope') == 'all':
                meta['reason'] += 'The two rectangles mirror about the carton center. '
        if image:
            meta['capture_sha256'] = image['original_sha256']
        review_timeout_s = DEFAULT_REVIEW_TIMEOUT_S
        titles = {'facing': 'Four facing carton contacts',
                  'opposite': 'Four opposite carton contacts', 'all': 'Eight carton contacts'}
        if plan.get('scope') in titles:
            review_timeout_s = CORNER_REVIEW_TIMEOUT_S
            title = titles[plan['scope']]
            preset = settings.get('speed_preset', 'normal').capitalize()
            meta.update(summary=f'{title} · {preset}',
                        corner_count=len(plan['corner_ids']), approval_timeout_s=review_timeout_s)
            insets = sorted({round(1000 * inset, 1) for p in plan['sequence'] if p['kind'] == 'probe'
                             for inset in (p['edge_insets_m'] if 'edge_insets_m' in p else [p['wall_inset_m']])})
            distance = '–'.join(f'{value:g}' for value in (insets[0], insets[-1])) if len(insets) > 1 else f'{insets[0]:g}'
            meta['reason'] += (f'Wall targets sit {distance} mm in from each adjoining edge. '
                               'Left rear retracts and the right arms keep holding at the final position. '
                               f'The approval window is {review_timeout_s // 60} minutes.')
        elif holders:
            meta['reason'] += (f"One free stroke and {settings['repetitions']} centre contacts. "
                               'Both right arms hold and Left rear uses the closed, empty gripper.')
        result['settings'] = settings
        write(output, result)
        with motion_context():
            client = MinimalHardwareClient(problem, 'hardware', arms)
            try:
                endpoint = problem.profiles[arm]['namespace'] + '/scaled_joint_trajectory_controller/prepare_probe'
                service = client.create_client(PrepareProbe, endpoint)
                try:
                    client.wait(service.service_is_ready, timeout=10.)
                except TimeoutError as error:
                    raise RuntimeError(f'{arm}: ROS did not discover {endpoint} within 10 seconds.') from error
                finally:
                    client.destroy_client(service)
                with approval(store, 'directional-probe/' + output.parent.name + '/' + component,
                              meta, preview, timeout_s=review_timeout_s) as ticket:
                    client.connect()
                    wait_for_reviewed_resume(client, arms)
                    check_start(client, plan['start'], arms)
                    store.begin_component(ticket, component)
                    run_sequence(client, plan, problem, result, trace_rows, lambda: write(output, result))
            finally:
                client.destroy_node()
        result['success'] = True
    except (ImportError, OSError, RuntimeError, ValueError, TypeError, KeyError, XacroException, KeyboardInterrupt) as error:
        result['error'] = str(error) or 'Probe interrupted.'
    finally:
        try:
            if trace_rows:
                with output.with_name('force-trace.jsonl').open('w') as stream:
                    for row in trace_rows:
                        stream.write(json.dumps(row, allow_nan=False) + '\n')
        except OSError as error:
            result['trace_error'] = str(error)
        write(output, result)
    if not result['success']:
        print(result['error'], flush=True)
    return 0 if result['success'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', required=True, type=Path)
    parser.add_argument('--photo', type=Path)
    parser.add_argument('--metadata', type=Path)
    parser.add_argument('--review-speed-percent', type=float)
    args = parser.parse_args()
    if (args.photo is None) != (args.metadata is None):
        parser.error('--photo and --metadata are used together')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
