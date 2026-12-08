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

from execute_return_home import approval, cancel_submitted_goals, check_start, follow_unloaded
from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import model_identity
from uwa_cell_control.capture_rtde import OutputReader
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.common import config
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.minimal_execution import MinimalHardwareClient, PauseAwareClock, build_goal
from uwa_cell_tasks.carton_review import entry_photo
from uwa_cell_tasks.motion_review import PROBE_TASK, ReviewStore, digest

try:
    from directional_probe import probe_return, validate_probe_plan
except ModuleNotFoundError:
    from uwa_cell_tasks.directional_probe import probe_return, validate_probe_plan


ROOT = Path('src/multi_arm_manipulation_UWA')
INVENTORY = ROOT / 'config/hardware_inventory.yaml'
MODEL_CONFIG = ROOT / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
SUCCESS_OUTCOMES = {'force_limit', 'travel_exhausted'}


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
                    samples[arm].append(row)
            finally:
                stream.close()
        except (OSError, RuntimeError) as error:
            if not done.is_set():
                errors[arm] = str(error)

    with ThreadPoolExecutor(max_workers=len(arms)) as pool:
        for arm in arms:
            pool.submit(collect, arm)
        try:
            yield samples, errors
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


def metrics(sample, rows, arm, holders, axis, rotations, began, sent, finished, point):
    result = {}
    if sample['outcome'] != 'force_limit':
        return result
    q_hit, q_stop = sample['trigger_positions'], sample['stopped_positions']
    if q_hit is None or q_stop is None:
        return result
    hit_point, stop_point = point(q_hit), point(q_stop)
    result.update(trigger_point_world_m=hit_point.tolist(), stopped_point_world_m=stop_point.tolist(),
                  overtravel_m=float((stop_point - hit_point) @ axis),
                  overshoot_n=sample['peak_force_n'] - sample['force_threshold_n'])
    hit_stamp = sample.get('trigger_device_timestamp')
    brake_stamp = sample.get('brake_started_device_timestamp')
    stop_stamp = sample.get('stopped_device_timestamp')
    if hit_stamp is not None and brake_stamp is not None:
        result['trigger_to_brake_s'] = brake_stamp - hit_stamp
    if hit_stamp is not None and stop_stamp is not None:
        result['trigger_to_standstill_s'] = stop_stamp - hit_stamp

    # Match the worker trace by its own device timestamps. Other arms' device
    # clocks are independent, so only their N100 receipt times are compared.
    worker_rows = rows[arm]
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
    client.wait_unpaused()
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
    client.wait_unpaused()
    goal = build_goal(group['trajectories'][arm])
    action = client.actions[arm]
    client.wait(action.server_is_ready, timeout=3.)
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
        finished = time.monotonic()
        state = status()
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
    data.update(outcome=state.state, message=state.message, force_threshold_n=threshold,
                trigger_positions=positions(state.trigger_positions),
                stopped_positions=positions(state.stopped_positions),
                stopped_command_positions=positions(state.stopped_command_positions),
                follow_status=response.status, forward_duration_s=finished - sent)
    return data, began, sent, finished


def run_sequence(client, plan, problem, result, save):
    arm, holders = plan['arm'], plan.get('holders', [])
    arms = [arm, *holders]
    chains = {rid: Chain(problem.original_description, 'world', rid + '_base') for rid in arms}
    rotations = {rid: chain.forward({})[:3, :3] for rid, chain in chains.items()}
    tip = Chain(problem.original_description, 'world', arm + '_tool0')
    tip_offset = np.array([*plan['tool0_point_m'], 1.])

    def point(q):
        return (tip.forward(dict(zip(problem.names[arm][:6], q, strict=True))) @ tip_offset)[:3]

    trace_rows = []
    with capture_forces(problem.profiles, arms) as (samples, trace_errors):
        for entry in plan['sequence']:
            if entry['kind'] == 'motion':
                group = entry['group']
                result['dispatch_started'] = True
                print(f'PROBE_PHASE {group["phase"]}', flush=True)
                follow_unloaded(client, group, {})
                continue
            axis = np.asarray(entry['axis_world'], float)
            label = entry['label']
            print(f'PROBE_PHASE {label}', flush=True)
            result['dispatch_started'] = True
            stroke, began, sent, stopped = run_stroke(client, arm, entry, rotations[arm].T @ axis)
            trial = dict(label=label, expects_contact=entry['expects_contact'], **stroke)
            result['probes'].append(trial)
            if stroke['outcome'] in SUCCESS_OUTCOMES:
                retreat_state = dict(entry['group']['start'])
                retreat_state.update(zip(problem.names[arm][:6], stroke['stopped_positions'], strict=True))
                retreat = probe_return(entry, retreat_state, stroke['stopped_command_phase_s'], problem=problem)
                if retreat is not None:
                    follow_unloaded(client, retreat, {})
                trial['retreat_completed'] = True

            try:
                # Capture and analyse after the physical withdrawal.
                rows = {rid: [row for row in tuple(samples[rid])
                              if began <= row['received_monotonic_s'] <= stopped] for rid in arms}
                for rid, values in rows.items():
                    trace_rows.extend(dict(arm=rid, probe=label, **row) for row in values)
                trial.update(metrics(trial, rows, arm, holders, axis, rotations, began, sent, stopped, point))
            except (ValueError, TypeError, RuntimeError, ArithmeticError) as error:
                trial['telemetry_error'] = str(error)
            save()
            expected = 'force_limit' if entry['expects_contact'] else 'travel_exhausted'
            if stroke['outcome'] != expected:
                raise RuntimeError(f'{label}: {stroke["outcome"]}, expected {expected}. {stroke["message"]}')
        result['trace_errors'] = dict(trace_errors)
    return trace_rows


def write(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, allow_nan=False, indent=2) + '\n')
    temporary.replace(path)


def run(args):
    output = args.plan.parent / 'execution.json'
    result = dict(success=False, dispatch_started=False, probes=[])
    trace_rows = []
    try:
        raw = args.plan.read_bytes()
        plan = json.loads(raw)
        if plan.get('executable') is not True:
            raise ValueError('The probe plan must be bound to the current cell for execution.')
        problem = lightweight_hardware_problem(output.parent / 'native-probe-model', config(MODEL_CONFIG), INVENTORY)
        if plan.get('model_identity') != model_identity(problem):
            raise ValueError('The probe plan and current N100 planning model differ.')
        validate_probe_plan(plan, problem)
        arm, holders = plan['arm'], plan.get('holders', [])
        arms = [arm, *holders]
        store = ReviewStore()
        status = store.status(PROBE_TASK)
        settings = plan['settings']
        preview = plan['preview']
        image = None
        if args.photo is not None:
            image = entry_photo(args.photo, args.metadata, args.after, time.time(), entry_state_sha256=digest(raw))
            preview = dict(preview, image=image)
        component = digest(raw + (image['original_sha256'].encode() if image else b''))
        meta = dict(task=PROBE_TASK, stage='motion', risk='high', arms=arms, components=[component],
                    summary='Probe the held carton' if holders else 'Directional probe',
                    reason='Review the continuous probe path, force cutoff, and checked withdrawal from each stop. '
                           'For the carton pilot, both right arms hold still and Left rear uses the closed empty gripper.',
                    duration_s=preview['duration_s'], speed_percent=status['settings']['speed_percent'],
                    joint_limit_rad_s=plan['limits']['joint_rad_s'], requires_area=False)
        if image:
            meta['capture_sha256'] = image['original_sha256']
        result['settings'] = settings
        write(output, result)
        with approval(store, 'directional-probe/' + output.parent.name + '/' + component, meta, preview) as ticket:
            with motion_context():
                client = MinimalHardwareClient(problem, 'hardware', arms)
                try:
                    client.connect()
                    client.wait_unpaused()
                    check_start(client, plan['start'], arms)
                    store.begin_component(ticket, component)
                    trace_rows = run_sequence(client, plan, problem, result, lambda: write(output, result))
                finally:
                    client.destroy_node()
        result['success'] = True
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, KeyboardInterrupt) as error:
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
    parser.add_argument('--after', type=float)
    args = parser.parse_args()
    if any(item is not None for item in (args.photo, args.metadata, args.after)) and (
            args.photo is None or args.metadata is None or args.after is None):
        parser.error('--photo, --metadata and --after are used together')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
