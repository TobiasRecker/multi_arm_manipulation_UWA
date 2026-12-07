"""Bind the checked carton pilot to the observed start and review preview."""

import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from carton_sync_standoff import (CARTON_GRIP_FORCE_RAW, CARTON_GRIP_SPEED_RAW, DEFAULT_STANDOFF_MM,
                                  pilot_phases, pilot_reference_matches, pilot_standoff_mm)
from carton_sync_tracking import (ARMS, HOLDERS, PILOT_FOREARM_FLANGE_MIN_M, Reference, WORKER,
                                  pilot_command_limits, pilot_controller_parameters)
from uwa_cell_motion.common import ROBOT_IDS, joint_names
from uwa_cell_tasks.motion_review import caps
from uwa_cell_tasks.reviewed_carton import check_boundaries


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load(path):
    return json.loads(path.read_bytes())


ALL_JOINTS = [name for arm in ROBOT_IDS for name in joint_names(arm)]
WORKER_JAW = f'{WORKER}_robotiq_85_left_knuckle_joint'


def timed_groups(controller, standoff_mm=DEFAULT_STANDOFF_MM, *, close_on_return=False, close_mid_cycle=False,
                 full_grasp=False):
    periodic = pilot_phases(standoff_mm, close_on_return=close_on_return, close_mid_cycle=close_mid_cycle,
                            full_grasp=full_grasp)
    required_stages = ('enter_standoff', *periodic)
    joints = controller['joint_names']
    if joints != ALL_JOINTS:
        raise ValueError('The pilot must bind all 24 arm joints in calibrated model order.')
    names = {arm: joint_names(arm) for arm in ARMS}
    indices = {arm: [joints.index(name) for name in names[arm]] for arm in ARMS}
    points = controller['points']
    times = np.asarray([point['time_s'] for point in points])
    if not np.isfinite(times).all() or times[0] != 0. or np.any(np.diff(times) <= 0.):
        raise ValueError('Invalid pilot timestamps.')
    stages = [stage['id'] for stage in controller['stages']]
    allowed_stages = (required_stages,) if close_on_return else (required_stages, ('reposition_held_carton', *required_stages))
    if tuple(stages) not in allowed_stages:
        raise ValueError('Unexpected pilot phase sequence.')
    parked = [joints.index(name) for name in joint_names('left_front')]
    fingers = points[0]['finger_positions']
    if close_on_return:
        close_stage = next(stage for stage in controller['stages'] if stage['id'] == 'close_while_moving')
        jaws = np.asarray([point['finger_positions'][WORKER_JAW] for point in points])
        before = times <= close_stage['start_s']
        after = times >= close_stage['end_s']
        if ((standoff_mm != 0 and not full_grasp) or not np.isfinite(jaws).all() or jaws[-1] <= 0. or
                not np.allclose(jaws[before], 0., rtol=0., atol=1e-4) or
                not np.allclose(jaws[after], jaws[-1], rtol=0., atol=1e-4) or np.any(np.diff(jaws) < -1e-4)):
            raise ValueError('Only the left-rear jaws may close, in the checked closing phase.')
    fixed_fingers = {joint: value for joint, value in fingers.items() if not close_on_return or joint != WORKER_JAW}
    if (fingers[WORKER_JAW] != 0. or any(
            (point['grasp_closed'] and not close_on_return) or
            any(point['finger_positions'][joint] != value for joint, value in fixed_fingers.items()) for point in points)
            or any(abs(point['positions'][index] - points[0]['positions'][index]) > 1e-10 or
                   abs(point['velocities'][index]) > 1e-10 or abs(point['accelerations'][index]) > 1e-10
                   for point in points for index in parked)):
        raise ValueError('The idle arm and the stationary grippers must keep their reviewed positions.')
    groups = []
    last = 0
    for stage in controller['stages']:
        start, end = (int(np.argmin(abs(times - stage[key]))) for key in ('start_s', 'end_s'))
        if (start != last or end <= start or
                not math.isclose(times[start], stage['start_s'], rel_tol=0., abs_tol=1e-8) or
                not math.isclose(times[end], stage['end_s'], rel_tol=0., abs_tol=1e-8)):
            raise ValueError('A reviewed stage does not align with its trajectory knots.')
        last = end
        phase_times = times[start:end + 1] - times[start]
        if stage['id'] not in periodic:
            # Use the same exact nanosecond coordinates as the outgoing JTC message.
            phase_times = (np.rint(times[start:end + 1] * 1e9) - round(times[start] * 1e9)) / 1e9
        duration = float(phase_times[-1])
        moving = {'reposition_held_carton': HOLDERS, 'enter_standoff': (WORKER,)}.get(stage['id'], ARMS)
        group = dict(phase=stage['id'], start=dict(zip(joints, points[start]['positions'], strict=True)),
                     arms=list(moving), trajectories={}, duration_s=duration)
        for arm, columns in indices.items():
            track = [dict(time=float(elapsed), **{
                key: [point[key][index] for index in columns] for key in ('positions', 'velocities', 'accelerations')
            }) for elapsed, point in zip(phase_times, points[start:end + 1], strict=True)]
            if arm in moving:
                group['trajectories'][arm] = dict(joint_names=names[arm], points=track, duration_s=duration)
            elif (not np.allclose([point['positions'] for point in track], track[0]['positions'], atol=1e-10, rtol=0.)
                  or not np.allclose([[point[key] for key in ('velocities', 'accelerations')] for point in track],
                                     0., atol=1e-10, rtol=0.)):
                raise ValueError(f'{arm} must remain stationary throughout {stage["id"]}.')
        groups.append(group)
    if last != len(points) - 1:
        raise ValueError('The approved sequence must cover the full path.')
    start = dict(zip(joints, points[0]['positions'], strict=True))
    end = dict(zip(joints, points[-1]['positions'], strict=True))
    check_boundaries(dict(start=start, groups=groups), start, end, ARMS)
    return groups, start, end


def preview_carton(controller, reference, proof):
    dimensions = np.asarray(proof['carton_geometry']['outer_dimensions_m'])
    thickness = proof['carton_geometry']['wall_thickness_m']
    # RViz uses a lightweight depiction. The offline proof checks the detailed carton meshes.
    boxes = []
    for axis, side in ((0, -1), (0, 1), (1, -1), (1, 1), (2, -1)):
        low, high = -dimensions / 2., dimensions / 2.
        if side < 0:
            high[axis] = low[axis] + thickness
        else:
            low[axis] = high[axis] - thickness
        boxes.append(dict(lo=low.tolist(), hi=high.tolist()))
    return dict(T_world_object=controller['points'][0]['carton_pose'], shell_boxes=boxes,
                attachment=dict(arm=HOLDERS[0], T_tool0_carton=reference.from_tcp[HOLDERS[0]].tolist()))


def build(package, snapshot_path, speed_percent, mock_path):
    proof_path = package / 'proof.json'
    snapshot, proof = load(snapshot_path), load(proof_path)
    close_on_return = proof.get('close_on_return') is True
    close_mid_cycle = proof.get('close_mid_cycle') is True
    full_grasp = proof.get('full_grasp') is True
    reopen_left_first = proof.get('reopen_left_first')
    contact_samples = proof.get('modeled_closed_contact_samples', 0)
    if (proof.get('success') is not True or proof.get('executable') is not False or
            proof.get('robot_commands_sent') is not False or proof.get('profile') != 'pilot' or
            (contact_samples <= 0 if close_on_return else contact_samples != 0) or
            proof['bound_held_run'].get('snapshot_sha256') != sha(snapshot_path) or
            snapshot['protection_backend'] != 'minimal' or snapshot['commands_sent'] != [] or
            proof['speed_percent'] != speed_percent):
        raise ValueError('The proof must bind this start, speed and Avocado carton pilot.')
    standoff_mm = pilot_standoff_mm(proof.get('approach_offsets_m'), full_grasp=full_grasp)
    if (proof.get('forearm_flange_planning_limit_m') != PILOT_FOREARM_FLANGE_MIN_M or
            proof.get('minimum_forearm_flange_m', 0.) < PILOT_FOREARM_FLANGE_MIN_M):
        raise ValueError('The full pilot must pass the left-rear forearm/flange clearance check.')
    paths = {label: package / name for label, name in (
        ('controller', 'controller.json'), ('mock_reference', 'mock_reference.json'), ('model_urdf', 'robot.urdf'))}
    for label, path in paths.items():
        if sha(path) != proof[label + '_sha256']:
            raise ValueError(f'The qualified {label} changed.')
    mock = load(mock_path)
    if (mock.get('success') is not True or mock['mock_reference_sha256'] != proof['mock_reference_sha256'] or
            mock['model_urdf_sha256'] != proof['model_urdf_sha256'] or
            mock.get('pilot_standoff_mm', DEFAULT_STANDOFF_MM) != standoff_mm or
            (mock.get('full_grasp') is True) != full_grasp or
            (mock.get('close_on_return') is True) != close_on_return or
            mock['environment']['hardware_started'] is not False or
            mock['geometry']['minimum_neighbor_gap_m'] <= .04 or
            mock['geometry'].get('minimum_forearm_flange_m', 0.) < PILOT_FOREARM_FLANGE_MIN_M):
        raise ValueError('A passed geometric replay of this exact three-controller Mock is required.')
    limits = pilot_command_limits(*caps(speed_percent), full_grasp=full_grasp)
    profiles = {arm: pilot_controller_parameters(arm, limits) for arm in ARMS}
    if mock['environment'].get('controller_profiles') != profiles:
        raise ValueError('The planned pilot speed differs from the qualified Cartesian controller profile.')
    data = load(paths['controller'])
    raw = load(paths['mock_reference'])
    reference = Reference(raw)
    groups, start, end = timed_groups(data, standoff_mm, close_on_return=close_on_return,
                                     close_mid_cycle=close_mid_cycle, full_grasp=full_grasp)
    observed = {name: angle for arm in ROBOT_IDS for name, angle in zip(
        joint_names(arm), snapshot['arms'][arm]['samples'][-1]['actual_q'], strict=True)}
    if not np.allclose(list(start.values()), [observed[name] for name in start], rtol=0., atol=1e-9):
        raise ValueError('The approved connector must start at the observed joints of all four arms.')
    split = next(i for i, group in enumerate(groups) if group['phase'] == 'start_periodic_motion')
    start_cartesian = groups[split]['start']
    connector_end = groups[split - 1]['trajectories']
    if (any(not np.allclose([start_cartesian[name] for name in joint_names(arm)], reference.initial[arm],
                            rtol=0., atol=1e-9) for arm in ARMS) or
            any(abs(value) > 1e-8 for trajectory in connector_end.values() for key in ('velocities', 'accelerations')
                for value in trajectory['points'][-1][key])):
        raise ValueError('The connector must hand off at rest to the exact MATCH reference start.')
    if (not pilot_reference_matches(raw, standoff_mm, full_grasp=full_grasp, speed_percent=speed_percent) or
            not math.isclose(sum(group['duration_s'] for group in groups[split:]), reference.times[-1], abs_tol=1e-8)):
        raise ValueError('The periodic reference must retain its checked timing and approach offsets.')
    preview = dict(start={**start, **data['points'][0]['finger_positions']}, robot_description=paths['model_urdf'].read_text(),
                   groups=groups, duration_s=proof['duration_s'], carton=preview_carton(data, reference, proof))
    closure = None
    if close_on_return:
        first = next(stage for stage in data['stages'] if stage['id'] == groups[split]['phase'])
        closing = next(stage for stage in data['stages'] if stage['id'] == 'close_while_moving')
        window_start = closing['start_s'] - first['start_s']
        window_end = closing['end_s'] - first['start_s']
        closure = dict(arm=WORKER, phase_s=window_start,
                       end_s=window_end, force_raw=CARTON_GRIP_FORCE_RAW,
                       speed_raw=CARTON_GRIP_SPEED_RAW)
        if close_mid_cycle and (delay := proof.get('measured_contact_delay_s')) is not None:
            if not math.isfinite(delay) or not 0. < delay <= window_end - window_start:
                raise ValueError('The measured contact delay must fit the checked closing window.')
            closure.update(phase_s=window_end - delay, measured_contact_delay_s=delay)
        jaw_points = [dict(time=max(0., point['time_s'] - closing['start_s']),
                           positions=[point['finger_positions'][WORKER_JAW]]) for point in data['points']
                      if closing['start_s'] - 1e-8 <= point['time_s'] <= closing['end_s'] + 1e-8]
        preview['groups'] = [dict(group, tool_trajectory=dict(joint_names=[WORKER_JAW], points=jaw_points))
                             if group['phase'] == 'close_while_moving' else group for group in groups]
        if reopen_left_first:
            preview_duration = 4.
            illustrated_jaw = proof['nominal_closed_jaw_rad']
            preview['start'][WORKER_JAW] = illustrated_jaw
            joints = joint_names(WORKER)
            stationary = [start[joint] for joint in joints]
            preview['groups'].insert(0, dict(
                phase='open_left_rear_with_arms_stationary', start=start, arms=[WORKER],
                trajectories={WORKER: dict(joint_names=joints, points=[
                    dict(time=0., positions=stationary), dict(time=preview_duration, positions=stationary)])},
                tool_trajectory=dict(joint_names=[WORKER_JAW], points=[
                    dict(time=0., positions=[illustrated_jaw]), dict(time=preview_duration, positions=[0.])]),
                duration_s=preview_duration))
            preview['duration_s'] += preview_duration
    return dict(version=1, kind='carton_sync_pilot', model_identity=snapshot['model_identity'],
                protection_signature=snapshot['model_signature'],
                speed_percent=speed_percent, command_limits=limits, start=start, end=end, phases=groups,
                cartesian_phase_index=split, pilot_standoff_mm=standoff_mm, preview=preview, duration_s=proof['duration_s'],
                pilot_carton_raise_mm=proof.get('pilot_carton_raise_mm', 0),
                closure=closure,
                close_mid_cycle=close_mid_cycle, full_grasp=full_grasp, reopen_left_first=bool(reopen_left_first),
                rotation_amplitudes_deg=proof['rotation_amplitudes_deg'],
                reference=raw, binding=proof['bound_held_run'], mock_sha256=sha(mock_path),
                proof_sha256=sha(proof_path), controller_sha256=proof['controller_sha256'],
                mock_review=dict(tcp_error_m=mock['replay']['tcp_position_error_m']['max'],
                                 minimum_projected_tcp_offset_m=mock['replay'].get('minimum_projected_tcp_offset_m'),
                                 holder_spread_m=mock['replay']['holder_object_position_spread_m']['max'],
                                 neighbor_gap_m=mock['geometry']['minimum_neighbor_gap_m'],
                                 forearm_flange_m=mock['geometry']['minimum_forearm_flange_m'],
                                 contact_samples=mock['geometry'].get('contact_samples')))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--snapshot', type=Path, required=True)
    parser.add_argument('--speed-percent', type=float, required=True)
    parser.add_argument('--mock-report', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    plan = build(args.package, args.snapshot, args.speed_percent, args.mock_report)
    args.output.write_text(json.dumps(plan, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
