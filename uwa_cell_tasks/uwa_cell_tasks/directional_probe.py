"""Portable contract for the reviewed, continuous N100 probe."""

import math

import numpy as np

from uwa_cell_motion.common import ROBOT_IDS, joint_names
from uwa_cell_motion.motion_envelope import MotionEnvelope
from uwa_cell_tasks.reviewed_carton import TRACKING_TOLERANCE, bernstein_controls, check_boundaries


SCHEMA = 'directional-probe-v1'
JOINTS = tuple(joint for arm in ROBOT_IDS for joint in joint_names(arm))
MARGIN_M = .040
JOINT_LIMIT_RAD_S = .1
ACCELERATION_RAD_S2 = .2
JERK_RAD_S3 = 2.


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {size} finite values')
    return result


def direction(value):
    result = vector(value, 3)
    length = float(np.linalg.norm(result))
    if not length > 0. or not math.isfinite(length):
        raise ValueError('Probe direction must be nonzero')
    return result / length


def positive(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0.:
        raise ValueError(f'{name} must be finite and positive')
    return float(value)


def envelope(problem, arm, tool_point, joint_limit, tcp_limit):
    return MotionEnvelope(problem.original_description, {
        arm: [dict(frame=arm + '_tool0', offset_m=vector(tool_point, 3).tolist())],
    }, joint_limit, tcp_limit)


def return_boxes(trajectory):
    """Enclose each forward quintic and every chord from a stop back to its lower knot."""
    controls = bernstein_controls(trajectory['points'])
    return np.stack((controls.min(axis=1) - TRACKING_TOLERANCE,
                     controls.max(axis=1) + TRACKING_TOLERANCE), axis=1)


def _point(positions, time_s):
    return dict(time=time_s, positions=list(positions), velocities=[0.] * 6, accelerations=[0.] * 6)


def probe_return(probe, stopped_state, phase_s, *, problem):
    """Build a single reverse action from the actual stop using certified convex intervals."""
    group = probe['group']
    arm = group['arms'][0]
    names = joint_names(arm)
    points = group['trajectories'][arm]['points']
    limits = probe['checked_return']
    if not math.isfinite(phase_s) or phase_s < 0. or phase_s > group['duration_s'] + 1e-9:
        raise ValueError('No valid stopped trajectory phase for the checked return')
    times = [p['time'] for p in points]
    joint_boxes = return_boxes(group['trajectories'][arm])
    stop = vector([stopped_state[name] for name in names], 6)
    interval = min(len(joint_boxes) - 1, max(0, int(np.searchsorted(times, phase_s, side='right')) - 1))
    # The actual stop can fall across a knot from the settled command phase.
    # A neighboring certified interval is sufficient if it covers the entire
    # connector from the measured position, with no separate pose gate.
    for candidate in (interval, interval - 1, interval + 1):
        if 0 <= candidate < len(joint_boxes):
            lo, hi = joint_boxes[candidate]
            if np.all((lo <= stop) & (stop <= hi)):
                interval = candidate
                break
    else:
        raise ValueError('No certified return interval encloses the measured stop')
    positions = np.asarray([p['positions'] for p in points[:interval + 1]][::-1], dtype=float)
    start = {name: float(stopped_state[name]) for name in JOINTS}
    destination = dict(start, **dict(zip(names, points[0]['positions'], strict=True)))
    trajectory = [_point(stop.tolist(), 0.)]
    clock_ns = 0
    tcp = envelope(problem, arm, limits['tool0_point_m'], limits['joint_limit_rad_s'], limits['tcp_limit_m_s'])
    for box, target in zip(joint_boxes[interval::-1], positions, strict=True):
        # Every rest-to-rest quintic is a monotonic interpolation of its two
        # endpoints. The qualified joint interval covers the entire chord.
        if np.any(np.minimum(stop, target) < box[0]) or np.any(np.maximum(stop, target) > box[1]):
            raise ValueError('The measured stop cannot connect inside the checked probe return corridor')
        step = float(np.max(np.abs(stop - target)))
        if step > 1e-12:
            seconds = max(1.875 * step / limits['joint_limit_rad_s'],
                          math.sqrt((10. * math.sqrt(3.) / 3.) * step / ACCELERATION_RAD_S2),
                          (60. * step / JERK_RAD_S3) ** (1. / 3.))
            first = _point(stop.tolist(), 0.)
            last = _point(target.tolist(), max(seconds, 1e-8))
            step_ns = math.ceil(seconds * tcp.time_scale(arm, [first, last]) * 1e9)
            clock_ns += step_ns
            trajectory.append(_point(target.tolist(), clock_ns / 1e9))
        stop = target
    if len(trajectory) == 1:
        return None
    tcp.check_trajectory(arm, trajectory)
    duration = trajectory[-1]['time']
    return dict(phase='return_' + probe['label'], arms=[arm], start=start, end=destination,
                duration_s=duration, trajectories={arm: dict(joint_names=names, points=trajectory,
                                                            duration_s=duration)},
                qualification=dict(checked_samples=len(trajectory),
                                   minimum_neighbor_gap_m=limits['minimum_neighbor_gap_m'],
                                   corridor='bounded_controller_intervals'))


def validate_probe_plan(plan, problem):
    """Recheck the command interface, per-arm envelopes and phase bindings on N100."""
    arm, holders = plan['arm'], plan['holders']
    if (plan['schema'] != SCHEMA or arm not in ROBOT_IDS or not set(holders) <= set(ROBOT_IDS) - {arm}
            or len(holders) != len(set(holders)) or plan['robot_commands_sent'] is not False):
        raise ValueError('Unexpected directional probe plan')
    speed = positive(plan['settings']['speed_m_s'], 'TCP feed')
    travel = positive(plan['settings']['max_travel_m'], 'Maximum travel')
    threshold = positive(plan['settings']['force_threshold_n'], 'Force threshold')
    joint_limit = positive(plan['limits']['joint_rad_s'], 'Joint speed limit')
    if joint_limit > JOINT_LIMIT_RAD_S:
        raise ValueError('Probe exceeds the approved arm speed')
    axis = vector(plan['axis_world'], 3)
    if not np.isclose(np.linalg.norm(axis), 1.):
        raise ValueError('The qualified direction must be normalized')
    probe_envelope = envelope(problem, arm, plan['tool0_point_m'], joint_limit, speed)
    transport_envelope = envelope(problem, arm, plan['tool0_point_m'], joint_limit, plan['limits']['tcp_m_s'])
    current = plan['start']
    corners = plan.get('scope') in ('facing', 'all')
    holder_envelopes = {rid: envelope(problem, rid, (0., 0., 0.), joint_limit, plan['limits']['tcp_m_s'])
                        for rid in holders} if corners else {}
    vector([current[name] for name in JOINTS], len(JOINTS))

    def check_group(group, before, bounds):
        if group['arms'] != [arm] or set(group['trajectories']) != {arm}:
            raise ValueError('The probe moved an unexpected arm or lost phase continuity')
        check_boundaries(dict(start=before, groups=[group]), before, group['end'], [arm])
        q = group['qualification']
        if q['checked_samples'] < 2 or not math.isfinite(q['minimum_neighbor_gap_m']) or q['minimum_neighbor_gap_m'] < MARGIN_M:
            raise ValueError('The phase has insufficient geometry evidence')
        trajectory = group['trajectories'][arm]
        points = trajectory['points']
        if (points[0]['time'] != 0. or points[-1]['time'] != group['duration_s']
                or any(float(v) != 0. for point in (points[0], points[-1])
                       for key in ('velocities', 'accelerations') for v in point[key])):
            raise ValueError('The qualified group must preserve its ordered, at-rest boundaries')
        bounds.check_trajectory(arm, points)

    contact_strokes = 0
    corner_ids = []
    for entry in plan['sequence']:
        group = entry['group']
        if entry['kind'] == 'motion':
            if corners and any(rid != arm for rid in group['arms']):
                if not set(group['arms']) <= {arm, *holders}:
                    raise ValueError('An unexpected arm moves during carton presentation')
                check_boundaries(dict(start=current, groups=[group]), current, group['end'], group['arms'])
                proof = group['qualification']
                if proof['checked_samples'] < 2 or not math.isfinite(proof['minimum_neighbor_gap_m']) or proof['minimum_neighbor_gap_m'] < MARGIN_M:
                    raise ValueError('The carton presentation has insufficient geometry evidence')
                for rid, trajectory in group['trajectories'].items():
                    bounds = transport_envelope if rid == arm else holder_envelopes[rid]
                    bounds.check_trajectory(rid, trajectory['points'])
            else:
                check_group(group, current, transport_envelope)
            current = group['end']
        elif entry['kind'] == 'probe':
            axis_valid = (np.isclose(np.linalg.norm(vector(entry['axis_world'], 3)), 1.) if corners
                          else entry['axis_world'] == plan['axis_world'])
            if (not axis_valid or entry['force_threshold_n'] != threshold
                    or positive(entry['travel_m'], 'Qualified stroke') > travel
                    or (entry['expects_contact'] is not None and type(entry['expects_contact']) is not bool)):
                raise ValueError('The stroke differs from its qualified recipe')
            record = entry['checked_return']
            proof = group['qualification']
            if (record['tool0_point_m'] != plan['tool0_point_m'] or record['joint_limit_rad_s'] != joint_limit
                    or record['tcp_limit_m_s'] != speed
                    or record['minimum_neighbor_gap_m'] != proof['minimum_neighbor_gap_m']
                    or not 0. < proof['tracking_upper_axial_travel_m'] <= entry['travel_m']
                    or record['checked_intervals'] != len(group['trajectories'][arm]['points']) - 1):
                raise ValueError('The return evidence differs from the checked stroke')
            check_group(group, current, probe_envelope)
            check_group(entry['nominal_return'], group['end'], probe_envelope)
            if entry['nominal_return']['end'] != current:
                raise ValueError('The checked return must lead back to the stroke origin')
            contact_strokes += entry['expects_contact'] is not False
            if corners:
                corner_ids.append(entry['corner_id'])
        else:
            raise ValueError('Unknown directional probe phase')
    if current != plan['end'] or contact_strokes != plan['settings']['repetitions']:
        raise ValueError('The reviewed sequence is incomplete')
    if corners:
        sides = ('max', 'min') if plan['scope'] == 'all' else ('max',)
        targets = {f'x_{x}_y_{y}_z_{z}' for x in ('min', 'max') for y in sides for z in ('min', 'max')}
        if (len(corner_ids) != len(targets) or set(corner_ids) != targets or corner_ids != plan['corner_ids']
                or plan['sequence'][-1]['group']['phase'] != f'retreat_{corner_ids[-1]}'
                or plan['sequence'][-1]['group']['arms'] != [arm]):
            raise ValueError('The corner route must cover its wall targets and end with the worker retreat')
    return True
