"""Portable contract for the reviewed, continuous N100 probe."""

import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import brentq

from uwa_cell_motion.common import ROBOT_IDS, joint_names
from uwa_cell_motion.motion_envelope import MotionEnvelope
from uwa_cell_tasks.reviewed_carton import TRACKING_TOLERANCE, bernstein_controls, check_boundaries
from uwa_cell_tasks.timing import interpolation_peak


SCHEMA = 'directional-probe-v1'
JOINTS = tuple(joint for arm in ROBOT_IDS for joint in joint_names(arm))
MARGIN_M = .040
JOINT_LIMIT_RAD_S = .1
ACCELERATION_RAD_S2 = .2
JERK_RAD_S3 = 2.
WITHDRAWAL_SPEED_FACTOR = 2.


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


def withdrawal_feed(approach, override, tcp_limit):
    requested = WITHDRAWAL_SPEED_FACTOR * approach if override is None else override
    return min(positive(requested, 'Withdrawal speed'), positive(tcp_limit, 'TCP limit'))


def return_boxes(trajectory):
    """Enclose each forward quintic and every chord from a stop back to its lower knot."""
    controls = bernstein_controls(trajectory['points'])
    return np.stack((controls.min(axis=1) - TRACKING_TOLERANCE,
                     controls.max(axis=1) + TRACKING_TOLERANCE), axis=1)


def _point(positions, time_s):
    return dict(time=time_s, positions=list(positions), velocities=[0.] * 6, accelerations=[0.] * 6)


def _continuous_return(positions, boxes, arm, tcp):
    """Join the checked reverse chords with one rest-to-rest time law."""
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(positions, axis=0), axis=1))]
    progress = distance / distance[-1]
    times = np.array([0., *(brentq(lambda t: t**3 * (10. + t * (-15. + 6. * t)) - s, 0., 1.)
                            for s in progress[1:-1]), 1.])
    spline = CubicSpline(times, positions, bc_type='clamped')
    velocities = spline(times, 1)
    accelerations = spline(times, 2)
    velocities[[0, -1]] = accelerations[[0, -1]] = 0.

    def points(scale=1., *, round_times=False):
        return [dict(time=round(float(t * scale) * 1e9) / 1e9 if round_times else float(t * scale),
                     positions=q.tolist(), velocities=(v / scale).tolist(),
                     accelerations=(a / scale**2).tolist())
                for t, q, v, a in zip(times, positions, velocities, accelerations, strict=True)]

    def outside_boxes(commands):
        controls = bernstein_controls(commands)
        return ((controls < boxes[:, 0, None, :] - 1e-12)
                | (controls > boxes[:, 1, None, :] + 1e-12)).any(axis=(1, 2))

    # The stop can sit off the nominal spline. Quench tangents at knots whose
    # controls leave the certified joint box, while keeping unaffected spans continuous.
    while True:
        bad = np.flatnonzero(outside_boxes(points()))
        if not len(bad):
            break
        knots = np.unique(np.r_[bad, bad + 1])
        if not (velocities[knots].any() or accelerations[knots].any()):
            raise ValueError('The continuous return leaves the checked probe corridor')
        velocities[knots] = accelerations[knots] = 0.

    trajectory = dict(points=points())
    scale = max(math.sqrt(interpolation_peak(trajectory, 2) / ACCELERATION_RAD_S2),
                (interpolation_peak(trajectory, 3) / JERK_RAD_S3) ** (1. / 3.))
    scale *= tcp.time_scale(arm, points(scale))
    controller_points = points(scale * 1.000001, round_times=True)
    if outside_boxes(controller_points).any():
        raise ValueError('Controller time rounding leaves the checked probe return corridor')
    return controller_points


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
    tcp = envelope(problem, arm, limits['tool0_point_m'], limits['joint_limit_rad_s'], limits['tcp_limit_m_s'])
    vertices = [stop]
    boxes = []
    for box, target in zip(joint_boxes[interval::-1], positions, strict=True):
        # Every rest-to-rest quintic is a monotonic interpolation of its two
        # endpoints. The qualified joint interval covers the entire chord.
        if np.any(np.minimum(stop, target) < box[0]) or np.any(np.maximum(stop, target) > box[1]):
            raise ValueError('The measured stop cannot connect inside the checked probe return corridor')
        step = float(np.max(np.abs(stop - target)))
        if step > 1e-12:
            vertices.append(target)
            boxes.append(box)
        stop = target
    if not boxes:
        return None
    if limits.get('continuous'):
        trajectory = _continuous_return(np.asarray(vertices), np.asarray(boxes), arm, tcp)
    else:
        trajectory = [_point(vertices[0], 0.)]
        clock_ns = 0
        for first_q, last_q in zip(vertices, vertices[1:]):
            step = float(np.max(np.abs(last_q - first_q)))
            seconds = max(1.875 * step / limits['joint_limit_rad_s'],
                          math.sqrt((10. * math.sqrt(3.) / 3.) * step / ACCELERATION_RAD_S2),
                          (60. * step / JERK_RAD_S3) ** (1. / 3.))
            first = _point(first_q, 0.)
            last = _point(last_q, max(seconds, 1e-8))
            clock_ns += math.ceil(seconds * tcp.time_scale(arm, [first, last]) * 1e9)
            trajectory.append(_point(last_q, clock_ns / 1e9))
    tcp.check_trajectory(arm, trajectory)
    duration = trajectory[-1]['time']
    return dict(phase='return_' + probe['label'], arms=[arm], start=start, end=destination,
                duration_s=duration, trajectories={arm: dict(joint_names=names, points=trajectory,
                                                            duration_s=duration)},
                qualification=dict(checked_samples=len(trajectory),
                                   minimum_neighbor_gap_m=limits['minimum_neighbor_gap_m'],
                                   corridor='bounded_controller_intervals'))


def validate_wall_targets(plan):
    """Check one straight axis and the centrally mirrored sets of wall targets."""
    axis = vector(plan['axis_world'], 3)
    targets = {'max': [], 'min': []}
    for entry in plan['sequence']:
        if entry['kind'] != 'probe':
            continue
        side = entry['corner_id'].split('_')[3]
        sign = 1. if side == 'max' else -1.
        pose = np.asarray(entry['carton_pose_world'], float)
        target = vector(entry['corner_carton_m'], 3)
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or target[1] * sign <= 0.
                or not np.allclose(-sign * pose[:3, 1], axis, atol=1e-6, rtol=0.)
                or not np.allclose(entry['axis_world'], axis, atol=1e-6, rtol=0.)
                or not np.allclose(pose[:3, :3] @ target + pose[:3, 3], entry['target_world_m'],
                                   atol=1e-6, rtol=0.)
                or entry['expects_contact'] is not True):
            raise ValueError('All wall probes must point into the carton along the common axis')
        targets[side].append(target)
    for rows in targets.values():
        if rows:
            xz = {tuple(np.round(np.asarray(row)[[0, 2]], 8)) for row in rows}
            if (len(rows) != 4 or len(xz) != 4 or len({x for x, _ in xz}) != 2
                    or len({z for _, z in xz}) != 2 or np.ptp(np.asarray(rows)[:, 1]) > 1e-6):
                raise ValueError('The four targets on each wall must form a rectangle')
    if plan['scope'] == 'all' and {tuple(np.round(row, 8)) for row in targets['max']} != {
            tuple(np.round(-row, 8)) for row in targets['min']}:
        raise ValueError('The opposite wall rectangles must mirror about the carton center')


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
    continuous_return = 'withdrawal_speed_m_s' in plan['settings']
    return_speed = plan['settings'].get('withdrawal_speed_m_s', speed)
    if continuous_return and withdrawal_feed(speed, return_speed, plan['limits']['tcp_m_s']) != return_speed:
        raise ValueError('Withdrawal exceeds the approved TCP limit')
    return_envelope = envelope(problem, arm, plan['tool0_point_m'], joint_limit, return_speed)
    current = plan['start']
    wall_sides = {'facing': ('max',), 'opposite': ('min',), 'all': ('max', 'min')}.get(plan.get('scope'))
    corners = wall_sides is not None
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
                    or record['tcp_limit_m_s'] != return_speed
                    or record.get('continuous', False) is not continuous_return
                    or record['minimum_neighbor_gap_m'] != proof['minimum_neighbor_gap_m']
                    or not 0. < proof['tracking_upper_axial_travel_m'] <= entry['travel_m']
                    or record['checked_intervals'] != len(group['trajectories'][arm]['points']) - 1):
                raise ValueError('The return evidence differs from the checked stroke')
            check_group(group, current, probe_envelope)
            check_group(entry['nominal_return'], group['end'], return_envelope)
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
        targets = {f'x_{x}_y_{y}_z_{z}' for x in ('min', 'max') for y in wall_sides for z in ('min', 'max')}
        if (len(corner_ids) != len(targets) or set(corner_ids) != targets or corner_ids != plan['corner_ids']
                or plan['sequence'][-1]['group']['phase'] != f'retreat_{corner_ids[-1]}'
                or plan['sequence'][-1]['group']['arms'] != [arm]):
            raise ValueError('The corner route must cover its wall targets and end with the worker retreat')
        if plan.get('shared_wall_axis') is True:
            validate_wall_targets(plan)
    return True
