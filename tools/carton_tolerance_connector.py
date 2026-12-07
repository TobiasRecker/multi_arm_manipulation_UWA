"""Qualify a separate offline connector to an adapted carton drawing entry."""

import copy

import numpy as np
from scipy.interpolate import BPoly

import plan_carton_drawing_1to1 as drawing


def _joint_state(positions, names, bounds, label):
    if any(name not in positions for name in names):
        raise ValueError(f'{label}: all 24 arm joints are required')
    state = {name: float(positions[name]) for name in names}
    for name, value in state.items():
        low, high = bounds[name]
        if not low <= value <= high:
            raise ValueError(f'{label}: {name} is nonfinite or outside joint limits')
    return state


def _qualify(case, teacher, phase_id, states):
    start, end = states[0], states[-1]
    phase, _ = drawing.qualify_controller_phase(
        teacher, phase_id, states, start, envelope=case.envelope, audit=False,
    )
    # Carry the caller's exact measured first state and adapted seam through the
    # fitter's floating-point endpoint reconstruction. Check the emitted curve.
    phase['start'], phase['end'] = start, end
    for arm, trajectory in phase['trajectories'].items():
        names = trajectory['joint_names']
        for point, state in ((trajectory['points'][0], start), (trajectory['points'][-1], end)):
            point['positions'] = [state[name] for name in names]
            point['velocities'] = [0.] * len(names)
            point['accelerations'] = [0.] * len(names)
        case.envelope.check_trajectory(arm, trajectory['points'])

    times, values = drawing.phase_controller_arrays(phase, case.names)
    spline = BPoly.from_derivatives(times, values)
    bounds = np.asarray([teacher.problem.collision.bounds[name] for name in case.names])
    if np.any(spline.c < bounds[:, 0] - 1e-10) or np.any(spline.c > bounds[:, 1] + 1e-10):
        raise ValueError(f'{phase_id}: controller interpolation exceeds a joint position limit')
    peaks = drawing._spline_derivative_peaks(spline, times)
    if peaks[2] > case.limits['acceleration_rad_s2'] + 1e-10 or peaks[3] > drawing.JERK_RAD_S3 + 1e-10:
        raise ValueError(f'{phase_id}: controller interpolation exceeds acceleration or jerk limits')
    phase.update(drawing.audit_controller_samples(
        teacher, phase_id, start, case.names, drawing.interpolated_samples(times, values),
    ))
    return phase


def plan_start_connector(case, teacher, start_q, entry_q, *, worker_route=None):
    """Bind an offline four-arm snapshot to the adapted at-rest entry.

    The connector first moves the holders together while the other arms hold
    position. The worker then takes a checked direct joint-space connector.
    The caller can supply a planner for a worker route around obstructions.
    """
    teacher = copy.copy(teacher)
    teacher.speed_percent = case.proof['speed_percent']
    bounds = teacher.problem.collision.bounds
    start = _joint_state(start_q, case.names, bounds, 'Snapshot')
    entry = _joint_state(entry_q, case.names, bounds, 'Drawing entry')
    # The reference carries jaw metadata for replay. The collision model binds
    # the independently recorded closed jaw positions through teacher.nominal_jaws.
    template = next(iter(case.phases.values()))['start']
    model_jaws = {name: entry_q.get(name, template[name])
                  for names in teacher.problem.names.values() for name in names if name not in entry}
    start.update(model_jaws)
    entry_record = dict(model_jaws, **entry)
    parked = drawing.joint_names('left_front')
    if any(start[name] != entry[name] for name in parked):
        raise ValueError('Snapshot differs at the parked left-front arm')

    start_pose = drawing.measured_repeat_pose(teacher.problem, start, teacher.offsets)
    entry_pose = drawing.measured_repeat_pose(teacher.problem, entry, teacher.offsets)
    phases = []
    at_pose = start
    worker = drawing.joint_names(drawing.WORKER)
    worker_moves = any(start[name] != entry[name] for name in worker)
    if any(start[name] != entry[name] for name in teacher.names):
        states, _ = drawing._plan_bound_lift(teacher, start_pose, start, target=entry_pose, raise_first=False)
        # The corridor entry is a checked interpolant of IK solutions. Its
        # joint values can differ slightly from the exact IK target even on
        # the same branch. Accept only the established start corridor, then
        # fit and audit against the actual emitted seam below.
        if max(abs(states[-1][name] - entry[name]) for name in teacher.names) > drawing.START_TOLERANCE:
            raise ValueError('Holder connector arrives on a different joint branch')
        at_pose = dict(start, **{name: entry[name] for name in teacher.names}) if worker_moves else entry_record
        states[-1] = at_pose
        phases.append(_qualify(case, teacher, 'connect_held_carton', states))

    if worker_moves:
        try:
            phases.append(_qualify(case, teacher, 'connect_working_arm', [at_pose, entry_record]))
        except ValueError:
            if worker_route is None:
                raise
            route = worker_route(teacher, entry_pose, at_pose, entry_record)
            phases.append(_qualify(case, teacher, 'connect_working_arm', route))
    return phases
