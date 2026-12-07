"""Shared stand-offs and phase definitions for the held-carton pilot."""

import math

DEFAULT_STANDOFF_MM = 100
RAISED_PILOT_STANDOFF_MM = 30
NEAR_GRASP_STANDOFFS_MM = (20, 10, 0)
PILOT_STANDOFFS_MM = (DEFAULT_STANDOFF_MM, 65, RAISED_PILOT_STANDOFF_MM, *NEAR_GRASP_STANDOFFS_MM)
PILOT_CARTON_RAISE_MM = 40
RAISED_PILOT_AMPLITUDE_DEG = 10
CLOSE_ON_RETURN_PHASES = ('start_periodic_motion', 'track_at_0_mm', 'brake_with_open_gripper',
                          'close_while_moving', 'stop_upright_all_held')
CLOSE_MID_CYCLE_PHASES = ('start_periodic_motion', 'track_at_0_mm', 'close_while_moving',
                          'track_with_left_grip', 'stop_upright_all_held')
FULL_APPROACH_OFFSETS_M = (.030, .020, .010, 0.)
FULL_GRASP_STAGES = (
    ('start_periodic_motion', 0., 1.),
    ('track_at_30_mm', 1., 1.125),
    ('advance_to_20_mm', 1.125, 1.125 + 1 / 12),
    ('advance_to_10_mm', 1.125 + 1 / 12, 1.125 + 2 / 12),
    ('advance_to_grasp', 1.125 + 2 / 12, 1.375),
    ('close_while_moving', 1.375, 1.5),
    ('track_with_left_grip', 1.5, 2.),
    ('hold_while_moving', 2., 3.),
    ('stop_upright_all_held', 3., 4.),
)
CARTON_GRIP_FORCE_RAW = 0
CARTON_GRIP_SPEED_RAW = 16
# Left-rear feedback during the completed full grasp, with these raw settings.
CARTON_CONTACT_DELAY_S = 3.299435797845944
BASELINE_SPEED_PERCENT = 100 / 3


def pilot_tracking_phase(standoff_mm):
    if type(standoff_mm) is not int or standoff_mm not in PILOT_STANDOFFS_MM:
        raise ValueError('Choose a supported contact-free stand-off.')
    return f'track_at_{standoff_mm}_mm'


def pilot_standoff_mm(offsets_m, *, full_grasp=False):
    if full_grasp and offsets_m == list(FULL_APPROACH_OFFSETS_M):
        return 30
    for standoff_mm in PILOT_STANDOFFS_MM:
        if offsets_m == [standoff_mm / 1000]:
            return standoff_mm
    raise ValueError('The contact-free pilot requires one supported fixed stand-off.')


def pilot_phases(standoff_mm, *, close_on_return=False, close_mid_cycle=False, full_grasp=False):
    if full_grasp:
        return tuple(name for name, _, _ in FULL_GRASP_STAGES)
    if close_on_return:
        return CLOSE_MID_CYCLE_PHASES if close_mid_cycle else CLOSE_ON_RETURN_PHASES
    return 'start_periodic_motion', pilot_tracking_phase(standoff_mm), 'stop_upright_open'


def full_grasp_stages(speed_percent):
    if speed_percent <= BASELINE_SPEED_PERCENT:
        return FULL_GRASP_STAGES
    # Give the gripper the same closing time when each turn takes less time.
    # The approach starts earlier, while the contact target stays at mid-turn.
    shift = 1 / 16
    return (*FULL_GRASP_STAGES[:1],
            (FULL_GRASP_STAGES[1][0], FULL_GRASP_STAGES[1][1], FULL_GRASP_STAGES[1][2] - shift),
            *((name, begin - shift, end - shift) for name, begin, end in FULL_GRASP_STAGES[2:5]),
            (FULL_GRASP_STAGES[5][0], FULL_GRASP_STAGES[5][1] - shift, FULL_GRASP_STAGES[5][2]),
            *FULL_GRASP_STAGES[6:])


def full_grasp_gap(progress, stages=FULL_GRASP_STAGES):
    for (_, begin, end), start, target in zip(
            stages[2:5], FULL_APPROACH_OFFSETS_M, FULL_APPROACH_OFFSETS_M[1:]):
        if progress < begin:
            return start, 0.
        if progress < end:
            u = (progress - begin) / (end - begin)
            delta = target - start
            return (start + delta * u**3 * (10. + u * (-15. + 6. * u)),
                    delta * 30. * u**2 * (1. - u)**2 / (end - begin))
    return 0., 0.


def pilot_reference_matches(raw, standoff_mm, *, full_grasp=False, speed_percent=BASELINE_SPEED_PERCENT):
    times = raw['times_s']
    offsets = raw['left_offset_m']
    rates = raw['left_offset_rate_m_s']
    if not times or len(times) != len(offsets) or len(times) != len(rates):
        return False
    duration = times[-1]
    if not math.isfinite(duration) or duration <= 0.:
        return False
    period = duration / FULL_GRASP_STAGES[-1][2]
    stages = full_grasp_stages(speed_percent)
    for t, offset, rate in zip(times, offsets, rates, strict=True):
        if full_grasp:
            target, per_cycle = full_grasp_gap(t / period, stages)
        else:
            target, per_cycle = standoff_mm / 1000., 0.
        if (not math.isclose(offset, target, rel_tol=0., abs_tol=1e-9)
                or not math.isclose(rate, per_cycle / period, rel_tol=0., abs_tol=1e-9)):
            return False
    return True
