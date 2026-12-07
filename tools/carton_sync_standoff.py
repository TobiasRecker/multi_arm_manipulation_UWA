"""Supported stand-offs for the contact-free held-carton pilot."""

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
CARTON_GRIP_FORCE_RAW = 0
CARTON_GRIP_SPEED_RAW = 16


def pilot_tracking_phase(standoff_mm):
    if type(standoff_mm) is not int or standoff_mm not in PILOT_STANDOFFS_MM:
        raise ValueError('Choose a supported contact-free stand-off.')
    return f'track_at_{standoff_mm}_mm'


def pilot_standoff_mm(offsets_m):
    for standoff_mm in PILOT_STANDOFFS_MM:
        if offsets_m == [standoff_mm / 1000]:
            return standoff_mm
    raise ValueError('The contact-free pilot requires one supported fixed stand-off.')
