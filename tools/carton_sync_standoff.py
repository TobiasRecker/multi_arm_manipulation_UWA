"""Supported stand-offs for the contact-free held-carton pilot."""

DEFAULT_STANDOFF_MM = 100
PILOT_STANDOFFS_MM = (DEFAULT_STANDOFF_MM, 65)


def pilot_tracking_phase(standoff_mm):
    if type(standoff_mm) is not int or standoff_mm not in PILOT_STANDOFFS_MM:
        raise ValueError('Choose a contact-free stand-off of 100 or 65 mm.')
    return f'track_at_{standoff_mm}_mm'


def pilot_standoff_mm(offsets_m):
    for standoff_mm in PILOT_STANDOFFS_MM:
        if offsets_m == [standoff_mm / 1000]:
            return standoff_mm
    raise ValueError('The contact-free pilot requires one fixed stand-off of 100 or 65 mm.')
