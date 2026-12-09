"""Asset properties and contact-pair lookup for tactile localization."""

import math
import sys


ROLES = ('target', 'probe')
SUITABILITIES = ('unsuitable', 'unknown', 'limited', 'suitable')
ASSESSMENTS = ('measured', 'operator', 'estimated', 'unknown')
LIMITS = ('approach_speed_mm_s', 'peak_force_n', 'trigger_force_n')
SPEED_PRESETS_MM_S = {'slow': 10., 'normal': 17.5, 'fast': 25.}
MAX_APPROACH_SPEED_MM_S = SPEED_PRESETS_MM_S['fast']
QUALIFICATION_IDS = ('counterpart_asset_id', 'run_id')
QUALIFICATION_VALUES = ('command_speed_mm_s', 'trigger_force_n', 'test_peak_limit_n')
QUALIFICATION_RANGES = ('measured_speed_mm_s', 'measured_peak_force_n')
QUALIFICATION_COUNTS = ('contact_count', 'contacts_confirmed', 'free_strokes', 'false_triggers')


def _fields(data, required, optional=()):
    if not isinstance(data, dict) or set(required) - data.keys() or data.keys() - set(required) - set(optional):
        raise ValueError('Invalid tactile probing fields.')


def _number(value):
    return type(value) in (int, float) and 0 < value <= sys.float_info.max


def _text(value, key, max_length):
    if not isinstance(value, str) or not 0 < len(value.strip()) <= max_length:
        raise ValueError(f'Enter tactile probing {key} (1–{max_length} characters).')
    return value.strip()


def _qualification(evidence):
    _fields(evidence, QUALIFICATION_IDS, (*QUALIFICATION_VALUES, *QUALIFICATION_RANGES, *QUALIFICATION_COUNTS))
    result = dict(evidence)
    for key in QUALIFICATION_IDS:
        result[key] = _text(evidence[key], key, 150)
    for key in evidence.keys() & set(QUALIFICATION_VALUES):
        if not _number(evidence[key]):
            raise ValueError(f'Enter a positive tactile probing {key}.')
    for key in evidence.keys() & set(QUALIFICATION_RANGES):
        bounds = evidence[key]
        if not isinstance(bounds, list) or len(bounds) != 2 or not all(map(_number, bounds)) or bounds[0] > bounds[1]:
            raise ValueError(f'Enter an ordered positive tactile probing range for {key}.')
        result[key] = list(bounds)
    for key in evidence.keys() & set(QUALIFICATION_COUNTS):
        if type(evidence[key]) is not int or evidence[key] < 0:
            raise ValueError(f'Enter a non-negative tactile probing count for {key}.')
    for observed, total in (('contacts_confirmed', 'contact_count'), ('false_triggers', 'free_strokes')):
        if observed in evidence and (total not in evidence or evidence[observed] > evidence[total]):
            raise ValueError(f'Tactile probing {observed} may not exceed {total}.')
    return result


def validate_tactile_probing(profile, *, estimated=False):
    """Validate optional per-role data without deriving limits from observations."""
    _fields(profile, (), ROLES)
    result = {}
    for role, record in profile.items():
        optional = ('conditions',) if estimated else ('conditions', 'limits', 'qualification')
        _fields(record, ('suitability', 'assessment'), optional)
        assessment = record['assessment']
        if assessment not in (('estimated', 'unknown') if estimated else ASSESSMENTS):
            raise ValueError('Choose a valid tactile probing assessment.')
        if record['suitability'] not in SUITABILITIES:
            raise ValueError('Choose a valid tactile probing suitability.')
        validated = dict(record)
        if 'conditions' in record:
            validated['conditions'] = _text(record['conditions'], 'conditions', 1000)
        if 'limits' in record:
            limits = record['limits']
            _fields(limits, (), LIMITS)
            if limits and (assessment not in ('measured', 'operator') or 'conditions' not in record):
                raise ValueError('Tactile probing limits need measured or operator assessment and contact conditions.')
            if not all(map(_number, limits.values())):
                raise ValueError('Tactile probing limits must be positive finite numbers.')
            if limits.get('trigger_force_n', 0) > limits.get('peak_force_n', math.inf):
                raise ValueError('The maximum trigger force may not exceed the maximum peak force.')
            validated['limits'] = dict(limits)
        if 'qualification' in record:
            if assessment != 'measured' or 'conditions' not in record:
                raise ValueError('A tactile probing test result needs measured assessment and contact conditions.')
            validated['qualification'] = _qualification(record['qualification'])
        result[role] = validated
    return result


def contact_pair(target, probe):
    """Describe both contacting roles and the limits explicitly given by both assets."""
    assets = {'target': target, 'probe': probe}
    roles = {
        role: dict(asset_id=asset['id'], **asset.get('properties', {}).get('tactile_probing', {}).get(
            role, {'suitability': 'unknown', 'assessment': 'unknown'}))
        for role, asset in assets.items()
    }
    suitability = min((record['suitability'] for record in roles.values()), key=SUITABILITIES.index)
    target_limits, probe_limits = (roles[role].get('limits', {}) for role in ROLES)
    shared_limits = {key: min(target_limits[key], probe_limits[key]) for key in LIMITS
                     if key in target_limits and key in probe_limits}
    matching_qualifications = [role for role, counterpart in (('target', 'probe'), ('probe', 'target'))
                               if roles[role].get('qualification', {}).get('counterpart_asset_id')
                               == assets[counterpart]['id']]
    return dict(roles=roles, suitability=suitability, shared_limits=shared_limits,
                missing_limits=[key for key in LIMITS if key not in shared_limits],
                matching_qualifications=matching_qualifications,
                program_speed=dict(presets_mm_s=SPEED_PRESETS_MM_S, max_mm_s=MAX_APPROACH_SPEED_MM_S))
