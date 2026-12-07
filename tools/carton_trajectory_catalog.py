"""Local controller payloads and their Program Library run references.

A reference is a candidate for planning. Consumers validate its proof and
current scene and issue a new review revision for any composed motion.
"""

from bisect import bisect_right
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile


STATUSES = frozenset(('real_executed', 'offline_qualified', 'simulated'))
MAX_VARIANTS = 50
POSITION_DIVERSITY_M = .020
ORIENTATION_DIVERSITY_DEG = 3.
JOINT_DIVERSITY_RAD = .05
DIVERSITY_SAMPLES = 21
SHA256 = re.compile(r'[a-f0-9]{64}')
POINT_VECTORS = ('positions', 'velocities', 'accelerations')


def _encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(',', ':')).encode()


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def source_file(path):
    path = Path(path).resolve(strict=True)
    return dict(path=str(path), sha256=_sha(path.read_bytes()))


def _number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('Expected a finite controller value')
    return float(value)


def controller_group(group):
    """Extract the fields used by the controller or its group start check."""
    arms = list(group['arms'])
    if not arms or len(set(arms)) != len(arms) or set(arms) != group['trajectories'].keys():
        raise ValueError('Expected exactly one controller trajectory per group arm')
    start = {joint: _number(value) for joint, value in group['start'].items()}
    trajectories = {}
    duration = _number(group['duration_s'])
    for arm in arms:
        trajectory = group['trajectories'][arm]
        joints = list(trajectory['joint_names'])
        if not joints or len(set(joints)) != len(joints) or not set(joints) <= start.keys():
            raise ValueError('Controller joints must be unique and present in the group start')
        points = []
        for point in trajectory['points']:
            vectors = {name: [_number(value) for value in point[name]] for name in POINT_VECTORS}
            if any(len(values) != len(joints) for values in vectors.values()):
                raise ValueError('Controller point does not match the joint list')
            points.append(dict(time=_number(point['time']), **vectors))
        if (len(points) < 2 or points[0]['time'] != 0.
                or any(after['time'] <= before['time'] for before, after in zip(points, points[1:]))):
            raise ValueError('Expected a finite time-ordered controller trajectory starting at zero')
        end_time = points[-1]['time']
        if _number(trajectory.get('duration_s', end_time)) != end_time:
            raise ValueError('Controller trajectory duration differs from its last point')
        trajectories[arm] = dict(joint_names=joints, duration_s=end_time, points=points)
    longest = max(trajectory['duration_s'] for trajectory in trajectories.values())
    # Archived air phases store nominal durations before nanosecond rounding.
    if not math.isclose(duration, longest, rel_tol=0., abs_tol=5.01e-10):
        raise ValueError('Group duration differs from its longest controller trajectory')
    return dict(arms=arms, start=start, trajectories=trajectories, duration_s=duration)


def trajectory_sha256(groups):
    """Identify an ordered sequence of numeric controller payloads, including signed zero."""
    return _sha(_encode([controller_group(group) for group in groups]))


def _interpolated_positions(trajectory, time_s):
    points = trajectory['points']
    index = bisect_right(points, time_s, key=lambda point: point['time']) - 1
    first = points[index]
    if index == len(points) - 1 or time_s == first['time']:
        return first['positions']
    second = points[index+1]
    interval = second['time']-first['time']
    fraction = (time_s-first['time'])/interval
    remaining = 1.-fraction
    # Quintic Bernstein control points for position, velocity and acceleration.
    basis = [math.comb(5, k)*fraction**k*remaining**(5-k) for k in range(6)]
    fields = [point[field] for point in (first, second) for field in POINT_VECTORS]
    result = []
    for q0, v0, a0, q1, v1, a1 in zip(*fields, strict=True):
        controls = (q0, q0+interval*v0/5, q0+2*interval*v0/5+interval**2*a0/20,
                    q1-2*interval*v1/5+interval**2*a1/20, q1-interval*v1/5, q1)
        result.append(math.fsum(weight*value for weight, value in zip(basis, controls)))
    return result


def _profile(groups):
    ends = []
    for group in groups:
        ends.append((ends[-1] if ends else 0.)+group['duration_s'])
    result = []
    for step in range(DIVERSITY_SAMPLES):
        time_s = ends[-1]*(step/(DIVERSITY_SAMPLES-1))
        index = min(bisect_right(ends, time_s), len(groups)-1)
        group = groups[index]
        local_time = time_s-(ends[index-1] if index else 0.)
        state = group['start'].copy()
        for trajectory in group['trajectories'].values():
            state.update(zip(trajectory['joint_names'], _interpolated_positions(trajectory, local_time), strict=True))
        result.append(state)
    return result


def _poses(poses):
    result = []
    for matrix in poses:
        if len(matrix) != 4 or any(len(row) != 4 for row in matrix):
            raise ValueError('Expected 4x4 world pose matrices for catalogue diversity')
        result.append([[_number(value) for value in row] for row in matrix])
    return result


def _pose_difference(first, second):
    translation = math.dist([row[3] for row in first[:3]], [row[3] for row in second[:3]])
    rotation_trace = math.fsum(first[i][j]*second[i][j] for i in range(3) for j in range(3))
    rotation_deg = math.degrees(math.acos(max(-1., min(1., (rotation_trace-1.)/2.))))
    return max(translation/POSITION_DIVERSITY_M, rotation_deg/ORIENTATION_DIVERSITY_DEG)


def _difference(first, second):
    if ([group['arms'] for group in first['groups']] != [group['arms'] for group in second['groups']]
            or len(first['poses']) != len(second['poses'])):
        return math.inf
    difference = max((_pose_difference(a, b) for a, b in zip(first['poses'], second['poses'])), default=0.)
    for a, b in zip(_profile(first['groups']), _profile(second['groups'])):
        if a.keys() != b.keys():
            return math.inf
        difference = max(difference, max(abs(a[name]-b[name]) for name in a)/JOINT_DIVERSITY_RAD)
    return difference


def _recency(reference):
    return reference['completed_at'], reference['run_id'], reference['trajectory_sha256']


def _prefer(candidate, existing):
    scope = candidate['context'].get('clearance_scope')
    new_gap, old_gap = candidate['clearance_m'], existing['clearance_m']
    if (scope and scope == existing['context'].get('clearance_scope')
            and candidate['status'] == existing['status']
            and new_gap is not None and old_gap is not None and new_gap != old_gap):
        return new_gap > old_gap
    return _recency(candidate) > _recency(existing)


def _write_atomic(path, data):
    with NamedTemporaryFile(dir=path.parent, prefix='.publish-', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


class TrajectoryCatalog:
    """Bounded active references backed by content-addressed controller groups."""

    def __init__(self, path, *, max_variants=MAX_VARIANTS):
        if type(max_variants) is not int or max_variants < 1:
            raise ValueError('max_variants must be a positive integer')
        self.root = Path(path)
        self.index = self.root/'index.json'
        self.controllers = self.root/'controllers'
        self.max_variants = max_variants

    @contextmanager
    def _locked(self, mode):
        with (self.root/'.lock').open('a+b') as lock:
            fcntl.flock(lock, mode)
            yield

    def _read(self):
        try:
            document = json.loads(self.index.read_bytes())
        except FileNotFoundError:
            return {}
        if document['version'] != 1 or not isinstance(document['programs'], dict):
            raise ValueError('Unsupported trajectory catalog version')
        return document['programs']

    def _checked(self, reference):
        try:
            source = reference['source']
            if (not Path(source['path']).is_absolute() or source_file(source['path']) != source
                    or reference['status'] not in STATUSES):
                return None
            groups = []
            for digest in reference['controller_groups']:
                if not SHA256.fullmatch(digest):
                    return None
                data = (self.controllers/(digest+'.json')).read_bytes()
                if _sha(data) != digest:
                    return None
                groups.append(json.loads(data))
            if not groups or trajectory_sha256(groups) != reference['trajectory_sha256']:
                return None
        except (OSError, ValueError, KeyError, TypeError):
            return None
        return dict(reference, groups=groups)

    def candidates(self, program, phase, *, statuses=None, model_signature=None):
        """Return newest-first references whose source and controller data still verify."""
        if not self.index.is_file():
            return []
        statuses = STATUSES if statuses is None else frozenset(statuses)
        if not statuses <= STATUSES:
            raise ValueError('Unknown trajectory catalogue evidence status')
        with self._locked(fcntl.LOCK_SH):
            references = self._read().get(program, {}).get(phase, ())
            return [
                candidate for reference in references
                if reference.get('status') in statuses
                and (model_signature is None
                     or ((reference.get('context') or {}).get('clearance_scope') or {}).get('model') == model_signature)
                and (candidate := self._checked(reference)) is not None
            ]

    def record(self, program, phase, *, run_id, status, completed_at, groups, source,
               context=None, clearance_m=None, poses=()):
        """Index an authenticated run and return the retained matching reference, if any."""
        timestamp = datetime.fromisoformat(completed_at)
        if status not in STATUSES or timestamp.tzinfo is None:
            raise ValueError('Expected a known evidence status and zoned completion time')
        if any(not isinstance(value, str) or not value for value in (program, phase, run_id)):
            raise ValueError('Program variant, phase and run ID are required')
        groups = [controller_group(group) for group in groups]
        if not groups or not isinstance(context, (dict, type(None))):
            raise ValueError('Expected controller groups and an optional proof context')
        candidate = dict(run_id=run_id, status=status,
                         completed_at=timestamp.astimezone(timezone.utc).isoformat(timespec='microseconds'),
                         trajectory_sha256=_sha(_encode(groups)), source=source,
                         context=json.loads(_encode(context or {})), poses=_poses(poses),
                         clearance_m=None if clearance_m is None else _number(clearance_m))
        encodings = [_encode(group) for group in groups]
        candidate['controller_groups'] = [_sha(data) for data in encodings]
        payloads = dict(zip(candidate['controller_groups'], encodings, strict=True))
        self.controllers.mkdir(parents=True, exist_ok=True)
        with self._locked(fcntl.LOCK_EX):
            if source_file(source['path']) != source:
                raise ValueError('Trajectory catalogue source digest changed')
            programs = self._read()
            phases = programs.setdefault(program, {})
            references = [checked for ref in phases.get(phase, ())
                          if (checked := self._checked(ref)) is not None]
            entry = dict(candidate, groups=groups)
            for existing in references[:]:
                if (existing['trajectory_sha256'] == candidate['trajectory_sha256']
                        or _difference(entry, existing) < 1.-1e-12):
                    if not _prefer(candidate, existing):
                        return existing
                    references.remove(existing)
            references.append(entry)
            references.sort(key=_recency, reverse=True)
            references = references[:self.max_variants]
            if entry not in references:
                return None
            phases[phase] = [{key: value for key, value in ref.items() if key != 'groups'} for ref in references]
            index_data = _encode(dict(version=1, programs=programs))
            for digest, data in payloads.items():
                path = self.controllers/(digest+'.json')
                if not path.is_file() or _sha(path.read_bytes()) != digest:
                    _write_atomic(path, data)
            _write_atomic(self.index, index_data)
            active = {digest for variants in programs.values() for refs in variants.values()
                      for ref in refs for digest in ref['controller_groups']}
            for path in self.controllers.glob('*.json'):
                if SHA256.fullmatch(path.stem) and path.stem not in active:
                    path.unlink(missing_ok=True)
            return entry
