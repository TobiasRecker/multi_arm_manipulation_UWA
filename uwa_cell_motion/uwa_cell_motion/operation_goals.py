"""Sample resolved workpiece-relative operation goals for offline IK."""

from collections.abc import Mapping
from dataclasses import dataclass
from itertools import combinations, islice, product
import math
from numbers import Integral, Real

import numpy as np
from scipy.spatial.transform import Rotation


AXIS_INDEX = {'x': 0, 'y': 1, 'z': 2}


@dataclass(frozen=True)
class _Freedom:
    id: str
    kind: str
    frame: str
    axis: int
    values: tuple[float, ...]


def _rigid(matrix, name):
    matrix = np.asarray(matrix, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError(f'{name} must be a finite homogeneous 4×4 transform')
    if not np.allclose(matrix[3], [0., 0., 0., 1.], rtol=0., atol=1e-9):
        raise ValueError(f'{name} must have a homogeneous last row')
    rotation = matrix[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0., atol=1e-7)
            or not np.isclose(np.linalg.det(rotation), 1., rtol=0., atol=1e-7)):
        raise ValueError(f'{name} must have a right-handed orthonormal rotation')
    return matrix


def _axis_values(bounds, kind, count):
    if isinstance(bounds, str) and bounds == 'periodic' and kind == 'rotation':
        values = [0.]
        for index in range(1, count):
            step = (index + 1) // 2
            sign = 1 if index % 2 == 1 and 2 * step < count else -1
            values.append(sign * math.tau * (step / count))
        return tuple(values)
    if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2
            or any(isinstance(value, bool) or not isinstance(value, Real)
                   or not math.isfinite(value) for value in bounds)):
        raise ValueError('Expected a finite closed range, or periodic for rotation')
    lower, upper = map(float, bounds)
    if lower > upper:
        raise ValueError('Freedom range bounds must be in increasing order')
    neutral = min(max(0., lower), upper)
    values = list(dict.fromkeys((neutral, lower, upper)))
    while len(values) < count:
        ordered = sorted(values)
        intervals = list(zip(ordered, ordered[1:]))
        if not intervals:
            break
        lo, hi = max(intervals, key=lambda pair: pair[1] - pair[0])
        middle = lo / 2. + hi / 2.
        if middle == lo or middle == hi:
            break
        values.append(middle)
    return tuple(values)


def _parse_freedom(record, count):
    if not isinstance(record, Mapping):
        raise ValueError('A freedom must be a mapping')
    identifier = record.get('id')
    if not isinstance(identifier, str) or not identifier.strip():
        raise ValueError('A freedom requires a nonempty id')
    kind, frame, axis, selection = (record.get(field) for field in ('kind', 'frame', 'axis', 'selection'))
    if kind not in ('rotation', 'translation') or frame not in ('task', 'feature'):
        raise ValueError(f'{identifier}: invalid freedom kind or frame')
    if axis not in ('x', 'y', 'z') or selection not in ('waypoint', 'acquisition'):
        raise ValueError(f'{identifier}: invalid freedom axis or selection scope')
    return _Freedom(identifier, kind, frame, AXIS_INDEX[axis], _axis_values(record.get('range'), kind, count))


def _coordinate_samples(grid):
    neutral = tuple(axis[0] for axis in grid)
    yield neutral

    # Cover each varying axis in isolation before enumerating coupled choices.
    for index in range(1, max(map(len, grid), default=1)):
        for column, axis in enumerate(grid):
            if index < len(axis):
                sample = list(neutral)
                sample[column] = axis[index]
                yield tuple(sample)

    varying = [column for column, axis in enumerate(grid) if len(axis) > 1]
    for size in range(2, len(varying) + 1):
        for columns in combinations(varying, size):
            for values in product(*(grid[column][1:] for column in columns)):
                sample = list(neutral)
                for column, value in zip(columns, values, strict=True):
                    sample[column] = value
                yield tuple(sample)


def _cartesian_pose(world_from_task, task_from_feature, feature_from_link, freedoms, values):
    offsets = {
        ('rotation', 'task'): np.zeros(3),
        ('rotation', 'feature'): np.zeros(3),
        ('translation', 'task'): np.zeros(3),
        ('translation', 'feature'): np.zeros(3),
    }
    for freedom, value in zip(freedoms, values, strict=True):
        offsets[freedom.kind, freedom.frame][freedom.axis] += value

    nominal_rotation = task_from_feature[:3, :3]
    feature = task_from_feature.copy()
    feature[:3, :3] = (Rotation.from_rotvec(offsets['rotation', 'task']).as_matrix()
                      @ nominal_rotation @ Rotation.from_rotvec(offsets['rotation', 'feature']).as_matrix())
    feature[:3, 3] += offsets['translation', 'task'] + nominal_rotation @ offsets['translation', 'feature']
    pose = world_from_task @ feature @ feature_from_link
    if not np.isfinite(pose).all():
        raise ValueError('Freedom offsets produce a nonfinite Cartesian pose')
    return dict(position=pose[:3, 3].tolist(), orientation_xyzw=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist())


def goal_alternatives(*, world_from_task, task_from_feature, link_from_feature, target_link,
                      freedoms, values_per_axis=5, max_samples=64):
    """Return a Cartesian goal set consumable by ``enumerate_candidates``.

    Transforms follow ``parent_from_child`` semantics. The feature is the tool's
    contact point and frame at the nominal task target. Translation values use
    metres along the task or nominal feature axes. Rotations use radians as
    rotation-vector coordinates about the feature origin. Task-frame rotation
    tilts the nominal frame, then local feature rotation acts about the tilted
    frame. The target link pose accounts for its fixed feature offset.

    The bounds are already resolved by the caller. ``selection`` distinguishes
    a waypoint choice from one fixed at grasp acquisition. This sampler builds
    alternatives for one target; the caller carries acquisition choices across
    later waypoints. Sample values align by index with the IK alternatives.

    The first sample uses the admissible value nearest zero on each axis. The
    remaining samples cover bounds and interior values on individual axes, then
    combinations. A capped output reports an incomplete finite grid. Even a
    complete finite grid has no claim of continuous coverage or reachable paths.
    """
    if (isinstance(values_per_axis, bool) or not isinstance(values_per_axis, Integral)
            or values_per_axis < 3):
        raise ValueError('values_per_axis must be an integer of at least three')
    if isinstance(max_samples, bool) or not isinstance(max_samples, Integral) or max_samples < 1:
        raise ValueError('max_samples must be a positive integer')
    if not isinstance(target_link, str) or not target_link.strip():
        raise ValueError('A target link name is required')
    world_from_task = _rigid(world_from_task, 'world_from_task')
    task_from_feature = _rigid(task_from_feature, 'task_from_feature')
    feature_from_link = np.linalg.inv(_rigid(link_from_feature, 'link_from_feature'))
    freedoms = tuple(_parse_freedom(row, int(values_per_axis)) for row in freedoms)
    if len({freedom.id for freedom in freedoms}) != len(freedoms):
        raise ValueError('Freedom ids must be unique')

    grid = tuple(freedom.values for freedom in freedoms)
    grid_size = math.prod(map(len, grid))
    alternatives, samples = [], []
    for values in islice(_coordinate_samples(grid), int(max_samples)):
        pose = _cartesian_pose(world_from_task, task_from_feature, feature_from_link, freedoms, values)
        alternatives.append(dict(frame_id='world', target_link=target_link, pose=pose))
        samples.append(dict(values={freedom.id: value for freedom, value in zip(freedoms, values, strict=True)}))
    complete_grid = len(samples) == grid_size
    return dict(alternatives=alternatives, samples=samples,
                sampling=dict(grid_size=grid_size, returned=len(samples),
                              complete_grid=complete_grid, budget_exhausted=not complete_grid))
