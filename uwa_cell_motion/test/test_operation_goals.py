"""Check feature pivots, frame semantics and bounded goal sampling."""

from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).parents[1]))
from uwa_cell_motion.operation_goals import goal_alternatives


def transform(*, position=(0., 0., 0.), rotation=None):
    matrix = np.eye(4)
    matrix[:3, 3] = position
    if rotation is not None:
        matrix[:3, :3] = rotation.as_matrix()
    return matrix


def freedom(identifier, axis, bounds, *, frame='task', kind='rotation', scope='waypoint'):
    return dict(id=identifier, kind=kind, frame=frame, axis=axis, range=bounds, selection=scope)


def alternatives(freedoms, **settings):
    defaults = dict(world_from_task=np.eye(4), task_from_feature=np.eye(4),
                    link_from_feature=np.eye(4), target_link='left_rear_tool0')
    return goal_alternatives(freedoms=freedoms, **(defaults | settings))


def matrix_of(goal):
    pose = goal['pose']
    assert goal['frame_id'] == 'world'
    assert goal['target_link'] == 'left_rear_tool0'
    return transform(position=pose['position'], rotation=Rotation.from_quat(pose['orientation_xyzw']))


def test_fixed_goal_keeps_existing_world_cartesian_shape():
    world = transform(position=(2., 3., 1.), rotation=Rotation.from_euler('z', .2))
    target = transform(position=(.4, .5, .6), rotation=Rotation.from_euler('x', .3))
    tip = transform(position=(.025, 0., .2), rotation=Rotation.from_euler('y', .4))
    result = alternatives([], world_from_task=world, task_from_feature=target, link_from_feature=tip)
    assert np.allclose(matrix_of(result['alternatives'][0]), world @ target @ np.linalg.inv(tip))
    assert result['samples'] == [{'values': {}}]
    assert result['sampling'] == dict(grid_size=1, returned=1, complete_grid=True, budget_exhausted=False)


def test_roll_preserves_actual_feature_axis_and_origin_for_off_axis_tip():
    world = transform(position=(.2, .3, 1.), rotation=Rotation.from_euler('y', .4))
    target = transform(position=(.3, .5, .6), rotation=Rotation.from_euler('x', -.5))
    feature = transform(position=(.028, -.017, .2), rotation=Rotation.from_euler('x', .1))
    result = alternatives([freedom('roll', 'z', 'periodic', frame='feature')], values_per_axis=4,
                          world_from_task=world, task_from_feature=target, link_from_feature=feature)
    assert [row['values']['roll'] for row in result['samples']] == [0., np.pi / 2., -np.pi / 2., -np.pi]
    nominal = world @ target
    flange_positions = []
    for goal in result['alternatives']:
        flange = matrix_of(goal)
        actual = flange @ feature
        assert np.allclose(actual[:3, 3], nominal[:3, 3])
        assert np.allclose(actual[:3, 2], nominal[:3, 2])
        flange_positions.append(flange[:3, 3])
    assert not np.allclose(flange_positions[0], flange_positions[1])


def test_task_tilts_and_feature_roll_compose_about_the_contact_pivot():
    target = transform(position=(.04, .05, .06), rotation=Rotation.from_euler('x', .3))
    result = alternatives([freedom('tilt_x', 'x', [-.1, .1]), freedom('tilt_y', 'y', [-.2, .2]),
                           freedom('roll', 'z', 'periodic', frame='feature')],
                          task_from_feature=target, values_per_axis=3, max_samples=27)
    row = {'tilt_x': .1, 'tilt_y': -.2, 'roll': 2. * np.pi / 3.}
    index = result['samples'].index({'values': row})
    actual = matrix_of(result['alternatives'][index])
    expected = (Rotation.from_rotvec([.1, -.2, 0.]).as_matrix() @ target[:3, :3]
                @ Rotation.from_rotvec([0., 0., row['roll']]).as_matrix())
    assert np.allclose(actual[:3, :3], expected)
    assert np.allclose(actual[:3, 3], target[:3, 3])


def test_grasp_translation_uses_nominal_feature_axis_and_admissible_neutral():
    world = transform(rotation=Rotation.from_euler('x', .4))
    target = transform(position=(.1, .2, .3), rotation=Rotation.from_euler('z', np.pi / 2.))
    sample = alternatives([freedom('slide', 'x', [.01, .03], frame='feature', kind='translation',
                                   scope='acquisition')], values_per_axis=3,
                          world_from_task=world, task_from_feature=target)
    assert np.allclose([row['values']['slide'] for row in sample['samples']], [.01, .03, .02])
    for goal, row in zip(sample['alternatives'], sample['samples'], strict=True):
        actual = matrix_of(goal)
        nominal = world @ target
        assert np.allclose(actual[:3, 3], nominal[:3, 3] + row['values']['slide'] * nominal[:3, 0])
        assert np.allclose(actual[:3, :3], nominal[:3, :3])


def test_budget_reports_truncation_and_covers_axis_boundaries_first():
    inputs = [freedom('a', 'x', [-.1, .2]), freedom('b', 'y', [-.3, .4])]
    capped = alternatives(inputs, max_samples=5)
    assert capped == alternatives(inputs, max_samples=5)
    assert capped['sampling'] == dict(grid_size=25, returned=5, complete_grid=False, budget_exhausted=True)
    assert [row['values'] for row in capped['samples']] == [
        {'a': 0., 'b': 0.}, {'a': -.1, 'b': 0.}, {'a': 0., 'b': -.3},
        {'a': .2, 'b': 0.}, {'a': 0., 'b': .4},
    ]
    full = alternatives(inputs)
    assert full['samples'][:5] == capped['samples']
    assert len({tuple(row['values'].values()) for row in full['samples']}) == 25


@pytest.mark.parametrize('field, value', [
    ('kind', 'scale'), ('axis', 'forward'), ('frame', 'base'), ('selection', 'run'),
    ('range', [-.1, float('inf')]), ('range', [.1, 0.]), ('range', 'unknown'),
])
def test_malformed_freedom_is_rejected(field, value):
    row = freedom('tilt', 'x', [-.1, .1]) | {field: value}
    with pytest.raises(ValueError):
        alternatives([row])


def test_reflection_duplicate_ids_and_periodic_translation_are_rejected():
    with pytest.raises(ValueError, match='right-handed'):
        alternatives([], task_from_feature=np.diag([-1., 1., 1., 1.]))
    row = freedom('mark', 'x', [-.1, .1])
    with pytest.raises(ValueError, match='unique'):
        alternatives([row, row])
    with pytest.raises(ValueError, match='periodic for rotation'):
        alternatives([freedom('slide', 'x', 'periodic', kind='translation')])
