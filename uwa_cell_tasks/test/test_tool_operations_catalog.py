import json
from pathlib import Path
import sys

import pytest

TOOLS = Path(__file__).resolve().parents[2] / 'tools'
sys.path.insert(0, str(TOOLS))

from resolve_tool_operation import prepare_request
from tool_operations_catalog import catalog_entries, resolve_operation


def test_registered_profiles_use_existing_geometry_references():
    entries = {entry['id']: entry for entry in catalog_entries()}
    cases = {'pen_grasp_v1': 'draw', 'robotiq_2f85_v1': 'acquire_grasp'}
    for asset, operation in cases.items():
        entry = entries[asset]
        assert entry['kind'] == 'tool'
        assert entry['operation_profiles'][0]['id'] == operation
        assert len(entry['revision']) == 64
        assert all(len(source['sha256']) == 64 for source in entry['sources'])


def test_pen_asks_for_unspecified_tilt_without_inventing_values():
    result = resolve_operation('pen_grasp_v1', 'draw')
    assert result['status'] == 'needs_input' and not result['executable']
    assert [question['field'] for question in result['questions']] == ['freedoms.tilt_x', 'freedoms.tilt_y']
    assert [row['range'] for row in result['freedoms']] == ['periodic']
    assert result['freedoms'][0]['frame'] == 'feature'


def test_task_selects_grasp_slide_without_opening_rotations():
    result = resolve_operation('robotiq_2f85_v1', 'acquire_grasp',
                               freedoms={'grasp_slide': [-.004, .009]})
    assert result['status'] == 'resolved'
    slide, = result['freedoms']
    assert slide['kind'] == 'translation' and slide['selection'] == 'acquisition'
    assert slide['frame'] == 'task' and slide['axis'] == 'z'
    assert slide['range'] == [-.004, .009] and slide['asset_range'] is None
    assert resolve_operation('robotiq_2f85_v1', 'acquire_grasp')['status'] == 'needs_input'


def test_unknown_tool_and_operation_return_actionable_questions():
    assert resolve_operation('unregistered_marker', 'draw')['questions'][0]['field'] == 'asset_id'
    assert resolve_operation('pen_grasp_v1', 'drill')['questions'][0]['field'] == 'operation'


def test_declared_limits_intersect_with_task_and_bind_asset_revision(tmp_path):
    folder = tmp_path / 'uwa_cell_description/assets/known_profile'
    folder.mkdir(parents=True)
    path = folder / 'operations.json'
    evidence = tmp_path / 'cad.txt'
    evidence.write_text('initial geometry')
    profile = dict(schema_version=1, asset_id='known_profile', sources=['cad.txt'], operations={'mark': dict(
        feature='tip', freedoms=[dict(id='lean', label='Lean about tangent X', kind='rotation', frame='task',
                                      axis='x', selection='waypoint', range=[-.2, .25])])})
    path.write_text(json.dumps(profile))
    first = resolve_operation('known_profile', 'mark', freedoms={'lean': [-.1, .4]}, root=tmp_path)
    assert first['freedoms'][0]['range'] == [-.1, .25]
    evidence.write_text('revised geometry')
    second = resolve_operation('known_profile', 'mark', freedoms={'lean': [0., 0.]}, root=tmp_path)
    assert second['asset_revision'] != first['asset_revision']
    assert second['freedoms'][0]['range'] == [0., 0.]
    with pytest.raises(ValueError, match='do not overlap'):
        resolve_operation('known_profile', 'mark', freedoms={'lean': [.3, .4]}, root=tmp_path)


def test_resolves_pen_roll_into_existing_cartesian_alternatives():
    identity = [[float(row == column) for column in range(4)] for row in range(4)]
    request = dict(asset_id='pen_grasp_v1', operation='draw',
                   goal=dict(world_from_task=identity, task_from_feature=identity, link_from_feature=identity,
                             target_link='left_rear_tool0', values_per_axis=4))
    pending = prepare_request(request)
    assert pending['status'] == 'needs_input' and 'goal' not in pending
    request['freedoms'] = {'roll': None}
    plan = prepare_request(request)
    assert plan['status'] == 'resolved'
    assert len(plan['goal']['alternatives']) == 4
    assert all(goal['pose']['position'] == [0, 0, 0] for goal in plan['goal']['alternatives'])


@pytest.mark.parametrize('operation', ['draw', 'seek_contact'])
def test_carton_pen_programs_share_roll_choices_with_fixed_process_axis(operation):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from carton_pen_operations import pen_orientation_variants, resolve_pen_operation

    nominal = Rotation.from_euler('y', 0.61).as_matrix()
    profile = resolve_pen_operation(operation)
    assert [row['id'] for row in profile['freedoms']] == ['roll']
    choices = list(pen_orientation_variants(nominal, profile))
    assert len(choices) == 8
    for orientation, roll in choices:
        assert np.allclose(orientation[:, 2], nominal[:, 2])
        assert np.allclose(orientation, nominal @ Rotation.from_euler('z', roll).as_matrix())
