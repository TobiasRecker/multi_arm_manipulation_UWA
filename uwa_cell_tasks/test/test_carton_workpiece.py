import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
from carton_workpiece import (AVOCADO_CARTON, THREE_COMPARTMENT_CARTON, CartonGripBinding,
                            load_carton_workpiece, load_grip_binding)


def test_three_compartment_shapes_preserve_open_cavities(tmp_path):
    carton = load_carton_workpiece(THREE_COMPARTMENT_CARTON)
    shapes = {shape['feature']: shape for shape in carton.shapes(tmp_path)}
    assert set(shapes) == {'x_min', 'x_max', 'y_min', 'y_max', 'z_min', 'divider_1', 'divider_2'}
    bounds = {key: (np.min(shape['vertices'], axis=0), np.max(shape['vertices'], axis=0))
              for key, shape in shapes.items()}
    np.testing.assert_allclose(np.min([lo for lo, hi in bounds.values()], axis=0), 0.)
    np.testing.assert_allclose(np.max([hi for lo, hi in bounds.values()], axis=0), carton.dimensions_m)
    for index, position in enumerate(carton.divider_x_m, 1):
        feature = f'divider_{index}'
        lo, hi = bounds[feature]
        assert shapes[feature]['axis'] is None
        assert lo[0] == pytest.approx(position - carton.wall_thickness_m / 2)
        assert hi[0] == pytest.approx(position + carton.wall_thickness_m / 2)
    for point in ((0.09, 0.05, 0.08), (0.25, 0.05, 0.08), (0.45, 0.05, 0.08)):
        assert not any(np.all(lo <= point) and np.all(point <= hi) for lo, hi in bounds.values())


def test_features_keep_metre_drawing_coordinates_for_both_cartons():
    for asset_id in (AVOCADO_CARTON, THREE_COMPARTMENT_CARTON):
        carton = load_carton_workpiece(asset_id)
        face = carton.feature('z_min')
        expected = [0.02, 0.04, -carton.dimensions_m[2] / 2]
        np.testing.assert_allclose(face.tool_pose((0.02, -0.04))[:3, 3], expected)


def test_grip_binding_round_trip_and_asset_mismatch():
    carton = load_carton_workpiece(THREE_COMPARTMENT_CARTON)
    offsets = {'right_front': np.eye(4), 'right_rear': np.eye(4)}
    offsets['right_rear'][0, 3] = 0.25
    record = CartonGripBinding.create(carton, offsets).to_record()
    rebound = load_grip_binding(record, carton)
    np.testing.assert_allclose(rebound.offsets['right_rear'], offsets['right_rear'])
    with pytest.raises(ValueError, match='different workpiece'):
        load_grip_binding(record, load_carton_workpiece(AVOCADO_CARTON))
