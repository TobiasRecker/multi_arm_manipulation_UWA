from pathlib import Path
import sys
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from uwa_cell_motion.common import PAIRS, ROBOT_IDS, config, simulation_only
from uwa_cell_motion.geometry import box_spheres, SphereModel


@pytest.fixture
def cfg():
    return config(Path(__file__).parents[1] / 'config/motion.yaml')


def test_graph_has_only_four_neighbors():
    assert len(PAIRS) == 4
    assert {b for p in PAIRS if 'left_front' in p for b in p} - {'left_front'} == {'right_front', 'left_rear'}
    assert all(len([p for p in PAIRS if r in p]) == 2 for r in ROBOT_IDS)


def test_spheres_enclose_volume_not_just_mesh_vertices():
    lo = np.array([-.4, -.09, -.07])
    hi = -lo
    c, r = box_spheres(lo, hi, .05)
    rng = np.random.default_rng(14)
    points = rng.uniform(lo, hi, (10000, 3))
    assert np.max(np.min(np.linalg.norm(points[:, None, :] - c[None, :, :], axis=2) - r, axis=1)) <= 0
    assert len(c) == 16


def test_nearest_markers_use_surface_points_with_the_reported_gap():
    from types import SimpleNamespace
    model = SimpleNamespace(radii={'a': np.array([.1]), 'b': np.array([.2])}, links={'a': ['tool_a'], 'b': ['tool_b']})
    nearest = SphereModel.nearest(model, {'a': np.array([[0., 0., 0.]]), 'b': np.array([[1., 0., 0.]])}, 'a', 'b')
    assert np.allclose(nearest['surface_points'], [[.1, 0., 0.], [.8, 0., 0.]])
    assert np.isclose(np.linalg.norm(np.diff(nearest['surface_points'], axis=0)), nearest['clearance_m'])


def test_command_entrypoint_refuses_other_domains(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '66')
    monkeypatch.setenv('GZ_PARTITION', 'uwa_cell_sim')
    with pytest.raises(RuntimeError):
        simulation_only()


@pytest.mark.parametrize('spacing', [0, -1])
def test_invalid_sphere_configuration_rejected(spacing):
    with pytest.raises(ValueError):
        box_spheres([-1] * 3, [1] * 3, spacing)
