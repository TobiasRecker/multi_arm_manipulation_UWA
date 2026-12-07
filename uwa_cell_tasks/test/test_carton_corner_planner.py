from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))

import plan_carton_corners as planning


def test_default_physical_search_has_27_mm_clearance_and_3_mm_depth():
    physical = planning.read_recipe(planning.DEFAULT_PHYSICAL_RECIPE, physical=True)
    virtual = planning.read_recipe(planning.DEFAULT_RECIPE)
    probe = physical['probe']
    assert probe['clearance_m'] == .027
    assert probe['maximum_travel_m'] == .03
    assert probe['maximum_depth_m'] == .003
    assert probe['maximum_step_m'] == virtual['probe']['maximum_step_m'] == .0005
    assert probe['maximum_speed_m_s'] == virtual['probe']['maximum_speed_m_s'] == .005
    assert probe['threshold_n'] == virtual['probe']['threshold_n'] == 4.
    assert physical['corner_order'] == virtual['corner_order']
    with pytest.raises(ValueError, match='clearance_m exceeds'):
        planning.read_recipe(planning.DEFAULT_PHYSICAL_RECIPE)


@pytest.mark.parametrize(('progress', 'endpoints', 'error'), [
    ([.0265, .02675, .027], (.0265, .027), None),
    ([.027, .02675, .0265], (.027, .0265), None),
    ([.0265, .027002, .027], (.0265, .027), 'checked axial interval'),
    ([.0265, .02675, .027], (.027, .0265), 'rest endpoint'),
])
def test_actual_axial_samples_follow_the_checked_step(monkeypatch, progress, endpoints, error):
    class LinearChain:
        def forward(self, state):
            result = np.eye(4)
            result[0, 3] = -state[planning.WORKER_NAMES[0]]
            return result

    planner = planning.CornerPlanner.__new__(planning.CornerPlanner)
    holder = planning.drawing.HOLDERS[1]
    problem = SimpleNamespace(chains={holder: SimpleNamespace(forward=lambda state: np.eye(4))}, spheres={})
    planner.teacher = SimpleNamespace(problem=problem, offsets={holder: np.eye(4)})
    planner.scene = None
    planner.worker_chain = LinearChain()
    planner.tool_point = np.zeros(3)
    planner.object_pose = lambda state: np.eye(4)
    planner.check = lambda state, approach, intersect_allowed: .008 if intersect_allowed else None
    planner.audit_samples = 0
    planner.probe = {'clearance_m': .027}
    monkeypatch.setattr(planning.drawing, '_exact_min_neighbor_gap', lambda *args: .1)
    states = np.zeros((len(progress), len(planning.NAMES)))
    states[:, planning.NAMES.index(planning.WORKER_NAMES[0])] = progress
    approach = SimpleNamespace(pre=np.zeros(3), outward=np.array([1., 0., 0.]))

    def audit():
        return planner.audit('seek', {}, states, approach=approach,
                             permitted_after=.027 - planning.AXIAL_NUMERICAL_TOLERANCE_M,
                             axial_endpoints=endpoints)

    if error:
        with pytest.raises(ValueError, match=error):
            audit()
    else:
        evidence = audit()
        assert evidence['first_possible_contact_m'] == .027
        assert evidence['minimum_axial_travel_m'] == .0265
        assert evidence['maximum_axial_travel_m'] == .027
        assert evidence['possible_contact_bound_mm'] == 8.
