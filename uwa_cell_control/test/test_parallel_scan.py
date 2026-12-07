"""Path corridor, collision signature, and resume boundary tests."""
import numpy as np
import pytest
from uwa_cell_control.parallel_scan import path_deviation, collision_signature, round_start_positions, ROBOT_IDS


def test_path_corridor_is_independent_of_timing_but_rejects_sideways_motion():
    a = np.zeros(6)
    b = np.array([1., 2, 0, 0, 0, 0])
    assert path_deviation(.4 * b, a, b) < 1e-12
    assert path_deviation(.9 * b, a, b) < 1e-12
    q = .4 * b
    q[3] = .006
    assert path_deviation(q, a, b) > .005
    assert path_deviation(np.ones(6) * .01, a, a) == .01


def test_collision_signature_ignores_visual_paths_but_not_mount_changes():
    a = '<robot name="r"><link name="world"/><link name="a"><visual><geometry><mesh filename="/one"/></geometry></visual><collision><geometry><box size="1 1 1"/></geometry></collision></link><joint name="j" type="fixed"><parent link="world"/><child link="a"/><origin xyz="0 0 0"/></joint></robot>'
    assert collision_signature(a) == collision_signature(a.replace('/one', '/two'))
    assert collision_signature(a) != collision_signature(a.replace('xyz="0 0 0"', 'xyz=".1 0 0"'))


def test_explicit_resume_uses_original_next_paths_not_initial_scan_positions():
    plan = {'steps': [{'arm': rid, 'points': [{'positions': [float(i)] * 6}]} for i, rid in enumerate(ROBOT_IDS)]}
    result = round_start_positions(plan, [[0, 1, 2, 3]], 1)
    assert result == {rid: [float(i)] * 6 for i, rid in enumerate(ROBOT_IDS)}
    with pytest.raises(ValueError):
        round_start_positions(plan, [[0, 1, 2, 3]], 2)
    with pytest.raises(ValueError):
        round_start_positions(plan, [[0, 1, 2, 2]], 1)
