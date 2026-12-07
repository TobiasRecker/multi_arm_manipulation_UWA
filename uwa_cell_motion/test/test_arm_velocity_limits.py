"""Per-arm operating caps stay bound to config and timing."""
import copy
from pathlib import Path
import numpy as np
import pytest
import yaml
from uwa_cell_motion.common import config, ROBOT_IDS, arm_velocity_limit, guard_signature
from uwa_cell_motion.planning import Problem


@pytest.fixture
def cfg():
    data = config(Path(__file__).parents[1] / 'config/hardware_motion.yaml')
    data['arm_velocity_limits_rad_s'] = {r: .003 for r in ROBOT_IDS}
    data['arm_velocity_limits_rad_s']['right_front'] = .03
    return data


def test_default_caps_and_binding_are_preserved_without_mapping(cfg):
    default = {k: v for k, v in cfg.items() if k != 'arm_velocity_limits_rad_s'}
    assert all(arm_velocity_limit(default, r) == cfg['velocity_limit_rad_s'] for r in ROBOT_IDS)
    assert guard_signature(default) != guard_signature(cfg)
    changed = copy.deepcopy(cfg)
    changed['arm_velocity_limits_rad_s']['right_front'] = .02
    assert guard_signature(changed) != guard_signature(cfg)


@pytest.mark.parametrize('change', ['missing', 'unknown', 'zero', 'negative', 'nan', 'boolean'])
def test_config_rejects_ambiguous_or_invalid_arm_caps(tmp_path, cfg, change):
    values = cfg['arm_velocity_limits_rad_s']
    if change == 'missing':
        values.pop('left_front')
    elif change == 'unknown':
        values['unknown_arm'] = .003
    else:
        values['right_front'] = {'zero': 0., 'negative': -.1, 'nan': float('nan'), 'boolean': True}[change]
    file = tmp_path / 'caps.yaml'
    file.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError):
        config(file)


def test_shared_timing_obeys_lowest_selected_cap(cfg):
    model = Problem.__new__(Problem)
    model.cfg = {k: v for k, v in cfg.items() if k != 'joint_velocity_limits_rad_s'}
    model.cfg['velocity_limit_rad_s'] = .05
    model.check = lambda *a, **k: True
    model.edge = lambda *a, **k: True
    names = ['q' + str(i) for i in range(12)]
    end = [.03] * 6 + [.06] * 6
    request = dict(selected=['right_front', 'right_rear'], start=dict.fromkeys(names, 0.), joint_names=names, target=end)
    result = model.time_parameterize(request, [[0.] * 12, end])
    points = result['points']
    assert max(np.max(np.abs(p['velocities'])) for p in points) <= .003 + 1e-12
    assert result['duration_s'] == pytest.approx(1.875 * .06 / .003)
    for p in points:
        np.testing.assert_allclose(np.array(p['positions'][:6]) * 2, p['positions'][6:], atol=1e-12)
