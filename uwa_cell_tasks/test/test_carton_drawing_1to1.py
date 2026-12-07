"""Unit tests for 1:1 Sim-to-Real carton drawing extensions."""
from dataclasses import dataclass, replace
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from uwa_cell_tasks.box_drawing import DrawingModel
from uwa_cell_tasks.core import configuration
from uwa_cell_tasks.operating import velocity_limits
from uwa_cell_tasks.scene import (
    add_virtual_marker_visual,
    append_obstacle_boxes,
    dynamic_sdf,
    right_table_mount_obstacles,
)

REPO = Path(__file__).resolve().parents[2]


def test_archived_lift_accepts_only_the_retired_carton_watcher_metadata(monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import _archived_lift_binding_matches

    @dataclass
    class Model:
        cfg: dict
        profiles: dict
        signature: str = 'geometry'
        binding: str = 'active'

    model = Model(dict(stopping_reserve_policy='geometric_only', model_margin_m=0.04),
                  profiles={'left_rear': {'ur_type': 'ur7e'}})
    former_config = dict(model.cfg, heartbeat_timeout_s=0.25, hold_config_max_age_s=1.0,
                         measured_joint_speed_tolerance_ratio=0.15, reset_hysteresis_m=0.01,
                         standstill_velocity_rad_s=0.001, standstill_window_s=0.5,
                         standstill_velocity_measure='position_trend')
    payload = dict(inventory=model.profiles, model=model.signature, config=former_config,
                   policy='all-tool-openings-v1')
    former_binding = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()
    review = dict(model_signature=model.signature, hardware_binding=former_binding)

    assert _archived_lift_binding_matches(review, model)
    assert _archived_lift_binding_matches(dict(review, hardware_binding=model.binding), model)
    assert not _archived_lift_binding_matches(review, replace(model, signature='changed'))
    assert not _archived_lift_binding_matches(review, replace(model, profiles={}))
    assert not _archived_lift_binding_matches(review, replace(model, cfg=dict(model.cfg, model_margin_m=0.05)))
    assert not _archived_lift_binding_matches(review, replace(model, cfg=dict(model.cfg, hold_config_max_age_s=2.0)))


def test_carton_reference_identity_keeps_mesh_and_collision_exemptions(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(REPO / 'tools'))
    from types import SimpleNamespace
    from return_home_model import carton_model_identities, model_identity

    moveit = tmp_path / 'moveit'
    moveit.mkdir()
    mesh = tmp_path / 'cell.stl'
    mesh.write_bytes(b'geometry')
    desc = (f'<robot name="cell"><link name="base"><collision><geometry>'
            f'<mesh filename="{mesh.as_uri()}"/></geometry></collision></link><link name="tool"/></robot>')
    (moveit / 'robot.urdf').write_text(desc)
    srdf = moveit / 'robot.srdf'
    srdf.write_text('<robot name="cell"/>')
    model = SimpleNamespace(cfg={'stopping_reserve_policy': 'geometric_only'}, description=desc, directory=tmp_path)
    expected = carton_model_identities(model)
    assert len(expected) == 2 and model_identity(model) == expected[0]

    srdf.write_text('<robot name="cell"><disable_collisions link1="tool" link2="base"/></robot>')
    assert set(expected).isdisjoint(carton_model_identities(model))
    srdf.write_text('<robot name="cell"/>')
    mesh.write_bytes(b'changed geometry')
    assert set(expected).isdisjoint(carton_model_identities(model))


def _minimal_right_table_urdf():
    return """<robot name="test_cell">
      <link name="world"/>
      <link name="right_table_plate">
        <collision><geometry><box size="0.8849108473712121 1.7899605789423458 0.05"/></geometry></collision>
      </link>
      <joint name="world_to_plate" type="fixed">
        <parent link="world"/><child link="right_table_plate"/>
        <origin xyz="0.4941 0.0255 0.875" rpy="0.00665 -0.00373 0.00062"/>
      </joint>
      <link name="left_rear_tool0"/>
      <joint name="world_to_tool" type="fixed">
        <parent link="world"/><child link="left_rear_tool0"/>
      </joint>
    </robot>"""


def test_right_table_mount_obstacles_and_append():
    urdf = _minimal_right_table_urdf()
    obs = right_table_mount_obstacles(urdf)
    assert [o['name'] for o in obs] == [
        'task_obstacle_right_table_clamp_and_board',
        'task_obstacle_right_table_tube',
    ]
    clamp, tube = obs
    assert clamp['lo_m'][0] < 0.86 and clamp['hi_m'][0] > 0.96
    assert clamp['lo_m'][1] < -0.20 and clamp['hi_m'][1] > 0.25
    assert tube['hi_m'][2] > 2.15
    assert len(clamp['asset_sha256']) == 64

    updated = append_obstacle_boxes(urdf, obs, inertial=True)
    root = ET.fromstring(updated)
    for name in (clamp['name'], tube['name']):
        link = root.find(f"link[@name='{name}']")
        assert link is not None
        assert link.find('collision/geometry/box') is not None
        assert link.find('inertial/mass') is not None


def test_1to1_config_and_operating_velocity_limits():
    cfg_path = REPO / 'uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml'
    recipe_path = REPO / 'setup/tasks/house_drill_home_20261120_01/fixed-drawing-recipe.json'
    cfg = configuration(cfg_path, drawing_recipe=recipe_path)
    assert cfg['measured_carton'] is True
    assert cfg['worker_arm'] == 'left_rear'
    assert cfg['pen_model'] == 'pen_grasp_v1'
    assert np.isclose(cfg['pen_length_m'], 0.2835)
    assert cfg['include_right_table_mount_collision'] is True
    assert cfg['object_anchor']['frame'] == 'right_table_top'

    names = [
        'right_front_shoulder_pan_joint',
        'left_rear_shoulder_pan_joint',
        'left_front_shoulder_pan_joint',
        'left_rear_robotiq_85_left_knuckle_joint',
    ]
    caps = velocity_limits(names, cfg)
    assert np.allclose(caps, [1.0, 1.0, 0.05, 0.05])


def test_pen_grasp_v1_visual_and_scaled_sdf(tmp_path):
    urdf = _minimal_right_table_urdf()
    vis_xml = add_virtual_marker_visual(
        urdf, worker_arm='left_rear', pen_model='pen_grasp_v1', pen_length_m=0.2835
    )
    root = ET.fromstring(vis_xml)
    link = root.find("link[@name='left_rear_tool0']")
    assert link.find("visual[@name='pen_adapter_1']") is not None
    assert link.find("visual[@name='pen_adapter_2']") is not None
    tip = link.find("visual[@name='virtual_marker_tip']/origin")
    z_tip_center = float(tip.get('xyz').split()[2])
    assert np.isclose(z_tip_center + 0.003, 0.2835)

    mesh_file = tmp_path / 'carton.dae'
    mesh_file.write_text('<COLLADA/>')
    shape_stl = tmp_path / 'part.stl'
    shape_stl.write_bytes(b'test')
    instance = {'T_world_object': np.eye(4), 'mesh_file': mesh_file}
    shapes = [{
        'vertices': [[0, 0, 0], [0.44, 0, 0], [0, 0.345, 0], [0, 0, 0.18]],
        'triangles': [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]],
        'uri': shape_stl.as_uri(),
        'analytic_box': False,
    }]
    sdf = dynamic_sdf(
        instance, shapes, {'mass_kg': 0.5, 'friction': 0.6},
        visual_scale=[1.089, 1.008, 1.102], visual_offset=(0.0, -0.00125, 0.0),
    )
    sdf_root = ET.fromstring(sdf)
    vis = sdf_root.find(".//visual[@name='photo_texture']")
    assert vis.find('pose') is not None
    assert vis.find('geometry/mesh/scale').text == '1.089 1.008 1.102'


def test_drawing_model_tool0_length():
    dm = DrawingModel.__new__(DrawingModel)
    dm.pen_length = 0.2835
    tip = np.eye(4)
    tip[2, 3] = 1.0
    tool0 = dm.tool0_target(tip)
    assert np.isclose(tool0[2, 3], 1.0 - 0.2835)


def test_support_exemptions_charuco_plate():
    from types import SimpleNamespace
    from uwa_cell_tasks.planning import support_exemptions

    calls = {}

    class _ACM:
        def set_entry(self, a, b, val):
            calls[(a, b)] = val

    prob = SimpleNamespace(
        layout={'tables': {'right': {'xyz': [0.5, 0.0, 0.0], 'rpy': [0.0, 0.0, 0.0], 'height': 0.9}}},
        scene_record={'object_id': 'avocado_carton', 'shapes': [{'vertices': [[0.0, 0.0, 0.0], [0.44, 0.345, 0.18]]}]},
        collision=SimpleNamespace(scene=SimpleNamespace(allowed_collision_matrix=_ACM())),
    )
    pose_on_board = np.eye(4)
    pose_on_board[2, 3] = 0.903
    support_exemptions(prob, pose_on_board)
    assert calls[('right_charuco_plate', 'avocado_carton')] is True
    assert calls[('right_table_plate', 'avocado_carton')] is False

    pose_lifted = np.eye(4)
    pose_lifted[2, 3] = 0.920
    support_exemptions(prob, pose_lifted)
    assert calls[('right_charuco_plate', 'avocado_carton')] is False
    assert calls[('right_table_plate', 'avocado_carton')] is False


def test_prepare_review_offline_snapshot(tmp_path, monkeypatch):
    pkg = REPO.parents[1] / 'setup/tasks/carton-drawing-1to1-20261201'
    if not (pkg / 'hardware_0p1/proof.json').is_file():
        return
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    import prepare_carton_drawing_1to1_review as review_tool
    from return_home_model import model_identity
    from uwa_cell_description.configuration import joint_names
    from uwa_cell_motion.common import ROBOT_IDS, config
    from uwa_cell_motion.hardware_model import HardwareProblem
    from uwa_cell_tasks.motion_review import ReviewStore

    lift0 = json.loads((pkg / 'hardware_0p1/lift.json').read_text())
    hw_prob = HardwareProblem(
        tmp_path / 'hw',
        config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
        REPO / 'config/hardware_inventory.yaml',
    )
    snap_file = tmp_path / 'mock_snapshot.json'
    snap_file.write_text(json.dumps({
        'snapshot': {
            'model_signature': hw_prob.signature,
            'model_identity': model_identity(hw_prob),
            'protection_backend': 'minimal',
            'arms': {
                arm: {'samples': [{'actual_q': [lift0['start'][j] for j in joint_names(arm)]}]}
                for arm in ROBOT_IDS
            },
        },
        'protection_status': {'known_collisions': [], 'unavailable_arms': []},
    }))

    out_dir = tmp_path / 'n100_review'
    monkeypatch.setattr(review_tool, 'ReviewStore',
                        lambda directory=None: ReviewStore(directory or tmp_path / 'local-store'))
    report = review_tool.prepare_review(pkg, out_dir, snapshot_file=snap_file)
    assert report['review_store_source'] == 'rosmini_fallback'
    assert report['executable'] is False
    assert report['robot_commands_sent'] is False
    assert report['model_identity_match'] is True
    assert report['start_ready'] is True
    store = ReviewStore(out_dir / 'isolated_review_store')
    exported = store.export(report['isolated_ticket_id'])
    assert exported['sha256'] == report['isolated_ticket_sha256']


def test_prepare_review_uses_n100_review_status(tmp_path):
    pkg = REPO.parents[1] / 'setup/tasks/carton-drawing-1to1-20261201'
    if not (pkg / 'hardware_0p1/proof.json').is_file():
        return
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    from prepare_carton_drawing_1to1_review import prepare_review
    from return_home_model import model_identity
    from uwa_cell_description.configuration import joint_names
    from uwa_cell_motion.common import ROBOT_IDS, config
    from uwa_cell_motion.hardware_model import HardwareProblem
    from uwa_cell_tasks.motion_review import START_PERCENT

    lift0 = json.loads((pkg / 'hardware_0p1/lift.json').read_text())
    hw_prob = HardwareProblem(
        tmp_path / 'hw_n100',
        config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
        REPO / 'config/hardware_inventory.yaml',
    )
    snap_file = tmp_path / 'n100_review_snapshot.json'
    snap_file.write_text(json.dumps({
        'snapshot': {
            'model_signature': hw_prob.signature,
            'model_identity': model_identity(hw_prob),
            'protection_backend': 'minimal',
            'arms': {
                arm: {'samples': [{'actual_q': [lift0['start'][j] for j in joint_names(arm)]}]}
                for arm in ROBOT_IDS
            },
        },
        'protection_status': {'known_collisions': [], 'unavailable_arms': []},
        'review_status': {
            'area_released': True,
            'session_id': 'sess-123',
            'settings': {'speed_percent': START_PERCENT},
            'pending': [],
        },
    }))

    report = prepare_review(pkg, tmp_path / 'out_n100', snapshot_file=snap_file)
    assert report['review_store_source'] == 'n100'
    assert report['n100_review_store_area_released'] is True
    assert report['n100_review_store_session_id'] == 'sess-123'
    assert report['n100_review_store_pending'] == 0
    assert 'work_area_not_released' not in report['missing_prerequisites']


def test_expand_periodic_branches_left_rear():
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import expand_periodic_branches

    park_q = np.array([-5.706553, -2.010597, 0.969806, -0.516285, -1.519000, 2.153505])
    ik_q = np.array([0.5766, -2.010597, 0.969806, -0.516285, -1.519000, -4.1296])
    bounds = np.array([[-2.0 * np.pi, 2.0 * np.pi]] * 6)
    branches = expand_periodic_branches(ik_q, park_q, bounds)
    assert len(branches) >= 2
    assert np.max(np.abs(branches[0] - park_q)) < 0.01


def test_load_bound_held_run_e009a722(tmp_path):
    run_dir = REPO.parents[1] / 'setup/tasks/uwa_program_library/e009a7225aed4a70b2a9d54c96b5a57b'
    if not (run_dir / 'plan/weigh-plan/proof.json').is_file():
        return
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import load_bound_held_run
    from uwa_cell_motion.common import config
    from uwa_cell_motion.hardware_model import HardwareProblem

    hw_prob = HardwareProblem(
        tmp_path / 'hw_bound',
        config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
        REPO / 'config/hardware_inventory.yaml',
    )
    bound = load_bound_held_run(run_dir, hw_prob)
    table_pose = json.loads((run_dir / 'carton-near-ends.json').read_bytes())['T_world_object_candidate']
    weigh_proof = json.loads((run_dir / 'plan/weigh-plan/proof.json').read_bytes())
    assert np.isclose(bound['height_m'], float(weigh_proof['height_m']))
    assert np.isclose(bound['T_world_held_corner'][2, 3], float(table_pose[2][3]) + float(weigh_proof['height_m']))
    assert bound['metadata']['run_id'] == 'e009a7225aed4a70b2a9d54c96b5a57b'
    assert len(bound['metadata']['weigh_proof_sha256']) == 64


def test_continuation_uses_latest_held_grasp_and_invalidates_after_other_motion(tmp_path):
    import sys
    import pytest

    sys.path.insert(0, str(REPO / 'tools'))
    from run_carton_drawing_continuation import PROGRAM, catalog, current_grasp, validate_request

    def record(value, program, mode):
        directory = tmp_path / (f'{value:032x}')
        directory.mkdir()
        (directory / 'run.json').write_text(json.dumps(dict(
            id=directory.name, program=program, mode=mode, started_at=f'2026-12-02T18:00:{value:02d}+08:00')))
        return directory

    grasp = record(1, 'carton-supported-v1', 'live')
    (grasp / 'progress.json').write_text(json.dumps(dict(phase='done', result={})))
    report = dict(success=True, phase='CARTON_LIFTED_AND_WEIGHED', closing_control_result_success=True,
                  measurement_available=True, weighing=dict(assessment='INCONCLUSIVE'))
    (grasp / 'n100-contact-workflow.json').write_text(json.dumps(report))
    record(2, 'oak4-camera-calibration-v1', 'calibrate')
    planning = record(3, PROGRAM, 'live')
    assert current_grasp(tmp_path) == (grasp, report)
    assert catalog(tmp_path, live=True)['live_available'] is True
    (planning / 'motion-may-have-run').touch()
    with pytest.raises(ValueError, match='Finish Supported carton grasp'):
        current_grasp(tmp_path)
    record(4, 'return-to-home-v1', 'live')
    with pytest.raises(ValueError, match='Finish Supported carton grasp'):
        current_grasp(tmp_path)
    validate_request(dict(held_carton_confirmed=True, left_grippers_empty=True))
    with pytest.raises(ValueError, match='Confirm'):
        validate_request(dict(held_carton_confirmed=True, left_grippers_empty=1))


def test_continuation_reference_keeps_full_three_face_suffix_and_controller_grid():
    import sys
    from types import SimpleNamespace
    import pytest

    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import checked_reference, drawing_mark, phase_controller_arrays
    from uwa_cell_description.configuration import joint_names

    reference = REPO.parents[1] / 'setup/tasks/carton-drawing-1to1-20261201/bound_e009a722'
    path = reference / 'hardware_0p1/proof.json'
    if not path.is_file():
        pytest.skip('The recorded controller reference is stored in the workspace.')
    proof = json.loads(path.read_bytes())
    teacher = SimpleNamespace(problem=SimpleNamespace(signature=proof['model_signature']),
                              dimensions=np.asarray(proof['measured_carton']['dimensions_nominal_m']))
    _, phases = checked_reference(reference, teacher)
    assert len(phases) == 26
    assert phases[0][0]['id'] == 'approach_y_max'
    assert phases[-1][0]['id'] == 'return_box'
    names = joint_names('right_front')
    raw = phases[0][0]
    times, values = phase_controller_arrays(raw, names)
    assert times.tolist() == [point['time'] for point in raw['trajectories']['right_front']['points']]
    assert values[0, 0, :].tolist() == [raw['start'][joint] for joint in names]
    face, stroke = drawing_mark('draw_z_min_edge_1', teacher.dimensions)
    assert face == 'z_min'
    assert np.allclose(stroke, [[-.02, -.02, -.09], [.02, -.02, -.09]])
    raw['trajectories']['right_front']['points'][0]['velocities'][0] = .001
    with pytest.raises(ValueError, match='boundaries must be at rest'):
        phase_controller_arrays(raw, names)


def test_drawing_force_comparison_is_signed_and_only_flags_changes_above_10_n():
    import sys
    import pytest

    sys.path.insert(0, str(REPO / 'tools'))
    from carton_drawing_force import HOLDERS, compare_windows

    def samples(force):
        return [dict(q=[0.] * 6, wrench_base=[0., 0., -force, 0., 0., 0.],
                     payload_kg=.3, payload_cog=[0.] * 3, tcp_offset=[0.] * 6)
                for _ in range(3)]

    rotations = {arm: np.eye(3) for arm in HOLDERS}
    snapshot = dict(arms={arm: dict(samples=[dict(actual_q=[0.] * 6)]) for arm in HOLDERS})
    weighing = dict(arms={arm: dict(lifted=dict(downward_median_n=0.)) for arm in HOLDERS})
    current = dict(right_front=samples(10.), right_rear=samples(-.48))
    windows = dict(recorded=dict(arms={arm: samples(0.) for arm in HOLDERS}), current=dict(arms=current))
    assert compare_windows(windows, weighing, rotations, snapshot)['exceeded'] == []
    current['right_front'] = samples(10.01)
    current['right_rear'] = samples(-10.01)
    result = compare_windows(windows, weighing, rotations, snapshot)
    assert result['exceeded'] == list(HOLDERS)
    current['right_front'][0]['payload_kg'] = .4
    with pytest.raises(ValueError, match='payload or TCP changed'):
        compare_windows(windows, weighing, rotations, snapshot)


def test_uniform_retime_and_arc_resample_avoid_double_easing():
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import (
        _arc_length_resample,
        _phase_holders_stationary,
        _retime_controller_phase_uniform,
        interpolated_samples,
    )
    from carton_drawing_limits import drawing_envelope, drawing_limits
    from uwa_cell_description.configuration import joint_names
    from uwa_cell_motion.common import ROBOT_IDS, config
    from uwa_cell_motion.hardware_model import HardwareProblem
    from uwa_cell_tasks.contact_drawing import controller_spline
    from uwa_cell_tasks.timing import interpolation_peaks

    pkg = REPO.parents[1] / 'setup/tasks/uwa_program_library/5f27325fe0e34423aeacb917502a9553/drawing'
    proof_path = pkg / 'hardware_0p1/proof.json'
    if not proof_path.is_file():
        return
    draw_ph = json.loads((pkg / 'hardware_0p1/draw_y_max.json').read_bytes())
    present_ph = json.loads((pkg / 'hardware_0p1/present_z_min.json').read_bytes())
    assert _phase_holders_stationary(draw_ph) is True
    assert _phase_holders_stationary(present_ph) is False

    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        prob = HardwareProblem(
            Path(tmp), config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
            REPO / 'config/hardware_inventory.yaml',
        )
        names = [j for a in ROBOT_IDS for j in joint_names(a)]
        # Same speed: stationary-holder retiming must preserve duration with zero double-easing.
        lim33 = drawing_limits(33.333333333333336)
        env33 = drawing_envelope(prob, list(ROBOT_IDS), 33.333333333333336)
        kept, samples33 = _retime_controller_phase_uniform(
            draw_ph, names, draw_ph['start'], lim33, env33, retime=False, holder_override=True,
        )
        assert abs(kept['duration_s'] - draw_ph['duration_s']) < 1e-9
        assert len(samples33) >= 100

        # Faster speed (50%): uniformly sped-up curve stays within acceleration & TCP bounds and is faster.
        lim50 = drawing_limits(50.0)
        env50 = drawing_envelope(prob, list(ROBOT_IDS), 50.0)
        fast, _ = _retime_controller_phase_uniform(
            present_ph, names, present_ph['start'], lim50, env50, retime=True, holder_override=False,
        )
        assert fast['duration_s'] < present_ph['duration_s']
        for arm, tr in fast['trajectories'].items():
            env50.check_trajectory(arm, tr['points'])
            assert max(interpolation_peaks(tr, 2)) <= lim50['acceleration_rad_s2'] + 1e-8

        # Arc-length resampling of present_z_min preserves ~69.2 s at 33% instead of ~96.6 s double-easing.
        pts = present_ph['trajectories']['left_rear']['points']
        times = np.array([p['time'] for p in pts])
        vals = np.zeros((len(times), 3, 24))
        for ai, arm in enumerate(ROBOT_IDS):
            for ki, key in enumerate(('positions', 'velocities', 'accelerations')):
                vals[:, ki, ai * 6:(ai + 1) * 6] = [p[key] for p in present_ph['trajectories'][arm]['points']]
        q_grid, knots = _arc_length_resample(times, vals, target_step=0.015, max_knots=200)
        t_new, _, _, _ = controller_spline(q_grid, knots, (0.1, 0.2, 2.0), 'present_z_min')
        assert 60.0 < float(t_new[-1]) <= present_ph['duration_s'] + 1.0


def test_exact_min_neighbor_gap_matches_brute_force(tmp_path):
    import sys
    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import _exact_min_neighbor_gap
    from uwa_cell_description.configuration import joint_names, load_layout
    from uwa_cell_motion.common import PAIRS, ROBOT_IDS, config
    from uwa_cell_motion.hardware_model import HardwareProblem

    prob = HardwareProblem(
        tmp_path / 'hw_gap',
        config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
        REPO / 'config/hardware_inventory.yaml',
    )
    layout = load_layout()
    base = {j: float(v) for a in ROBOT_IDS for j, v in zip(joint_names(a), layout['robots'][a]['initial_positions'])}
    base.update({j: 0.0 for a in ROBOT_IDS for j in prob.names[a][6:]})
    for shift in (0.0, 0.25, -0.25):
        st = dict(base)
        st['left_rear_shoulder_pan_joint'] += shift
        brute = min(prob.spheres.nearest(prob.spheres.world(st), a, b)['clearance_m'] for a, b in PAIRS)
        pruned = _exact_min_neighbor_gap(prob.spheres, st, float('inf'), 0.04)
        assert abs(pruned - brute) < 1e-12


def test_repeat_pose_uses_current_holders_and_rejects_inconsistent_grips():
    import sys
    from types import SimpleNamespace

    import pytest

    sys.path.insert(0, str(REPO / 'tools'))
    from plan_carton_drawing_1to1 import HOLDERS, measured_repeat_pose

    offsets = {arm: np.eye(4) for arm in HOLDERS}
    offsets[HOLDERS[1]][0, 3] = .44
    pose = np.eye(4)
    pose[:3, 3] = [.27, .21, 1.16]
    state = {arm: pose @ offsets[arm] for arm in HOLDERS}
    model = SimpleNamespace(chains={arm: SimpleNamespace(forward=lambda q, a=arm: q[a]) for arm in HOLDERS})

    np.testing.assert_allclose(measured_repeat_pose(model, state, offsets), pose)
    state[HOLDERS[0]][1, 3] += .004
    with pytest.raises(ValueError, match='disagree with the recorded carton grip .*4.00 mm'):
        measured_repeat_pose(model, state, offsets)


def test_sync_pilot_fits_small_measured_grip_error_without_relaxing_closure(monkeypatch):
    from types import SimpleNamespace

    import pytest

    monkeypatch.syspath_prepend(str(REPO / 'tools'))
    from carton_sync_geometry import HOLDERS, fit_pilot_grip

    offsets = {arm: np.eye(4) for arm in HOLDERS}
    offsets[HOLDERS[1]][0, 3] = .44
    tools = {arm: offset.copy() for arm, offset in offsets.items()}
    tools[HOLDERS[1]][1, 3] = .00012
    model = SimpleNamespace(chains={arm: SimpleNamespace(forward=lambda q, arm=arm: q[arm]) for arm in HOLDERS})

    center, fitted, error = fit_pilot_grip(model, tools, offsets)
    assert center[1, 3] == pytest.approx(.00006)
    assert error['translation_m'] == pytest.approx(.00012)
    for arm in HOLDERS:
        np.testing.assert_allclose(center @ fitted[arm], tools[arm], atol=1e-12)
    assert offsets[HOLDERS[1]][1, 3] == 0.

    tools[HOLDERS[1]][1, 3] = .011
    with pytest.raises(ValueError, match='disagree with the recorded carton grip'):
        fit_pilot_grip(model, tools, offsets)


def test_drawing_can_confirm_an_earlier_completed_reference(tmp_path):
    import sys
    import pytest

    sys.path.insert(0, str(REPO / 'tools'))
    from carton_drawing_repeat import COMPLETED, PROGRAM, sha, repeat_evidence
    from run_carton_drawing_continuation import catalog, current_repeat, held_drawing_reference, validate_request

    def record(n, program):
        directory = tmp_path / f'{n:032x}'
        directory.mkdir()
        (directory / 'run.json').write_text(json.dumps(dict(
            id=directory.name, program=program, mode='live', started_at=f'2026-12-03T16:00:{n:02d}+08:00')))
        return directory

    def write(path, value):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value))
        return sha(path.read_bytes())

    source = record(1, 'carton-supported-v1')
    report = dict(success=True, phase='CARTON_LIFTED_AND_WEIGHED', closing_control_result_success=True)
    write(source / 'n100-contact-workflow.json', report)
    write(source / 'progress.json', dict(phase='done', result={}))
    last = record(2, PROGRAM)
    (last / 'motion-may-have-run').touch()
    write(last / 'exit.json', dict(code=0))
    write(last / 'progress.json', dict(phase='done', result=dict(
        grasp_run=source.name, execution=dict(phase=COMPLETED))))
    arms = ['left_rear', 'right_front', 'right_rear']
    end = dict(right_front_elbow_joint=-1.2)
    binding = dict(run_id=source.name)
    hw = last / 'drawing/hardware_0p1'
    phase_shas = dict(
        return_box=write(hw / 'return_box.json', dict(end=end)),
        approach_y_max=write(hw / 'approach_y_max.json', dict(start=end)),
    )
    qualification = write(hw / 'proof.json', dict(bound_held_run=binding, controller_files=phase_shas,
                          grasp_offsets={}, measured_carton=dict(dimensions_nominal_m=[.44, .34, .18])))
    dispatch = dict(kind='carton_drawing_continuation', physical_tool=False, end=end,
                    phases=[dict(phase='return_box', arms=arms)], grasp_binding=binding,
                    model_identity='bound-model', qualification_sha256=qualification)
    dispatch_sha = write(last / 'execution/plan.json', dispatch)
    write(last / 'execution/result.json', dict(success=True, phase=COMPLETED, plan_sha256=dispatch_sha,
          finger_commands={}, segments=[dict(phase='return_box', arms=arms, executed=True)]))

    assert current_repeat(tmp_path) == (last, source, report)
    assert repeat_evidence(last)['end'] == end
    assert catalog(tmp_path, live=True)['held_drawing_run'] == last.name
    assert catalog(tmp_path, live=True)['live_available']
    assert held_drawing_reference(tmp_path) == (last, source, report)
    validate_request(dict(held_carton_confirmed=True, left_grippers_empty=True, held_drawing_run=last.name))
    with pytest.raises(ValueError, match='latest completed drawing'):
        validate_request(dict(held_carton_confirmed=True, left_grippers_empty=True, held_drawing_run='../last'))
    write(hw / 'return_box.json', dict(end=dict(right_front_elbow_joint=0.)))
    with pytest.raises(ValueError, match='drawing files changed'):
        repeat_evidence(last)
    write(hw / 'return_box.json', dict(end=end))

    failed = record(3, PROGRAM)
    (failed / 'motion-may-have-run').touch()
    write(failed / 'exit.json', dict(code=1))
    write(failed / 'progress.json', dict(phase='failed', error='ROS response timed out'))
    with pytest.raises(ValueError, match='no confirmed held endpoint'):
        current_repeat(tmp_path)
    assert held_drawing_reference(tmp_path) == (last, source, report)

    record(4, 'return-to-home-v1')
    with pytest.raises(ValueError, match='not a completed drawing run'):
        current_repeat(tmp_path)
    assert catalog(tmp_path, live=True)['held_drawing_run'] == last.name
    assert catalog(tmp_path, live=True)['live_available']
    new_grasp = record(5, 'carton-supported-v1')
    write(new_grasp / 'n100-contact-workflow.json', report)
    write(new_grasp / 'progress.json', dict(phase='done', result={}))
    assert held_drawing_reference(tmp_path) == (None, new_grasp, report)


def test_drawing_actions_remain_available_without_a_reference(tmp_path):
    from run_carton_drawing_continuation import catalog

    entry = catalog(tmp_path, live=True)
    assert entry['held_drawing_run'] is None
    assert entry['grasp_run'] is None
    assert entry['plan_available'] and entry['live_available']
    assert 'completed Supported carton grasp' in entry['live_blocker']
