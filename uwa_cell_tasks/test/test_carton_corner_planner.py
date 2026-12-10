from pathlib import Path
import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))

import plan_carton_corners as planning


@pytest.mark.parametrize('corner_id', ['x_max_y_max_z_max', 'x_min_y_min_z_min'])
def test_continuous_wall_targets_inset_both_adjacent_edges(monkeypatch, corner_id):
    signs = planning.CORNERS[corner_id]
    corner = signs * np.array([.22, .17, .09])
    direction = np.array([0., signs[1], 0.])
    rectangle = dict(x_min=.011, x_max=.010, z_min=.010, z_max=.012)
    planner = SimpleNamespace(continuous_feed=.010,
                              continuous_rectangle=rectangle,
                              teacher=SimpleNamespace(triangles=[]))
    monkeypatch.setattr(planning, 'first_surface', lambda triangles, point, outward: point)

    targets = planning.CornerPlanner.side_contact_surfaces(planner, corner, direction, signs)

    assert len(targets) == 1
    expected = [.010, 0., .012]
    np.testing.assert_allclose(targets[0], corner - signs * expected)


def test_align_opposite_wall_preserves_one_world_probe_axis():
    turned = np.eye(4)
    turned[:3, 3] = [1., 2., 3.]
    outward = np.array([-.6, .8, 0.])
    aligned = planning.align_wall(turned, -1., outward)
    np.testing.assert_allclose(-aligned[:3, 1], outward, atol=1e-8)
    np.testing.assert_array_equal(aligned[:3, 3], turned[:3, 3])
    assert np.linalg.det(aligned[:3, :3]) == pytest.approx(1.)


def test_wall_rectangle_allows_lowering_its_top_without_crossing_the_bottom():
    rectangle = dict(x_min=.012, x_max=.012, z_min=.010, z_max=.031)
    assert planning.valid_wall_rectangle(rectangle, [.44, .345, .18])
    assert not planning.valid_wall_rectangle(dict(rectangle, z_max=.175), [.44, .345, .18])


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


def test_nominal_axis_window_reserves_travel_after_latest_contact():
    probe = planning.read_recipe(planning.DEFAULT_NOMINAL_RECIPE, physical=True, nominal=True)['probe']
    assert probe['clearance_m'] == .022
    assert probe['clearance_m'] + 2 * probe['axial_uncertainty_m'] == pytest.approx(.028)
    assert probe['maximum_travel_m'] == pytest.approx(probe['clearance_m'] + probe['maximum_depth_m'])
    with pytest.raises(ValueError, match='maximum_depth_m exceeds'):
        planning.read_recipe(planning.DEFAULT_NOMINAL_RECIPE, physical=True)


def test_clip_contact_cloud_interpolates_crossing_edges():
    cloud = np.array([[0., 0., 0.], [2., 0., 2.], [0., 2., 2.]])
    edges = np.array([[0, 1], [0, 2], [1, 2]])
    clipped = planning.clip_contact_cloud(cloud, edges, np.array([0., 0., 1.]), 1.)
    np.testing.assert_allclose(clipped, [[0., 0., 0.], [1., 0., 1.], [0., 1., 1.]])


def test_fingertip_limit_uses_the_hull_inside_the_carton_shell_box():
    from carton_corner_geometry import BOX_EDGES, corners

    hull = planning.ConvexHull(corners([1., 1., 1.]) + 1.)
    points = planning.hull_box_vertices(hull.points, BOX_EDGES, hull.equations, np.eye(3), np.zeros(3),
                                        np.ones(3), np.full(3, 3.))
    assert len(np.unique(points, axis=0)) == 8
    np.testing.assert_allclose(points.min(axis=0), [1., 1., 1.])
    np.testing.assert_allclose(points.max(axis=0), [2., 2., 2.])


def test_n100_matched_layout_writes_absolute_pro_board_references(tmp_path):
    import yaml

    from carton_corner_geometry import LAYOUT_CONFIG, N100_MATCHED_LAYOUT, n100_matched_layout

    path = n100_matched_layout(tmp_path)
    data = yaml.safe_load(path.read_text())
    assert set(data) == set(N100_MATCHED_LAYOUT)
    assert path.parent == tmp_path
    # References must survive a move of the temporary file, so they are absolute.
    for key, value in data.items():
        assert Path(value).is_absolute() and Path(value).is_file(), key
        assert Path(value).name == Path(N100_MATCHED_LAYOUT[key]).name or key == 'base_layout'
    assert Path(data['physical_geometry']).parent.name == 'pro_boards_20261130'
    # The previous PRO geometry is not the currently calibrated 2026-12-08 one.
    current = yaml.safe_load((LAYOUT_CONFIG / 'cell_layout_calibrated.yaml').read_text())
    assert current['physical_geometry'] != N100_MATCHED_LAYOUT['physical_geometry']
    assert Path(data['base_layout']).name == 'cell_layout.yaml'
    assert not (tmp_path / 'cell_layout_calibrated.yaml').exists()


def test_layout_fallback_only_accepts_an_exact_identity_match(monkeypatch, tmp_path):
    """A near miss keeps the hard snapshot/model error; only an exact hash replaces."""
    import carton_corner_geometry as geometry

    calls = []

    def fake_problem(directory, cfg, inventory, layout_path=None, **kwargs):
        calls.append(layout_path)
        return SimpleNamespace(directory=Path(directory), cfg=cfg, layout_path=layout_path,
                               original_description='<robot/>')

    def fake_identity(problem):
        # Only the generated N100 layout reference carries the snapshot hash.
        return 'n100-pro' if problem.layout_path is not None else 'local-calibrated'

    snapshot_path = tmp_path / 'snapshot.json'
    snapshot_path.write_text('{"model_identity": "n100-pro"}')

    monkeypatch.setattr(geometry.drawing, 'lightweight_hardware_problem', fake_problem)
    monkeypatch.setattr(geometry, 'model_identity', fake_identity)
    monkeypatch.setattr(geometry, 'load_reference', lambda _: ({}, {}, 'ref-sha'))
    # Stop right after the identity decision, before the FCL cell model is built.
    monkeypatch.setattr(geometry.drawing, 'right_table_mount_obstacles',
                        lambda *args: (_ for _ in ()).throw(RuntimeError('stop')))

    with pytest.raises(RuntimeError, match='stop'):
        geometry.build_scene(tmp_path / 'model', tmp_path / 'ref', dict(kind='virtual_pen'), 33.333,
                             snapshot=snapshot_path)
    # Exact hash match replaced the calibrated layout with the matched one.
    assert calls == [None, (tmp_path / 'model' / 'n100-matched-layout.yaml')]
    assert (tmp_path / 'model' / 'n100-matched-layout.yaml').is_file()

    # An unmatched identity must still fail hard, without silent acceptance.
    calls.clear()
    snapshot_path.write_text('{"model_identity": "never-matches"}')
    with pytest.raises(ValueError, match='Snapshot and local cell model differ'):
        geometry.build_scene(tmp_path / 'model2', tmp_path / 'ref', dict(kind='virtual_pen'), 33.333,
                             snapshot=snapshot_path)
    assert calls == [None, (tmp_path / 'model2' / 'n100-matched-layout.yaml')]


@pytest.mark.parametrize('disagreement', [0., .00288, .005])
def test_holder_grip_center_keeps_the_two_estimates_before_rebinding(disagreement):
    from carton_corner_geometry import holder_grip_center

    holders = planning.drawing.HOLDERS
    offsets = {arm: np.eye(4) for arm in holders}
    start = {name: 0. for arm in planning.drawing.ROBOT_IDS for name in planning.drawing.joint_names(arm)}

    class Chain:
        def __init__(self, shift):
            self.shift = shift

        def forward(self, state):
            pose = np.eye(4)
            pose[0, 3] = self.shift
            return pose

    problem = SimpleNamespace(chains={holders[0]: Chain(0.), holders[1]: Chain(disagreement)})
    center, new_offsets, poses, error = holder_grip_center(problem, start, offsets, holders)
    if disagreement:
        assert error['translation_m'] == pytest.approx(disagreement)
        np.testing.assert_allclose([pose[0, 3] for pose in poses], [disagreement / 2, 0., disagreement])
        for arm in holders:
            np.testing.assert_allclose(center @ new_offsets[arm], problem.chains[arm].forward(start))
    else:
        assert error is None and poses == ()


def test_nominal_roll_order_is_coarse_to_fine():
    order = [round(float(np.degrees(roll))) for roll in planning.nominal_roll_order()]
    assert order[:4] == [0, 90, 180, 270]
    assert order[4:8] == [45, 135, 225, 315]
    assert sorted(order) == sorted(range(0, 360, 15))
    assert len(order) == len(set(order)) == 24
    # The z-axis approach must be reachable before any inset or 15-deg step.
    assert order[0] == 0


def test_side_wall_recess_moves_the_model_and_preserves_both_holder_estimates():
    from carton_corner_geometry import apply_side_wall_recess

    mean, first, second = (np.eye(4) for _ in range(3))
    first[0, 3], second[0, 3] = -.002, .002
    holders = planning.drawing.HOLDERS
    chain = SimpleNamespace(forward=lambda state: np.eye(4))
    teacher = SimpleNamespace(problem=SimpleNamespace(chains=dict.fromkeys(holders, chain)),
                              offsets={}, inv_center=np.eye(4))
    scene = SimpleNamespace(center=mean, stationary_poses=(mean, first, second),
                            teacher=teacher, binding={}, start={})
    apply_side_wall_recess(scene, .010)
    np.testing.assert_allclose([pose[:3, 3] for pose in scene.stationary_poses],
                               [[0., -.010, 0.], [-.002, -.010, 0.], [.002, -.010, 0.]])
    for arm in holders:
        np.testing.assert_allclose(scene.center @ teacher.offsets[arm], np.eye(4))
    assert scene.binding['nominal_side_wall_recess_m'] == .010


def test_nominal_travel_grid_includes_the_latest_contact_position():
    probes = planning.read_recipe(planning.DEFAULT_NOMINAL_RECIPE, physical=True, nominal=True)['probe']
    start = min(probes['maximum_travel_m'], probes['clearance_m'] + probes['maximum_depth_m'])
    latest = probes['clearance_m'] + 2 * probes['axial_uncertainty_m']
    grid = planning.nominal_travel_grid(start, latest, probes['maximum_step_m'])
    assert grid[0] == pytest.approx(start), 'search must start at full travel'
    assert latest == pytest.approx(.028)
    # execute_carton_corner_contact requires 0 < first < last < travel, so the
    # final travel must stay strictly beyond the latest contact position.
    assert all(travel > latest + 1e-6 for travel in grid)
    assert grid == pytest.approx([.030, .0295, .029, .0285]), 'stops one step above latest'
    assert all(b < a for a, b in zip(grid, grid[1:])), 'strictly descending'


def test_nominal_recipe_allows_12_mm_and_other_recipes_stay_at_10_mm(tmp_path):
    import json

    nominal = planning.read_recipe(planning.DEFAULT_NOMINAL_RECIPE, physical=True, nominal=True)
    assert nominal['corner_tolerance_m'] == pytest.approx(.012)
    assert planning.read_recipe(planning.DEFAULT_RECIPE)['corner_tolerance_m'] == pytest.approx(.01)
    assert planning.read_recipe(planning.DEFAULT_PHYSICAL_RECIPE, physical=True)['corner_tolerance_m'] == .01

    recipe = json.loads(planning.DEFAULT_NOMINAL_RECIPE.read_bytes())
    for tolerance, allowed in ((.011, True), (.012, True), (.0105, True), (.0121, False), (.0099, False)):
        recipe['corner_tolerance_m'] = tolerance
        path = tmp_path / f'nominal-{tolerance}.json'
        path.write_text(json.dumps(recipe))
        if allowed:
            assert planning.read_recipe(path, physical=True, nominal=True)['corner_tolerance_m'] == tolerance
        else:
            with pytest.raises(ValueError, match='nominal corner tolerance'):
                planning.read_recipe(path, physical=True, nominal=True)

    # A widened tolerance is never accepted outside the nominal pilot.
    for physical, probe in ((True, dict(clearance_m=.027, maximum_depth_m=.003, axial_uncertainty_m=.001)),
                            (False, dict(clearance_m=.005, maximum_depth_m=.003, axial_uncertainty_m=.001))):
        recipe['corner_tolerance_m'] = .012
        recipe['probe'].update(probe)
        recipe['probe']['maximum_travel_m'] = min(recipe['probe']['maximum_travel_m'],
                                                  .03 if physical else .008)
        path.write_text(json.dumps(recipe))
        with pytest.raises(ValueError, match='reviewed corner tolerance is 10 mm'):
            planning.read_recipe(path, physical=physical)


def test_check_only_applies_the_support_envelope_when_it_is_installed():
    """A holder-spread fallback sets stationary_poses without support_bounds."""
    planner = planning.CornerPlanner.__new__(planning.CornerPlanner)
    holder = planning.drawing.HOLDERS[1]
    problem = SimpleNamespace(chains={holder: SimpleNamespace(forward=lambda state: np.eye(4))}, spheres={})
    planner.teacher = SimpleNamespace(problem=problem, offsets={holder: np.eye(4)},
                                      full_check=lambda pose, state: True)
    planner.scene = SimpleNamespace(center=np.eye(4), stationary_poses=(np.eye(4), np.eye(4)), support_bounds=None)
    planner.worker_chain = SimpleNamespace(forward=lambda state: np.eye(4))
    planner.tool_point = np.zeros(3)
    planner.object_pose = lambda state: np.eye(4)
    planner.physical = planner.nominal = False
    planner.tolerance = .01
    planner._allow_tip = lambda allowed: None
    # No support_bounds must not raise while both holder poses are checked.
    assert planner.check({}) is None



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


def test_timing_efficiency_flags_slow_motion_and_passes_topp():
    from uwa_cell_tasks.timing import timing_efficiency

    t_slow = np.linspace(0., 300., 61)
    q_slow = np.linspace(0., 3.0, 61)
    v_slow = np.full(61, 0.01)
    slow_traj = dict(arm=dict(points=[
        dict(time=float(t), positions=[float(q), 0., 0., 0., 0., 0.],
             velocities=[float(v), 0., 0., 0., 0., 0.], accelerations=[0.] * 6)
        for t, q, v in zip(t_slow, q_slow, v_slow)
    ]))
    slow_report = timing_efficiency(slow_traj, .1)
    assert slow_report['slow_warning'] is True
    assert slow_report['peak_utilization'] < .2

    t_fast = np.linspace(0., 33., 61)
    v_fast = 0.095 * np.sin(np.pi * t_fast / 33.)
    q_fast = np.linspace(0., 3.0, 61)
    fast_traj = dict(arm=dict(points=[
        dict(time=float(t), positions=[float(q), 0., 0., 0., 0., 0.],
             velocities=[float(v), 0., 0., 0., 0., 0.], accelerations=[0.] * 6)
        for t, q, v in zip(t_fast, q_fast, v_fast)
    ]))
    fast_report = timing_efficiency(fast_traj, .1)
    assert fast_report['slow_warning'] is False
    assert fast_report['peak_utilization'] > .9


def test_archive_path_deduplicates_ramp_clusters(monkeypatch):
    planner = planning.CornerPlanner.__new__(planning.CornerPlanner)
    stations = {'upright': np.eye(4), 'tilted': np.eye(4) * 2, 'turned': np.eye(4) * 3}
    planner.stations = stations
    planner.archive_object_inverse = np.eye(4)
    planner.holder_chain = SimpleNamespace(forward=lambda rec: np.eye(4))
    planner.object_pose = lambda st: stations['turned'] if st.get('done') else stations['upright']
    solve_calls = []

    def fake_solve(pose, prev):
        solve_calls.append(pose)
        return dict(prev, done=True)

    planner.teacher = SimpleNamespace(solve=fake_solve)
    n_names = len(planning.NAMES)
    # 150s phases with standstill ends -> would yield ~600 clustered samples without resampling.
    t = np.array([0., 45., 55., 95., 105., 150.])
    base = np.array([0., 0., 0.25, 0.75, 1.0, 1.0])

    def fake_arrays(src, names):
        vals = np.zeros((6, 3, n_names))
        vals[:, 0, 0] = base + float(src['offset'])
        return t, vals

    planner.scene = SimpleNamespace(archived={
        'present_z_min': {'offset': 0.},
        'present_y_min': {'offset': 1.},
    })
    monkeypatch.setattr(planning.drawing, 'phase_controller_arrays', fake_arrays)
    start = {j: 0. for j in planning.NAMES}
    path, progress = planner.archive_path(stations['upright'], stations['turned'], start)
    q0 = np.array([row[planning.NAMES[0]] for row in progress], dtype=float)
    steps = np.abs(np.diff(q0))
    assert len(path) < 120
    assert np.min(steps) > 0.015
    assert np.max(steps) < 0.03
    assert len(path) == len(progress)
    assert len(solve_calls) == len(path) - 1


def test_retime_trajectory_group_auto_fixes_slow_and_enforces_hard_gate(monkeypatch):
    from uwa_cell_tasks import timing as timing_mod

    t_slow = np.linspace(0., 120., 61)
    s = .5 - .5 * np.cos(np.pi * np.linspace(0., 1., 61))
    ds_dt = .5 * np.pi / 120. * np.sin(np.pi * np.linspace(0., 1., 61))
    d2s_dt2 = .5 * (np.pi / 120.) ** 2 * np.cos(np.pi * np.linspace(0., 1., 61))
    slow_traj = {
        'right_front': {
            'joint_names': ['j0', 'j1', 'j2', 'j3', 'j4', 'j5'],
            'duration_s': 120.,
            'points': [
                dict(time=float(t), positions=[float(3.0 * sv), 0., 0., 0., 0., 0.],
                     velocities=[float(3.0 * v), 0., 0., 0., 0., 0.],
                     accelerations=[float(3.0 * a), 0., 0., 0., 0., 0.])
                for t, sv, v, a in zip(t_slow, s, ds_dt, d2s_dt2)
            ],
        },
    }
    # Contact/probe phases must keep their reviewed timing.
    kept, kept_eff, kept_flag = timing_mod.retime_trajectory_group(
        slow_traj, (.15, .2, 2.), is_contact_or_probe=True,
    )
    assert kept_flag is False
    assert kept['right_front']['duration_s'] == 120.
    assert kept_eff['slow_warning'] is True

    # Non-probe slow phases are retimed automatically near the 0.15 rad/s limit.
    fast, fast_eff, retimed = timing_mod.retime_trajectory_group(
        slow_traj, (.15, .2, 2.), enforce_efficiency=True,
    )
    assert retimed is True
    assert fast['right_front']['duration_s'] < 30.
    assert fast_eff['peak_utilization'] > .85
    assert fast_eff['slow_warning'] is False

    # Hard gate rejects a non-probe trajectory that stays slow without a TCP limit.
    from uwa_cell_motion import smooth_paths
    monkeypatch.setattr(smooth_paths, 'plan_time_optimal',
                        lambda q, k, **kw: (t_slow, np.stack([
                            np.column_stack([3.0 * s, np.zeros((61, 5))]),
                            np.column_stack([3.0 * ds_dt, np.zeros((61, 5))]),
                            np.column_stack([3.0 * d2s_dt2, np.zeros((61, 5))]),
                        ], axis=1)))
    with pytest.raises(ValueError, match='Slow motion'):
        timing_mod.retime_trajectory_group(slow_traj, (.15, .2, 2.), enforce_efficiency=True)


def test_cross_module_speed_limit_50pct_and_replay_retiming(tmp_path, monkeypatch):
    from uwa_cell_tasks.motion_review import START_PERCENT, caps
    from uwa_cell_control import object_scan_plan, parallel_scan, parking, scan_separation
    from uwa_cell_description.configuration import joint_names

    assert START_PERCENT == 50.
    assert caps(START_PERCENT) == pytest.approx((.15, .125))

    # Parking accepts up to 0.15 rad/s and rejects above 0.15 rad/s.
    with pytest.raises(ValueError, match='Parking limits: velocity <=0.15 rad/s'):
        parking.plan_parking(SimpleNamespace(check=lambda _: (True, [])), {}, 'right_front', {}, velocity=.16)
    with pytest.raises(ValueError, match='Start state|in collision'):
        parking.plan_parking(SimpleNamespace(check=lambda *a, **kw: (False, []), description='<robot/>', bounds={}),
                             {}, 'right_front', {}, velocity=.15)

    # Object scan schedule accepts 0.15 rad/s and rejects 0.16 rad/s.
    rid = 'right_front'
    names = joint_names(rid)
    start = dict(zip(names, np.zeros(6)))
    with pytest.raises(ValueError, match='0.15 rad/s'):
        object_scan_plan.checked_schedule(SimpleNamespace(check=lambda _: (True, [])), start,
                                          {rid: [dict(joints=[0.05] + [0.] * 5, camera_world=np.eye(4).tolist())]},
                                          lambda _: True, velocity=.16)
    res = object_scan_plan.checked_schedule(
        SimpleNamespace(check=lambda _: (True, [])), start,
        {rid: [dict(joints=[0.05] + [0.] * 5, camera_world=np.eye(4).tolist())]},
        lambda _: True, velocity=.15,
    )
    assert res is not None and max(abs(np.asarray(res[1][0]['points'][1]['velocities']))) >= 0.0

    # Parallel scan ceiling allows up to 0.15 rad/s and rejects > 0.15 rad/s.
    plan_file = tmp_path / 'scan.json'
    analysis_file = tmp_path / 'analysis.json'
    urdf_file = tmp_path / 'cell.urdf'
    snap_file = tmp_path / 'snap.json'
    urdf_file.write_text('<robot name="cell"/>')
    snap_file.write_text('{}')
    import hashlib
    snap_sha = hashlib.sha256(b'{}').hexdigest()
    from uwa_cell_motion.common import ROBOT_IDS
    steps = [dict(arm=a, purpose='common_object_initial_view',
                  points=[dict(time=0., positions=[0.] * 6, velocities=[0.] * 6, accelerations=[0.] * 6),
                          dict(time=1., positions=[.1] + [0.] * 5, velocities=[.15] + [0.] * 5, accelerations=[0.] * 6)])
             for a in ROBOT_IDS] + [
        dict(arm=a, purpose='additional_object_view',
             points=[dict(time=0., positions=[.1] + [0.] * 5, velocities=[0.] * 6, accelerations=[0.] * 6),
                     dict(time=1., positions=[.2] + [0.] * 5, velocities=[.16] + [0.] * 5, accelerations=[0.] * 6)])
        for a in ROBOT_IDS
    ]
    plan_file.write_text(json.dumps(dict(snapshot=str(snap_file), snapshot_sha256=snap_sha, steps=steps)))
    analysis_file.write_text(json.dumps(dict(
        source_plan_sha256=hashlib.sha256(plan_file.read_bytes()).hexdigest(),
        source_urdf_sha256=hashlib.sha256(urdf_file.read_bytes()).hexdigest(),
        required_interarm_clearance_m=.04,
        mesh_sha256={},
        phases=dict(initial=dict(all_four_phase_independent_separation_proven=True),
                    extra=dict(all_four_phase_independent_separation_proven=True)),
    )))
    monkeypatch.setattr(scan_separation, 'validated_steps', lambda *a, **kw: None)
    with pytest.raises(ValueError, match='exceeds 0.15rad/s'):
        parallel_scan.load_checked(plan_file, analysis_file)
    steps[4]['points'][1]['velocities'][0] = .15
    plan_file.write_text(json.dumps(dict(snapshot=str(snap_file), snapshot_sha256=snap_sha, steps=steps)))
    analysis_file.write_text(json.dumps(dict(
        source_plan_sha256=hashlib.sha256(plan_file.read_bytes()).hexdigest(),
        source_urdf_sha256=hashlib.sha256(urdf_file.read_bytes()).hexdigest(),
        required_interarm_clearance_m=.04,
        mesh_sha256={},
        phases=dict(initial=dict(all_four_phase_independent_separation_proven=True),
                    extra=dict(all_four_phase_independent_separation_proven=True)),
    )))
    for st in steps[4:]:
        st['points'][1]['velocities'][0] = .15
    plan_file.write_text(json.dumps(dict(snapshot=str(snap_file), snapshot_sha256=snap_sha, steps=steps)))
    analysis_file.write_text(json.dumps(dict(
        source_plan_sha256=hashlib.sha256(plan_file.read_bytes()).hexdigest(),
        source_urdf_sha256=hashlib.sha256(urdf_file.read_bytes()).hexdigest(),
        required_interarm_clearance_m=.04,
        mesh_sha256={},
        phases=dict(initial=dict(all_four_phase_independent_separation_proven=True),
                    extra=dict(all_four_phase_independent_separation_proven=True)),
    )))
    loaded_plan, _, _, _ = parallel_scan.load_checked(plan_file, analysis_file)
    assert len(loaded_plan['steps']) == 8
