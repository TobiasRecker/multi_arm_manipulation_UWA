"""Offline and isolated Action mocks for Return to Home."""

from concurrent.futures import Future
from contextlib import contextmanager
from hashlib import sha256
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / name) for name in ("tools", "uwa_cell_motion", "uwa_cell_tasks")]

import execute_return_home as executor
from prepare_return_home import (
    coupled_qualification, footprint_inside_table, matching_input, support_check, vertical_placement_legs,
)
from return_home_request import ARMS, PLACEMENT_ROUTES, ROUTES, parse_advice, validate_request
from uwa_cell_tasks.motion_review import ReviewStore, START_PERCENT


def object_request(arms, *, action="place"):
    return dict(source="manual", action=action, arms=list(arms), name="Test workpiece",
                size_m=[.1, .12, .04], pose_xyz_yaw_deg=[.2, .3, .47, 0.],
                position_error_m=.002, table="right", target_xy_m=[.25, .25],
                profile="", release="support")


def test_recorded_carton_pose_uses_the_hash_bound_grasp_orientation(tmp_path):
    raw = tmp_path / "multiview/object-pose.json"
    raw.parent.mkdir()
    raw.write_text('{"pose": "camera"}')
    selected = tmp_path / "carton-near-ends.json"
    selected.write_text('{"pose": "grasp"}')
    entry = dict(path=str(selected), sha256=sha256(selected.read_bytes()).hexdigest())
    evidence = dict(inputs=dict(object_pose=entry))
    assert matching_input(evidence, "object_pose", tmp_path) == {"pose": "grasp"}
    selected.write_text('{"pose": "changed"}')
    with pytest.raises(ValueError, match="differs from the lift evidence"):
        matching_input(evidence, "object_pose", tmp_path)
    entry["sha256"] = sha256(raw.read_bytes()).hexdigest()
    assert matching_input(evidence, "object_pose", tmp_path) == {"pose": "camera"}


@pytest.mark.parametrize("members", range(1, 5))
def test_request_and_frozen_stages_support_one_to_four_arms(members):
    arms = list(ARMS[:members])
    request = dict(arms=arms, objects=[object_request(arms)], scene_confirmed=True)
    assert validate_request(request) == request
    trajectory = dict(joint_names=["q"], points=[{"positions": [0.]}])
    item = dict(arms=arms, loaded=[dict(start={"q": 0.}, trajectories={arms[0]:trajectory})], retreat=[], name="A")
    stages = executor.stages(dict(start={"q": 0.}, objects=[item], home=[]))
    assert [stage["kind"] for stage in stages] == ["lower", "open", "withdraw"]
    assert all(stage["arms"] == arms and stage["risk"] == "high" for stage in stages)


def test_keep_holding_accepts_a_group_outside_selected_arms():
    request = dict(arms=[ARMS[0]], objects=[object_request(ARMS[1:3], action="keep")],
                   scene_confirmed=True)
    assert validate_request(request) == request
    request["objects"][0]["action"] = "place"
    with pytest.raises(ValueError, match="Select every arm"):
        validate_request(request)
    request["objects"] = [object_request([ARMS[0]], action="keep")] * 2
    with pytest.raises(ValueError, match="only one"):
        validate_request(request)


def test_hydrogen_cannot_invent_a_route_or_robot_command():
    good = dict(home_routes=list(ROUTES), placement_routes=list(PLACEMENT_ROUTES),
                reason="Prefer direct.", assumptions=[])
    assert parse_advice(json.dumps(good)) == good
    with pytest.raises(ValueError):
        parse_advice(json.dumps(dict(good, home_routes=["movej", *ROUTES[1:]])))
    with pytest.raises(ValueError):
        parse_advice(json.dumps(dict(good, speed=.5)))


def test_coupled_qualification_bounds_relative_displacement():
    obj = dict(name="Fixture", arms=list(ARMS), qualification={})
    assert "no qualification" in coupled_qualification(obj, [.02, 0., 0.])
    obj["qualification"]["loaded_sync"] = dict(max_phase_skew_fraction=.05,
        allowable_relative_translation_m=.003, allowable_relative_rotation_rad=.003)
    assert coupled_qualification(obj, [.02, 0., 0.]) is None
    assert "relative-motion" in coupled_qualification(obj, [.2, 0., 0.])
    obj["arms"] = list(ARMS[:1])
    assert coupled_qualification(obj, [.2, 0., 0.]) is None


def test_placement_retries_from_original_pose_after_blocked_lateral_route(monkeypatch):
    import prepare_return_home as compiler
    attempted = []
    arm = ARMS[0]
    obj = dict(name="Fixture", arms=[arm], qualification={}, release="support", pose=np.eye(4), release_pose=np.eye(4))
    obj["pose"][2, 3] = .1
    obj["release_pose"][0, 3] = .07

    def trajectory(_, start, arms, delta):
        attempted.append((obj["pose"][:3, 3].tolist(), delta.tolist()))
        return {arm: {"duration_s": 1., "delta": delta}}

    def proof(_, start, paths, speed):
        delta = paths[arm]["delta"]
        if delta[0] and obj["pose"][2, 3] <= .11:
            return None, "Fixture obstructs the lower horizontal path"
        return {"min_clearance_m": .1}, None

    monkeypatch.setattr(compiler, "pose_path", trajectory)
    monkeypatch.setattr(compiler, "timed", lambda _, paths, *_limits: paths)
    monkeypatch.setattr(compiler, "prove_group", proof)
    monkeypatch.setattr(compiler, "check_cartesian", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(compiler, "endpoints", lambda start, _paths: dict(start))
    _, groups, blockers, route = compiler.plan_loaded(None, None, [obj], obj, {"q": 0.}, {},
                                                       PLACEMENT_ROUTES, .1, .08)
    assert route == "raise_then_lower"
    assert [g["phase"] for g in groups] == ["Raise for clearance", "Carry to the support", "Lower together"]
    assert len(attempted) == 4 and attempted[0][0] == attempted[1][0]
    assert not blockers
    np.testing.assert_allclose(obj["pose"], obj["release_pose"], atol=1e-15)


def test_force_preview_uses_bounded_steps_in_the_contact_region():
    approach, *probe = vertical_placement_legs(-.019, force_preview=True)
    assert approach[1][2] == pytest.approx(-.009) and approach[2] is None
    assert len(probe) == 10
    assert all(delta[2] == pytest.approx(-.001) and speed == .005 for _, delta, speed in probe)


def test_home_tries_a_parallel_alternative_before_serial_fallback(monkeypatch):
    import prepare_return_home as compiler

    def proof(_problem, _start, trajectories, _speed, _extra):
        if len(trajectories) == 2 and any(t["route"] == "direct" for t in trajectories.values()):
            return None, "Independently progressed direct routes overlap"
        return {"min_clearance_m": .1}, None

    monkeypatch.setattr(compiler, "home_candidates",
                        lambda _p, _s, _a, route, *_: dict(route=route, duration_s=1.))
    monkeypatch.setattr(compiler, "prove_group", proof)
    groups, uses = compiler.plan_home(None, {}, ARMS[:2], list(ROUTES), .1, .08, None)
    assert [g["arms"] for g in groups] == [list(ARMS[:2])]
    assert set(uses.values()) == {"upright_then_base"}


def test_drop_gap_and_landing_inside_support(monkeypatch):
    import prepare_return_home as compiler
    monkeypatch.setattr(compiler, "Chain", lambda *_: SimpleNamespace(forward=lambda _: np.eye(4)))
    problem = SimpleNamespace(original_description="", layout={"tables": {"right": {"width": 1., "length": 1.}}})
    item = compiler.manual_object(dict(object_request([ARMS[0]]), release="drop"))
    item["qualification"] = dict(upright_drop_qualified=True, landing_xy_error_m=.002,
                                 max_release_gap_m=.004)
    with pytest.raises(ValueError, match="drop gap"):
        support_check(problem, item)
    item["qualification"]["max_release_gap_m"] = .006
    _, _, gap, _ = support_check(problem, item)
    assert item["tolerance"] < gap and gap + item["tolerance"] < .006
    item["support"][0, 3] = .49
    with pytest.raises(ValueError, match="fit inside"):
        support_check(problem, item)


def test_complete_single_table_support_does_not_require_old_second_table(monkeypatch):
    import prepare_return_home as compiler
    monkeypatch.setattr(compiler, "Chain", lambda *_: SimpleNamespace(forward=lambda _: np.eye(4)))
    problem=SimpleNamespace(original_description="",layout={"tables":{"right":{"width":1.,"length":1.}}})
    item=compiler.manual_object(object_request([ARMS[0]]))
    item['support_sides']=['left','right'];item['qualification']={}
    support_check(problem,item)
    assert item['support_sides']==['right']
    assert 'conservative footprint' in item['support_selection']


def test_support_requires_all_corners_plus_existing_uncertainty():
    table=np.eye(4);dimensions=dict(width=1.,length=1.)
    points=np.array([[.49,.1,0.],[.49,-.1,0.],[.3,.1,0.],[.3,-.1,0.]])
    assert footprint_inside_table(points,table,dimensions,.005)
    assert not footprint_inside_table(points,table,dimensions,.02)
    points[0,0]=.51
    assert not footprint_inside_table(points,table,dimensions,0.)


def test_thin_board_support_band_preserves_table_penetration_rejection():
    import prepare_return_home as compiler
    entries={}
    model=SimpleNamespace(scene=SimpleNamespace(allowed_collision_matrix=SimpleNamespace(
        set_entry=lambda a,b,allow:entries.update({(a,b):allow}))))
    obj=dict(link='carton',name='Test carton',pose=np.eye(4),bottom_points=np.array([[0.,0.,0.]]),
        boxes=[dict(lo=[-.1,-.1,-.005],hi=[.1,.1,.1])],table_height=0.,
        support_sides=['right'],thin_support_tops={'right_charuco_plate':.003},tolerance=.005)
    compiler.actual_scene(model,[obj],{})
    assert entries[('carton_body','right_charuco_plate')] is True
    raised=np.eye(4);raised[2,3]=.010
    compiler.actual_scene(model,[obj],{},moving=obj,pose=raised)
    assert entries[('carton_body','right_charuco_plate')] is False
    below=np.eye(4);below[2,3]=-.001
    with pytest.raises(ValueError,match='below the support plane'):
        compiler.actual_scene(model,[obj],{},moving=obj,pose=below)


def test_partial_open_reports_each_arm_and_prevents_continue(monkeypatch):
    reads = []

    def make_gripper(arm):
        @contextmanager
        def scope():
            def opening(**_):
                reads.append(arm)
                if arm == ARMS[1]:
                    raise TimeoutError("Controller result unknown")
                return dict(success=True, position_raw=3, status=dict(registers=dict(OBJ=3, PRE=0, FLT=0, POS=3)))
            yield SimpleNamespace(open=opening, status=lambda: dict(
                registers=dict(ACT=1, STA=3, FLT=0), actuation_enabled=True, busy=False))
        return scope()

    monkeypatch.setattr(executor, "GripperClient", make_gripper)
    result = {}
    with pytest.raises(RuntimeError, match=ARMS[1]):
        executor.open_grippers(ARMS[:2], result, lambda: None)
    assert sorted(reads) == sorted(ARMS[:2])
    assert result["finger_commands"][ARMS[0]]["success"]
    assert not result["finger_commands"][ARMS[1]]["success"]


def test_inactive_gripper_prevents_opening_the_whole_group(monkeypatch):
    @contextmanager
    def make_gripper(arm):
        def status():
            active = arm == ARMS[0]
            return dict(registers=dict(ACT=int(active), STA=3 if active else 0, FLT=0),
                        actuation_enabled=True, busy=False)

        def opening(**_):
            pytest.fail(f"Unexpected opening command for {arm}")

        yield SimpleNamespace(status=status, open=opening)

    monkeypatch.setattr(executor, "GripperClient", make_gripper)
    result = dict(finger_commands={})
    with pytest.raises(RuntimeError, match=rf"No gripper commands sent.*{ARMS[1]}.*ACT=0, STA=0, FLT=0"):
        executor.open_grippers(ARMS[:2], result, lambda: None)
    assert not result["finger_commands"]
    assert result["gripper_readiness"][ARMS[0]]["ready"]
    assert not result["gripper_readiness"][ARMS[1]]["ready"]


@pytest.mark.parametrize(('approve_after', 'expected_wait'), [(1000., 1000.), (None, 1800.)])
def test_review_waits_for_the_configured_approval_window(monkeypatch, approve_after, expected_wait):
    clock = SimpleNamespace(elapsed_s=0.)
    withdrawn = []

    def advance_clock(_delay):
        clock.elapsed_s = min(clock.elapsed_s + 1000., 1800.)

    monkeypatch.setattr(executor, 'time', SimpleNamespace(monotonic=lambda: clock.elapsed_s, sleep=advance_clock))
    store = SimpleNamespace(submit=lambda *args: 'review',
                            claim=lambda _: approve_after is not None and clock.elapsed_s >= approve_after,
                            finish=lambda *args: 'done', withdraw=withdrawn.append)
    review = executor.approval(store, 'corners', {'stage': 'motion'}, {}, timeout_s=1800.)

    if approve_after is None:
        with pytest.raises(TimeoutError, match='expired before approval'), review:
            pytest.fail('An unapproved review must not dispatch')
        assert withdrawn == ['review']
    else:
        with review as identifier:
            assert identifier == 'review'
        assert not withdrawn
    assert clock.elapsed_s == expected_wait


def test_home_trust_is_task_specific_and_never_auto_approves_high(tmp_path):
    store = ReviewStore(tmp_path)
    store.area("new", True)
    store.settings(task="carton_supported_grasp", trust=100)
    meta = dict(task="return_to_home", stage="motion", risk="low", reason="Checked",
                summary="Home", arms=[ARMS[0]], components=["frozen"], speed_percent=START_PERCENT)
    low = store.submit("low", meta, {})
    assert not store.claim(low)
    store.settings(task="return_to_home", trust=50)
    assert store.claim(low)
    store.begin_component(low, "frozen")
    with pytest.raises(ValueError, match="already dispatched"):
        store.begin_component(low, "frozen")
    store.finish(low, True)
    high = store.submit("high", dict(meta, risk="high"), {})
    store.settings(task="return_to_home", trust=100)
    assert not store.claim(high)


def test_low_risk_return_home_open_can_use_task_trust(tmp_path):
    store = ReviewStore(tmp_path)
    store.settings(task="return_to_home", trust=50)
    meta = dict(task="return_to_home", stage="contact", risk="low", reason="Checked stable placement",
                summary="Open", arms=[ARMS[0]], components=["frozen"], speed_percent=START_PERCENT)
    ticket = store.submit("with capture", meta, {"image": {"original_sha256": "fixture"}})
    assert store.claim(ticket)


def test_changed_measured_start_blocks_before_dispatch():
    joint = executor.joint_names(ARMS[0])[0]
    client = SimpleNamespace(health=lambda: None, positions={joint: .02},
        records={ARMS[0]: dict(received_monotonic_s=executor.time.monotonic())}, names=ARMS[:1],
        protection_status=dict(paused=False, generation=1,
                               arms={ARMS[0]: dict(confirmed=True, generation=1)}))
    with pytest.raises(ValueError, match="differs from the reviewed phase"):
        executor.check_start(client, {joint: 0.}, ARMS[:1])


def test_rejected_coupled_peer_cancels_only_accepted_own_goal(monkeypatch):
    cancelled, headers = [], []

    def completed(value):
        future = Future()
        future.set_result(value)
        return future

    def endpoint(arm):
        def send(goal):
            headers.append((goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec))

            def cancel():
                cancelled.append(arm)
                return completed(SimpleNamespace(goals_canceling=[arm]))

            return completed(SimpleNamespace(accepted=arm == ARMS[0], cancel_goal_async=cancel))
        return SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send)

    monkeypatch.setattr(executor, "check_start", lambda *_: None)
    monkeypatch.setattr(executor, "build_goal", lambda _: SimpleNamespace(trajectory=SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)))))
    client = SimpleNamespace(activate=lambda _: None, wait=lambda fn, timeout: fn(),
        actions={arm: endpoint(arm) for arm in ARMS[:2]},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0)))
    evidence = {}
    with pytest.raises(RuntimeError, match=ARMS[1]):
        executor.follow_loaded(client, dict(start={}, trajectories=dict.fromkeys(ARMS[:2])), evidence)
    assert headers == [(2, 0), (2, 0)]
    assert cancelled == [ARMS[0]] and evidence["cancel_confirmed"] == [ARMS[0]]


def test_unloaded_timeout_cancels_only_the_current_group():
    cancelled = []

    def accepted(arm):
        def cancel():
            cancelled.append(arm)
            response = Future()
            response.set_result(SimpleNamespace(goals_canceling=[arm]))
            return response

        goal = Future()
        goal.set_result(SimpleNamespace(accepted=True, cancel_goal_async=cancel))
        return goal

    client = SimpleNamespace(pending={ARMS[0]: accepted(ARMS[0])})

    def follow(*_, **__):
        assert client.pending == {}
        client.pending[ARMS[1]] = accepted(ARMS[1])
        raise TimeoutError("Controller did not complete.")

    client.follow_group = follow
    segment = dict(executed=False)
    with pytest.raises(TimeoutError, match="Controller did not complete"):
        executor.follow_unloaded(client, dict(trajectories={ARMS[1]: {}}, duration_s=1.), segment)
    assert cancelled == [ARMS[1]]
    assert segment == dict(executed=False, cancel_confirmed=[ARMS[1]])


def test_partial_home_continuation_retains_exact_remaining_path_and_rejects_unconfirmed_prefix():
    from copy import deepcopy
    groups=[dict(phase='Return to Home',arms=[arm],start={'joint':float(i)},
        trajectories={arm:dict(joint_names=['joint'],points=[dict(positions=[float(i+1)])])})
        for i,arm in enumerate(('right_front','right_rear'))]
    current=dict(kind='home',groups=groups,start={'joint':0.},arms=['right_front','right_rear'])
    result=dict(success=False,plan_sha256='bound',phase='home',finger_commands={},segments=[
        dict(phase='Return to Home',arms=['right_front'],executed=True,final_positions={'joint':1.},
             completion_source='FollowJointTrajectory result; no standstill test')])
    suffix=executor.remaining_home(current,result,'bound')
    assert suffix['groups'][0] is groups[1]
    assert suffix['start']=={'joint':1.} and suffix['arms']==['right_rear']
    bad=deepcopy(result);bad['segments'][0]['executed']=False
    with pytest.raises(ValueError,match='completion evidence'):executor.remaining_home(current,bad,'bound')
    bad=deepcopy(result);bad['segments'][0]['final_positions']['joint']+=.01
    with pytest.raises(ValueError,match='completion evidence'):executor.remaining_home(current,bad,'bound')
    with pytest.raises(ValueError,match='matching partial'):executor.remaining_home(current,result,'changed')


def test_partial_home_preview_contains_only_remaining_groups_and_supported_object():
    group=dict(duration_s=51.,arms=['right_rear'])
    current=dict(kind='home',remaining_only=True,start={'joint':1.},groups=[group])
    plan=dict(start={'joint':0.},robot_description='cell',
        object_tracks=[dict(link='carton',pose='old')],objects=[dict(link='carton',support_pose='landed')])
    preview=executor.preview_for(plan,current,None)
    assert preview['groups']==[group] and preview['start']==current['start']
    assert preview['duration_s']==51. and preview['object_tracks'][0]['pose']=='landed'


def test_unloaded_return_home_skips_hydrogen_and_loaded_runs_in_parallel(tmp_path, monkeypatch):
    import threading
    import run_return_home as runner

    req_file = tmp_path / "req.json"
    req_file.write_text(json.dumps(dict(arms=[ARMS[0]], objects=[], scene_confirmed=True)))
    monkeypatch.setattr(runner, "observe", lambda out, live=False: (dict(model_signature="sig"), dict(
        area_released=True, pending=[], session_id="s", area_released_at=1.,
        settings=dict(speed_percent=START_PERCENT), protection=dict(known_collisions=[]))))
    monkeypatch.setattr(runner, "strategy", lambda *a, **k: pytest.fail("Hydrogen must be skipped when unloaded"))

    def fake_compile(cmd, log, timeout):
        planning = tmp_path / "out/planning"
        planning.mkdir(parents=True, exist_ok=True)
        (planning / "plan.json").write_text(json.dumps(dict(
            objects=[], home=[], kept_arms=[], live_blockers=[], advice=json.loads((tmp_path / "out/advice.json").read_text()))))
        return ""

    monkeypatch.setattr(runner, "offline_tool", lambda *a: list(a))
    monkeypatch.setattr(runner, "logged_command", fake_compile)
    out = tmp_path / "out"
    out.mkdir()
    args = SimpleNamespace(mode="live", request=req_file, advice=None, runs=tmp_path, live_config=None)
    result = runner.run(args, runner.Progress(out))
    assert result["strategy_source"] == "local_unloaded"

    # Known recorded in-place carton return also skips Hydrogen and uses the fixed local route order.
    out_carton = tmp_path / "out_carton"
    out_carton.mkdir()
    req_carton = tmp_path / "req_carton.json"
    req_carton.write_text(json.dumps(dict(
        arms=["right_front", "right_rear"],
        objects=[dict(source="carton", run_id="1" * 32, arms=["right_front", "right_rear"], action="place", release="drop")],
        scene_confirmed=True,
    )))
    monkeypatch.setattr(runner, "last_carton", lambda _runs: dict(id="2" * 32))

    def fake_compile_carton(cmd, log, timeout):
        planning = out_carton / "planning"
        planning.mkdir(parents=True, exist_ok=True)
        advice_doc = json.loads((out_carton / "advice.json").read_text())
        assert advice_doc["home_routes"] == ["upright_then_base", "direct", "rrt_connect"]
        (planning / "plan.json").write_text(json.dumps(dict(
            objects=[], home=[], kept_arms=[], live_blockers=[], advice=advice_doc)))
        return ""

    monkeypatch.setattr(runner, "logged_command", fake_compile_carton)
    result_carton = runner.run(
        SimpleNamespace(mode="live", request=req_carton, advice=None, runs=tmp_path, live_config=None),
        runner.Progress(out_carton),
    )
    assert result_carton["strategy_source"] == "local_recorded_carton"
    assert json.loads((out_carton / "request.json").read_text())["objects"][0]["run_id"] == "2" * 32

    # Loaded run: observe, strategy, and OAK4 warmup overlap concurrently, and camera stops on pre-execute error.
    out2 = tmp_path / "out2"
    out2.mkdir()
    req2 = tmp_path / "req2.json"
    req2.write_text(json.dumps(dict(arms=[ARMS[0]], objects=[object_request([ARMS[0]])], scene_confirmed=True)))
    barrier = threading.Barrier(3, timeout=2.)
    cam = SimpleNamespace(stopped=False)
    cam.stop = lambda: setattr(cam, "stopped", True)

    def par_observe(*a, **k):
        barrier.wait()
        return dict(model_signature="sig"), dict(
            area_released=True, pending=[], session_id="s", area_released_at=1.,
            settings=dict(speed_percent=START_PERCENT), protection=dict(known_collisions=[]))

    def par_strategy(*a, **k):
        barrier.wait()
        return dict(home_routes=list(ROUTES), placement_routes=list(PLACEMENT_ROUTES),
                    reason="Parallel", assumptions=[], source="local")

    def par_cam(*a, **k):
        barrier.wait()
        return cam

    monkeypatch.setattr(runner, "observe", par_observe)
    monkeypatch.setattr(runner, "strategy", par_strategy)
    monkeypatch.setattr(runner, "_start_oak4", par_cam)

    def fake_compile2(cmd, log, timeout):
        planning = out2 / "planning"
        planning.mkdir(parents=True, exist_ok=True)
        (planning / "plan.json").write_text(json.dumps(dict(
            objects=[dict(loaded=[], retreat=[], name="Box")], home=[], kept_arms=[], live_blockers=["stop"],
            advice=json.loads((out2 / "advice.json").read_text()))))
        return ""

    monkeypatch.setattr(runner, "logged_command", fake_compile2)
    with pytest.raises(ValueError, match="stop"):
        runner.run(SimpleNamespace(mode="live", request=req2, advice=None, runs=tmp_path, live_config=tmp_path / "live.json"),
                   runner.Progress(out2))
    assert cam.stopped is True


def test_remote_phase_reads_stdout_json_without_fallback_cat(tmp_path, monkeypatch):
    from unittest.mock import MagicMock
    import run_return_home as runner

    plan = tmp_path / "plan.json"
    plan.write_text("{}")
    for p in ("execute_return_home.py", "return_home_model.py", "lightweight_hardware_model.py"):
        pass
    monkeypatch.setattr(runner, "sha", lambda _p: "a" * 64)
    monkeypatch.setattr(runner, "n100", lambda *a: ["ssh-cmd"])
    process = MagicMock()
    process.__enter__.return_value = process
    process.stdout = ['WAITING_FOR_MOTION_REVIEW rev1\n',
                      'PHASE_RESULT_JSON {"success": true, "phase": "home"}\n']
    process.wait.return_value = 0
    monkeypatch.setattr(runner.subprocess, "Popen", lambda *a, **k: process)
    monkeypatch.setattr(runner, "logged_command", lambda *a, **k: (_ for _ in ()).throw(AssertionError("no fallback cat")))

    events = list(runner.remote_phase(
        "remote/dir", 0, "b" * 64, dict(session_id="s", area_released_at=1.), tmp_path, "home", None))
    assert events == [("waiting", "rev1"), ("complete", {"success": True, "phase": "home"})]
    assert json.loads((tmp_path / "phase-0.json").read_text()) == {"success": True, "phase": "home"}


def test_return_home_photo_uses_prescaled_display_jpeg_and_verifies_native_header(tmp_path):
    from io import StringIO
    from PIL import Image
    import run_return_home as rh_runner

    raw_png = tmp_path / "standard.png"
    Image.new("RGB", (64, 48), (120, 80, 40)).save(raw_png)
    meta = tmp_path / "metadata.json"
    meta.write_text(json.dumps(dict(
        success=True,
        device_id="1479883285",
        camera_ip="192.168.8.238",
        started_at="2026-12-02T01:00:00+00:00",
        finished_at="2026-12-02T01:00:01+00:00",
        standard=dict(path="standard.png", width=64, height=48),
    )))

    # Loaded capture uses _return_home_photo with standard.png + metadata.json directly.
    packet = executor._return_home_photo(raw_png, meta, 0.0, 2e9)
    assert packet["original_sha256"] == sha256(raw_png.read_bytes()).hexdigest()
    assert packet["mime_type"] == "image/jpeg"


def test_serve_phases_runs_multiple_phases_with_single_problem_and_store(tmp_path, monkeypatch, capsys):
    from io import StringIO

    plan_path = tmp_path / "plan.json"
    plan_data = dict(kind="return_to_home", version=1, live_blockers=[], model_signature="sig", model_identity="mid")
    plan_path.write_text(json.dumps(plan_data))
    plan_sha = sha256(plan_path.read_bytes()).hexdigest()

    store = SimpleNamespace(tag="shared_store")
    problem = SimpleNamespace(signature="sig")
    seen = []
    monkeypatch.setattr(executor, "_load_validated_plan", lambda _a: (plan_data, [dict(kind="open"), dict(kind="home")]))
    monkeypatch.setattr(executor, "ReviewStore", lambda: store)
    monkeypatch.setattr(executor, "_validated_problem", lambda _p, _pl: problem)
    monkeypatch.setattr(executor, "motion_context", lambda: __import__("contextlib").nullcontext())

    def fake_run_phase(pargs, *, plan=None, workflow=None, store=None, problem=None):
        seen.append((pargs.index, pargs.photo, plan is plan_data, store.tag, problem.signature))
        return dict(success=True, phase=workflow[pargs.index]["kind"])

    monkeypatch.setattr(executor, "run_phase", fake_run_phase)
    stdin = StringIO(
        json.dumps(dict(index=0, photo=str(tmp_path / "p.png"), metadata=str(tmp_path / "m.json"))) + "\n"
        + json.dumps(dict(index=1)) + "\n"
        + '{"action":"quit"}\n'
    )
    args = SimpleNamespace(plan=plan_path, sha256=plan_sha, session="s", area_at=1.0)
    assert executor.serve_phases(args, stdin=stdin) == 0
    out_lines = capsys.readouterr().out.splitlines()
    assert out_lines == ["WORKER_READY", "PHASE_DONE 0 0", "PHASE_DONE 1 0"]
    assert seen == [
        (0, tmp_path / "p.png", True, "shared_store", "sig"),
        (1, None, True, "shared_store", "sig"),
    ]


@pytest.mark.parametrize(("where", "first_plate", "gap"), [
    ("gap", "left_table_plate", .0196),
    ("left", "left_table_plate", .0196),
    ("right", "right_table_plate", .02),
    ("marker", "right_charuco_plate", .017),
])
def test_recorded_carton_checks_current_support_geometry(monkeypatch, where, first_plate, gap):
    import prepare_return_home as compiler
    import prepare_carton_weigh

    left, right = np.eye(4), np.eye(4)
    left[:3, 3] = [-.12, 0., .0004]
    right[0, 3] = .12
    half_size = np.array([.1, .2])
    surfaces = [
        ("left_table_plate", left, half_size, 0.),
        ("right_table_plate", right, half_size, 0.),
    ]
    if where == "marker":
        marker = right.copy()
        marker[2, 3] = .003
        surfaces.append(("right_charuco_plate", marker, np.array([.04, .04]), .003))
    monkeypatch.setattr(compiler, "support_boxes", lambda _: surfaces)
    monkeypatch.setattr(prepare_carton_weigh, "support_boxes", lambda _: surfaces)
    bounds = dict(lo=[-.13, -.08, 0.], hi=[.13, .08, .1])
    shape = dict(vertices=compiler.corners(bounds), triangles=[
        [a, b, c] for face in compiler.BOX_FACES
        for a, b, c in ((face[0], face[1], face[2]), (face[0], face[2], face[3]))
    ])
    held, seated = np.eye(4), np.eye(4)
    if where != "gap":
        held[0, 3] = seated[0, 3] = -.16 if where == "left" else .16
    held[2, 3] = .02
    obj = dict(name="Avocado carton", arms=list(compiler.CARTON_ARMS), table="right",
               release="drop", original_lift_end=True, lift_supports=["archived_contact"],
               lift_height_m=.02, lift_pose_tolerance_m=.001, pose=held, support=seated,
               carton_scene=dict(shapes=[shape]), boxes=[bounds],
               qualification=dict(recorded_vertical_drop=True, recorded_table_area=True,
                                  allow_table_gap=True,
                                  lift_support_links=["left_table_plate", "right_table_plate"],
                                  max_release_gap_m=.03, position_error_m=.005, landing_xy_error_m=.005))
    problem = SimpleNamespace(original_description="")
    release, _, measured_gap, _ = compiler.support_check(problem, obj)
    np.testing.assert_allclose(release, held)
    assert measured_gap == pytest.approx(gap)
    assert obj["recorded_drop"]["link"] == first_plate
    obj["support"] = seated
    if where == "gap":
        obj["qualification"]["allow_table_gap"] = False
        with pytest.raises(ValueError, match="approved table"):
            compiler.support_check(problem, obj)
        obj["qualification"]["allow_table_gap"] = True
    held[2, 3] += .01
    with pytest.raises(ValueError, match="approved table"):
        compiler.support_check(problem, obj)


def test_recorded_carton_reads_placement_limits_from_asset_properties(tmp_path, monkeypatch):
    import prepare_return_home as compiler

    properties = compiler.load_carton_properties(compiler.CARTON_PROPERTIES.read_bytes())
    properties["placement"].update(max_drop_m=.012, allowed_areas=["right_table"])
    path = tmp_path / "properties.json"
    monkeypatch.setattr(compiler, "CARTON_PROPERTIES", path)
    monkeypatch.setattr(compiler, "HELD_DIR", tmp_path)
    boxes = [dict(lo=[0., 0., 0.], hi=[.1, .1, .1])]
    qualification = properties["return_to_home"]
    qualification["geometry_sha256"] = sha256(json.dumps(boxes, sort_keys=True).encode()).hexdigest()
    path.write_text(json.dumps(properties))
    obj = dict(profile="avocado-carton", boxes=boxes, evidence_run="1" * 32,
               action="place", release="drop", commissioning=False, arms=qualification["arms"])
    (tmp_path / f"avocado-carton-{obj['evidence_run']}.json").write_text("{}")
    loaded = compiler.load_profile(obj, SimpleNamespace(signature=qualification["model_signature"]))
    assert loaded["max_release_gap_m"] == .012
    assert loaded["lift_support_links"] == ["right_table_plate"]
    assert loaded["allow_table_gap"] is False
    assert loaded["sha256"] == sha256(path.read_bytes()).hexdigest()


def test_consolidated_sequence_runs_on_n100_with_single_photo(tmp_path, monkeypatch):
    import run_return_home as runner

    plan = dict(objects=[dict(loaded=[], retreat=[{}])], home=[], kept_arms=[])
    path = tmp_path / "plan.json"
    path.write_text(json.dumps(plan))
    camera = SimpleNamespace(stopped=False)
    camera.stop = lambda: setattr(camera, "stopped", True)
    captures = []
    cmds = []

    def capture(out, name, cam):
        captures.append(name)
        return Path(name), Path("metadata.json")

    class FakeProc:
        stdout = [
            'WAITING_FOR_RETURN_TO_HOME rev1\n',
            'PHASE_RESULT_JSON {"success": true}\n',
            'PHASE_RESULT_JSON {"success": true}\n',
        ]
        def __enter__(self): return self
        def __exit__(self, *_): pass
        def wait(self): return 0

    monkeypatch.setattr(runner, "logged_command", lambda *args, **kwargs: None)
    monkeypatch.setattr(runner, "n100", lambda *args: cmds.append(args) or ["ssh"])
    monkeypatch.setattr(runner, "upload", lambda *args: None)
    monkeypatch.setattr(runner, "capture_oak", capture)
    monkeypatch.setattr(runner, "_prepare_display_jpeg", lambda image: image)
    monkeypatch.setattr(runner.subprocess, "Popen", lambda *a, **kw: FakeProc())
    monkeypatch.setattr(runner, "write", lambda *args: None)
    result = runner.execute(plan, path, tmp_path, {"session_id": "s"}, None,
                            runner.Progress(tmp_path), {}, camera=camera)
    assert captures == ["phase-0"]
    assert "--all-phases" in cmds[-1][0]
    assert camera.stopped and result["remote_run"].endswith(tmp_path.name)


def test_fall_sweep_contains_the_tilted_carton_at_every_height(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation
    import prepare_return_home as compiler

    description = '<robot name="test"><link name="world"/></robot>'
    (tmp_path / "moveit").mkdir()
    (tmp_path / "moveit/robot.srdf").write_text('<robot name="test"/>')
    problem = SimpleNamespace(description=description, original_description=description, directory=tmp_path)
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("xy", [2., -1.], degrees=True).as_matrix()
    bounds = dict(lo=[-.2, -.17, 0.], hi=[.2, .17, .18])
    obj = dict(link="carton", pose=pose, boxes=[bounds])
    monkeypatch.setattr(compiler, "CollisionModel", lambda xml, _: SimpleNamespace(xml=xml, bounds={}))
    gap, drift = .02, .005
    model = compiler.scene_model(problem, [obj], [], tmp_path,
                                 inflate={"carton": drift}, upward_sweep={"carton": gap})
    box = ET.fromstring(model.xml).find("link[@name='carton_body']/collision")
    centre = np.fromstring(box.find("origin").get("xyz"), sep=" ")
    size = np.fromstring(box.find("geometry/box").get("size"), sep=" ")
    pad = np.array([drift, drift, 0.])
    corners = compiler.corners(dict(lo=np.asarray(bounds["lo"]) - pad, hi=np.asarray(bounds["hi"]) + pad))
    for fraction in (0., .3, 1.):
        translated = corners + pose[2, :3] * gap * fraction
        assert np.all(np.abs(translated - centre) <= size / 2 + 1e-12)
