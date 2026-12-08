"""Static preview video metadata and HTTP byte-range serving for the Program Library."""
import http.client
import importlib.util
from io import BytesIO
import json
from pathlib import Path
from threading import Thread
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("skill_library_server_media", REPO / "scripts/skill_library_server.py")
library = importlib.util.module_from_spec(spec)
spec.loader.exec_module(library)


def test_catalog_programs_have_valid_preview_media(tmp_path, monkeypatch):
    preview_file = tmp_path / 'wood-frame.html'
    preview_file.write_text('<title>Wood frame</title>')
    monkeypatch.setitem(library.MODEL_PREVIEWS, library.WOOD_PREVIEW, preview_file)
    monkeypatch.setattr(library, 'checked_wood_plan', lambda: (b'{}', {'duration_s': 49.09}))
    runs = library.Runs(tmp_path)
    programs = runs.catalog()["programs"]
    assert len(programs) == 11
    corners = next(p for p in programs if p["id"] == library.CORNER_PROGRAM)
    synchronized = next(p for p in programs if p["id"] == library.SYNC_PROGRAM)
    probe = next(p for p in programs if p["id"] == library.PROBE_PROGRAM)
    wood = next(p for p in programs if p["id"] == library.WOOD_PROGRAM)
    assert wood['model_preview'] == library.WOOD_PREVIEW
    assert wood['model_plan'] == library.WOOD_PLAN_URL
    assert not wood['live_available'] and not wood['demo_available']
    with pytest.raises(ValueError, match='execution mode'):
        runs.start(wood['id'], 'live')
    assert corners["kind"] == "carton_corner_contact"
    assert not corners["live_available"] and corners["live_blocker"]
    assert synchronized["kind"] == "carton_sync_grasp"
    assert not synchronized["live_available"]
    assert probe["kind"] == "directional_probe"
    assert not probe["live_available"] and probe["live_blocker"]
    assert probe["defaults"]["force_threshold_n"] == 4.
    assert synchronized["pilot_standoffs_mm"] == (100, 65, 30, 20, 10, 0)
    assert synchronized["pilot_near_grasp_standoffs_mm"] == (20, 10, 0)
    for program in programs:
        if program in (corners, synchronized, probe, wood):
            continue
        preview = program.get("preview")
        assert preview and preview.get("video") and preview.get("poster"), program["id"]
        assert preview["video"] in library.STATIC
        assert preview["poster"] in library.STATIC
        assert library.STATIC[preview["video"]][0].is_file()
        assert library.STATIC[preview["poster"]][0].is_file()

    carton = next(p for p in programs if p["id"] == library.PROGRAM_ID)
    assert carton["preview"]["video"] == "/assets/carton-grasp.mp4"

    live_cfg = tmp_path / "live.json"
    live_cfg.write_text(json.dumps({"air_demo_after_grasp": True}), encoding="utf-8")
    runs_air = library.Runs(tmp_path, live_config=live_cfg)
    carton_air = next(p for p in runs_air.catalog()["programs"] if p["id"] == library.PROGRAM_ID)
    assert carton_air["preview"]["video"] == "/assets/carton-air-trial.mp4"
    assert carton_air["preview"]["poster"] == "/assets/carton-air-trial-poster.jpg"


def test_corner_library_requires_live_confirmation_and_routes_to_its_runner(tmp_path, monkeypatch):
    options = dict(held_carton_confirmed=True, left_grippers_empty=True)
    with pytest.raises(ValueError, match="N100-enabled"):
        library.Runs(tmp_path).start(library.CORNER_PROGRAM, "plan", options)
    runs = library.Runs(tmp_path, live_config=tmp_path / "live.json")
    with pytest.raises(ValueError, match="Close the empty left-rear gripper"):
        runs.start(library.CORNER_PROGRAM, "live", options)

    popen = Mock(return_value=Mock(pid=123))
    monkeypatch.setattr(library.subprocess, "Popen", popen)
    monkeypatch.setattr(library, "Thread", Mock())
    monkeypatch.setattr(library, "process_stamp", lambda _: "process")
    repeat_options = dict(options, held_drawing_run="1" * 32, worker_gripper_closed=True)
    run = runs.start(library.CORNER_PROGRAM, "live", repeat_options)
    command = popen.call_args.args[0]
    assert command[1] == str(REPO / "tools/run_carton_corners.py")
    assert command[command.index("--mode") + 1] == "live"
    assert "--live-config" not in command
    assert run["program"] == library.CORNER_PROGRAM
    assert library.read_json(Path(command[command.index("--request") + 1])) == repeat_options


@pytest.mark.parametrize("mode", ("demo", "mock", "video"))
def test_synchronization_runner_uses_archive(tmp_path, monkeypatch, mode):
    import run_carton_sync_grasp as synchronization

    archive = tmp_path / "archive"
    proof = archive / "hardware_0p1/proof.json"
    monkeypatch.setattr(synchronization, "REFERENCE", archive)
    runs = library.Runs(tmp_path / "runs", live_config=tmp_path / "n100.json")
    with pytest.raises(ValueError, match="open and empty"):
        runs.start(library.SYNC_PROGRAM, "live")
    with pytest.raises(ValueError, match="archived held-carton reference"):
        runs.start(library.SYNC_PROGRAM, mode)
    proof.parent.mkdir(parents=True)
    proof.write_text("{}", encoding="utf-8")
    assert synchronization.catalog()[f"{mode}_available"]

    popen = Mock(return_value=Mock(pid=123))
    monkeypatch.setattr(library.subprocess, "Popen", popen)
    monkeypatch.setattr(library, "Thread", Mock())
    monkeypatch.setattr(library, "process_stamp", lambda _: "process")
    run = runs.start(library.SYNC_PROGRAM, mode)
    command = popen.call_args.args[0]
    assert command[1] == str(REPO / "tools/run_carton_sync_grasp.py")
    assert command[command.index("--mode") + 1] == mode
    assert "--live-config" not in command and "--request" not in command
    assert run["program"] == library.SYNC_PROGRAM


@pytest.mark.parametrize("mode", ("plan", "live"))
@pytest.mark.parametrize("distance", (65, 30))
def test_synchronization_pilot_uses_confirmations_only_for_live_motion(tmp_path, monkeypatch, mode, distance):
    import run_carton_sync_grasp as synchronization

    archive = tmp_path / "archive"
    proof = archive / "hardware_0p1/proof.json"
    proof.parent.mkdir(parents=True)
    proof.write_text("{}")
    monkeypatch.setattr(synchronization, "REFERENCE", archive)
    options = dict(held_carton_confirmed=True, left_grippers_empty=True, held_drawing_run="2" * 32)
    runs = library.Runs(tmp_path / "runs", live_config=tmp_path / "n100.json")
    if mode == "live":
        with pytest.raises(ValueError, match="open and empty"):
            runs.start(library.SYNC_PROGRAM, mode, options)
        with pytest.raises(ValueError, match="current carton grip"):
            runs.start(library.SYNC_PROGRAM, mode, dict(options, left_rear_open=True, held_carton_confirmed=False))
    with pytest.raises(ValueError, match="N100-enabled"):
        library.Runs(tmp_path / "offline").start(
            library.SYNC_PROGRAM, mode, dict(options, left_rear_open=True))

    popen = Mock(return_value=Mock(pid=123))
    monkeypatch.setattr(library.subprocess, "Popen", popen)
    monkeypatch.setattr(library, "Thread", Mock())
    monkeypatch.setattr(library, "process_stamp", lambda _: "process")
    request = (dict(options, left_rear_open=True, pilot_standoff_mm=distance) if mode == "live"
               else {"pilot_standoff_mm": distance})
    runs.start(library.SYNC_PROGRAM, mode, request)
    command = popen.call_args.args[0]
    assert command[1] == str(REPO / "tools/run_carton_sync_grasp.py")
    assert command[command.index("--mode") + 1] == mode
    assert "--live-config" not in command
    assert library.read_json(Path(command[command.index("--request") + 1])) == request


@pytest.mark.parametrize("value", [-1, 29, 66, 30.0, "30", True, None])
def test_synchronization_pilot_requires_a_supported_standoff(value):
    from run_carton_sync_grasp import validate_pilot_request

    with pytest.raises(ValueError, match=r"Choose .* for the contact-free pilot"):
        validate_pilot_request({"pilot_standoff_mm": value}, mode="plan")


@pytest.mark.parametrize(("distance", "raise_carton"), [(65, True), (30, "true"), (30, 1)])
def test_synchronization_pilot_requires_an_explicit_raise_at_30_mm(distance, raise_carton):
    from run_carton_sync_grasp import validate_pilot_request

    with pytest.raises(ValueError, match="carton raise requires the 30 mm pilot"):
        validate_pilot_request({"pilot_standoff_mm": distance, "raise_carton": raise_carton}, mode="plan")


def test_moving_carton_grasp_requires_zero_standoff():
    from run_carton_sync_grasp import validate_pilot_request

    validate_pilot_request({"pilot_standoff_mm": 0, "close_on_return": True}, mode="plan")
    with pytest.raises(ValueError, match="open grasp position"):
        validate_pilot_request({"pilot_standoff_mm": 10, "close_on_return": True}, mode="plan")


def test_full_moving_carton_grasp_accepts_reviewed_stationary_opening():
    from carton_sync_standoff import FULL_GRASP_STAGES, full_grasp_gap
    from run_carton_sync_grasp import validate_pilot_request

    request = dict(pilot_standoff_mm=30, full_grasp=True, reopen_left_first=True,
                   held_carton_confirmed=True, left_grippers_empty=False, left_rear_open=False)
    validate_pilot_request(request, mode="live")
    with pytest.raises(ValueError, match="30 mm stand-off"):
        validate_pilot_request(dict(request, pilot_standoff_mm=0), mode="live")
    with pytest.raises(ValueError, match="starting grip"):
        validate_pilot_request(dict(request, left_grippers_empty=True), mode="live")
    approach = FULL_GRASP_STAGES[2:5]
    assert [full_grasp_gap(stage[1])[0] for stage in approach] == pytest.approx([.03, .02, .01])
    assert full_grasp_gap(approach[-1][2]) == (0., 0.)
    phase, begin, end = FULL_GRASP_STAGES[-2]
    assert phase == "hold_while_moving"
    assert end - begin == 1.


def test_full_carton_grasp_at_50_percent_keeps_the_midpoint_and_gripper_lead():
    from carton_sync_standoff import CARTON_CONTACT_DELAY_S, FULL_GRASP_STAGES, full_grasp_gap, full_grasp_stages
    from carton_sync_tracking import pilot_command_limits

    stages = full_grasp_stages(50.)
    assert stages[2][1] < FULL_GRASP_STAGES[2][1]
    _, begin, end = stages[5]
    assert end == FULL_GRASP_STAGES[5][2] == 1.5
    assert full_grasp_gap(begin, stages) == (0., 0.)
    assert (end - begin) * (31.12 / 1.5) > CARTON_CONTACT_DELAY_S
    limits = pilot_command_limits(.15, .125, full_grasp=True)
    assert limits['max_joint_velocity'] == .15
    assert limits['max_linear_velocity'] == pytest.approx(.045)
    assert pilot_command_limits(.15, .125)['max_joint_velocity'] == .1


def test_moving_carton_grasp_sends_one_command_in_the_reviewed_phase(monkeypatch):
    import numpy as np
    import execute_carton_sync_pilot as pilot

    action = Mock()
    monkeypatch.setattr(pilot, "ActionClient", Mock(return_value=action))
    result = {}
    closure = pilot.MovingClosure(Mock(), dict(phase_s=3., end_s=4., force_raw=0, speed_raw=16), result)
    closure.advance(2.9)
    closure.advance(4.)
    action.send_goal_async.assert_not_called()
    closure.advance(3.1)
    closure.advance(3.5, np.eye(4))
    action.send_goal_async.assert_called_once()
    goal = action.send_goal_async.call_args.args[0]
    assert (goal.operation, goal.force_raw, goal.speed_raw) == (pilot.CLOSE, 0, 16)
    assert result["command_phase_s"] == 3.1
    handle = action.send_goal_async.return_value.result.return_value
    accepted = action.send_goal_async.return_value
    accepted.add_done_callback.call_args.args[0](accepted)
    handle.get_result_async.assert_called_once()
    handle.get_result_async.return_value.result.return_value = SimpleNamespace(status=4, result=SimpleNamespace(
        success=True, message="Contact", contact_detected=True, position_raw=222, status_json="{}"))
    result["first_contact_report_phase_s"] = 3.6
    pose = np.eye(4)
    pose[:3, :3] = pilot.Rotation.from_rotvec([0., 0., .02]).as_matrix()
    closure.advance(3.7, pose)
    closure.finish(np.float64(4.))
    handle.get_result_async.assert_called_once()
    assert json.loads(json.dumps(result))["contact_reported_before_arm_hold"] is True
    assert result["holder_estimated_carton_speed_at_contact_rad_s"] == pytest.approx(.1)


def test_synchronization_preview_displays_the_open_grasp_position(monkeypatch):
    import numpy as np
    import export_carton_sync_preview as preview

    arms = (preview.LEFT, *preview.RIGHT)
    frame = np.eye(4)
    link_frames = {f"{arm}_tool0": frame for arm in arms}
    for part in ("base", "left_finger_tip", "right_finger_tip"):
        link_frames[f"{preview.LEFT}_robotiq_85_{part}_link"] = frame
    model = SimpleNamespace(names=arms, radii={arm: [0.1] for arm in arms},
                            geometry=SimpleNamespace(fk=SimpleNamespace(frames=lambda _: link_frames)),
                            planning_world=lambda _: ({arm: [[0, 0, 0]] for arm in arms}, None))
    monkeypatch.setattr(preview, "_model", lambda _: model)
    monkeypatch.setattr(preview, "_table_boxes", lambda *_: [])
    point = dict(positions=[0.], velocities=[0.], accelerations=[0.], finger_positions={},
                 carton_pose=frame, left_grip_world_m=[0., 0., 0.],
                 holder_grip_world_m={arm: [0., 0., 0.] for arm in preview.RIGHT})
    replay = preview.model_replay(dict(
        joint_names=["joint"], carton_dimensions_m=[0.4, 0.3, 0.2], grip_feature_carton_m=[0., 0., 0.],
        stages=[dict(id="enter_standoff", start_s=0.), dict(id="track_at_0_mm", start_s=1.)],
        points=[dict(point, time_s=0., phase_rad=0., gap_m=None), dict(point, time_s=1., phase_rad=1., gap_m=0.)],
    ), "fixture")
    assert replay["initial_gap_m"] == 0.
    assert replay["stages"][0]["label"] == "Enter the open grasp position"
    assert replay["schedule"][-1][-1] == 0.


@pytest.mark.parametrize(("requested_standoff", "raise_carton"),
                         [(None, False), (65, False), (30, False), (30, True), (20, False), (10, False), (0, False)])
@pytest.mark.parametrize(("mode", "confirmations", "expected_confirmations"), (
    ("plan", {}, dict(held_carton=False, left_grippers_empty=False, left_rear_open=False)),
    ("plan", dict(held_carton_confirmed=True),
     dict(held_carton=True, left_grippers_empty=False, left_rear_open=False)),
    ("live", dict(held_carton_confirmed=True, left_grippers_empty=True, left_rear_open=True),
     dict(held_carton=True, left_grippers_empty=True, left_rear_open=True)),
))
def test_synchronization_pilot_binds_the_start_settings_and_review(
        tmp_path, monkeypatch, mode, confirmations, expected_confirmations, requested_standoff, raise_carton):
    import run_carton_sync_grasp as synchronization
    import stage_carton_drawing_continuation
    import stage_carton_sync_pilot

    source, repeat = tmp_path / ("1" * 32), tmp_path / ("2" * 32)
    photo, metadata = tmp_path / "oak.jpg", tmp_path / "oak.json"
    photo.write_bytes(b"fixture image")
    metadata.write_text("{}")
    monkeypatch.setattr(synchronization, "held_drawing_reference", lambda _: (repeat, source, {}))
    arms = {arm: {"samples": [{"actual_q": [0.] * 6}]}
            for arm in ("left_front", "left_rear", "right_front", "right_rear")}
    speed_percent = 27.5
    distance = 100 if requested_standoff is None else requested_standoff
    lift_mm = 40 if raise_carton else 0
    amplitude = 10 if raise_carton or distance in (20, 10, 0) else 5
    status = {"settings": {"speed_percent": speed_percent}}
    observe = Mock(return_value=({"commands_sent": [], "model_identity": "fixture", "arms": arms}, status))
    monkeypatch.setattr(synchronization, "observe", observe)
    monkeypatch.setattr(stage_carton_drawing_continuation, "capture_review_photo",
                        lambda *_: dict(photo=photo, metadata=metadata, display=None))
    stage = Mock(return_value={"phase": "fixture"})
    monkeypatch.setattr(stage_carton_sync_pilot, "stage_and_run", stage)
    monkeypatch.setattr(synchronization, "offline_tool", lambda *args: list(args))

    def simulate(command, *_):
        tool = command[0]
        destination = Path(command[command.index("--output") + 1])
        if tool == "plan_carton_sync_grasp.py":
            assert Path(command[command.index("--repeat-from") + 1]) == repeat
            assert command[command.index("--speed-percent") + 1] == speed_percent
            assert command[command.index("--pilot-standoff-mm") + 1] == distance
            assert ("--raise-carton" in command) is raise_carton
            assert "--previous-presentation" not in command
            snapshot = Path(command[command.index("--snapshot-file") + 1])
            destination.mkdir()
            synchronization.write(destination / "proof.json", dict(
                success=True, executable=False, robot_commands_sent=False, profile="pilot",
                approach_offsets_m=[distance / 1000], controller_sha256="controller", speed_percent=speed_percent,
                pilot_carton_raise_mm=lift_mm, rotation_amplitudes_deg=[amplitude, amplitude],
                bound_held_run={"snapshot_sha256": synchronization.sha(snapshot)}))
        elif tool == "run_carton_sync_mock.py":
            assert mode == "live" and "--cartesian-holders" in command
            synchronization.write(destination, {"success": True})
        else:
            assert tool == "export_carton_sync_preview.py"
            destination.write_text("<html></html>")

    monkeypatch.setattr(synchronization, "logged_command", simulate)
    result = dict(artifacts={})
    request = dict(confirmations, held_drawing_run=repeat.name)
    if requested_standoff is not None:
        request["pilot_standoff_mm"] = requested_standoff
    if raise_carton:
        request["raise_carton"] = True
    message = synchronization.run(mode, synchronization.Progress(tmp_path), result, request=request)
    assert observe.call_args.kwargs["task"] == "carton_sync_pilot"
    review = library.read_json(tmp_path / result["artifacts"]["sync_review"])
    assert f"{distance} mm" in message
    assert result["starting_standoff_mm"] == review["pilot_standoff_mm"] == distance
    assert result["pilot_carton_raise_mm"] == review["pilot_carton_raise_mm"] == lift_mm
    assert review["profile"] == f"{distance}_mm_contact_free" + ("_raised" if raise_carton else "")
    assert review["operator_confirmed"] == expected_confirmations
    assert not review["executable"] and not review["robot_commands_sent"] and not review["motion_review_submitted"]
    assert review["photo_sha256"] == synchronization.sha(tmp_path / result["artifacts"]["sync_photo"])
    assert review["snapshot_sha256"] == review["bound_held_run"]["snapshot_sha256"]
    if mode == "live":
        assert stage.call_args.args[3] == status
    else:
        stage.assert_not_called()


def test_synchronization_pilot_uses_a_qualified_previous_presentation(tmp_path):
    import run_carton_sync_grasp as synchronization

    source = tmp_path / ('1' * 32)
    good, wrong_carton, failed = (tmp_path / (digit * 32) for digit in ('2', '3', '4'))
    for directory, bound, success in ((good, source, True), (wrong_carton, wrong_carton, True),
                                      (failed, source, False)):
        (directory / 'sync').mkdir(parents=True)
        synchronization.write(directory / 'run.json', dict(program=library.SYNC_PROGRAM, mode='live'))
        synchronization.write(directory / 'sync/proof.json', dict(
            profile='pilot', success=success, bound_held_run=dict(run_id=bound.name)))
    assert synchronization.recent_pilot_presentation(tmp_path, source) == good


@pytest.mark.parametrize(("mode", "offset"), (("demo", 0.03), ("video", 0.1)))
def test_synchronization_previews_plan_the_intended_profile(tmp_path, monkeypatch, mode, offset):
    import run_carton_sync_grasp as synchronization

    def simulate(command, _log, _timeout):
        tool, *args = command
        target = args[args.index("--output") + 1]
        if tool == "plan_carton_sync_grasp.py":
            assert ("--profile" in args) == (mode == "video")
            if mode == "video":
                assert args[args.index("--profile") + 1] == "video"
            target.mkdir()
            proof = dict(success=True, executable=False, robot_commands_sent=False, approach_offsets_m=[offset, 0.])
            (target / "proof.json").write_text(json.dumps(proof), encoding="utf-8")
        elif tool == "export_carton_sync_preview.py":
            target.write_text("<title>Synchronization</title>", encoding="utf-8")
        else:
            pytest.fail(f"Unexpected tool {tool}")

    monkeypatch.setattr(synchronization, "offline_tool", lambda *args: list(args))
    monkeypatch.setattr(synchronization, "logged_command", simulate)
    result = {"artifacts": {}}
    synchronization.run(mode, synchronization.Progress(tmp_path), result)
    assert result["sync_qualified"] is True
    assert result["starting_standoff_mm"] == offset * 1000
    assert result["artifacts"] == dict(sync_proof="sync/proof.json", sync_preview="sync/viewer.html")


def test_failed_mock_keeps_verified_plan_preview(tmp_path, monkeypatch):
    import run_carton_sync_grasp as synchronization

    def simulate(command, _log, _timeout):
        tool, *args = command
        target = args[args.index("--output") + 1]
        if tool == "plan_carton_sync_grasp.py":
            assert "--profile" not in args
            target.mkdir()
            proof = dict(success=True, executable=False, robot_commands_sent=False, minimum_neighbor_gap_m=.045)
            (target / "proof.json").write_text(json.dumps(proof), encoding="utf-8")
            (target / "controller.json").write_text("{}", encoding="utf-8")
        elif tool == "export_carton_sync_preview.py":
            target.write_text("<title>Synchronization</title>", encoding="utf-8")
        elif tool == "run_carton_sync_mock.py":
            assert args[args.index("--plan") + 1] == target.parent / "controller.json"
            target.write_text(json.dumps(dict(success=False, error="Mock sample missing.")), encoding="utf-8")
            raise RuntimeError("The mock command failed.")
        else:
            pytest.fail(f"Unexpected tool {tool}")

    monkeypatch.setattr(synchronization, "offline_tool", lambda *args: list(args))
    monkeypatch.setattr(synchronization, "logged_command", simulate)
    result = {"artifacts": {}}
    with pytest.raises(ValueError, match="Mock sample missing"):
        synchronization.run("mock", synchronization.Progress(tmp_path), result)
    assert result["sync_qualified"] is True
    assert result["sync_mock_passed"] is False
    assert result["min_neighbor_gap_mm"] == 45.
    assert result["artifacts"] == dict(sync_proof="sync/proof.json", sync_preview="sync/viewer.html",
                                       sync_mock="sync/mock-result.json")
    assert all((tmp_path / path).is_file() for path in result["artifacts"].values())


@pytest.mark.parametrize(("program", "key", "relative", "media"), (
    (library.CORNER_PROGRAM, "corner_proof", "corners/plan.json", "application/json"),
    (library.SYNC_PROGRAM, "sync_preview", "sync/viewer.html", "text/html; charset=utf-8"),
    (library.SYNC_PROGRAM, "sync_proof", "sync/proof.json", "application/json"),
    (library.SYNC_PROGRAM, "sync_mock", "sync/mock-result.json", "application/json"),
))
def test_motion_artifact_requires_the_declared_run_artifact(tmp_path, program, key, relative, media):
    identifier = "a" * 32
    directory = tmp_path / identifier
    path = directory / relative
    path.parent.mkdir(parents=True)
    path.write_text("{}", encoding="utf-8")
    run = dict(program=program, result=dict(artifacts={key: relative}))
    handler = object.__new__(library.Handler)
    handler.server = SimpleNamespace(server_port=39147, runs=SimpleNamespace(directory=tmp_path,
                                                                                get=lambda _: run))
    handler.headers = {"Host": "127.0.0.1:39147"}
    handler.path = f"/api/runs/{identifier}/artifacts/{key}"
    handler.serve_static = Mock()
    handler.json = Mock()
    handler.do_GET()
    if key == "sync_preview":
        handler.serve_static.assert_called_once_with(path, media, sandbox_preview=True)
    else:
        handler.serve_static.assert_called_once_with(path, media)

    run["program"] = library.DRAWING_PROGRAM
    handler.serve_static.reset_mock()
    handler.do_GET()
    handler.serve_static.assert_not_called()
    assert handler.json.call_args.args[0] == 404


def test_synchronization_viewer_can_run_inline_script_in_sandbox(tmp_path):
    identifier = "a" * 32
    path = tmp_path / identifier / "sync/viewer.html"
    path.parent.mkdir(parents=True)
    path.write_text('<script>document.title = "Synchronization"</script>')
    run = dict(program=library.SYNC_PROGRAM, result=dict(artifacts={"sync_preview": "sync/viewer.html"}))
    handler = object.__new__(library.Handler)
    handler.server = SimpleNamespace(server_port=39147, runs=SimpleNamespace(directory=tmp_path, get=lambda _: run))
    handler.headers = {"Host": "127.0.0.1:39147"}
    handler.path = f"/api/runs/{identifier}/artifacts/sync_preview"
    handler.wfile = BytesIO()
    handler.send_response = Mock()
    handler.send_header = Mock()
    handler.end_headers = Mock()
    handler.do_GET()

    handler.send_response.assert_called_once_with(200)
    assert handler.wfile.getvalue() == path.read_bytes()
    policy = dict(call.args for call in handler.send_header.call_args_list)["Content-Security-Policy"]
    assert "sandbox allow-scripts" in policy and "allow-same-origin" not in policy
    assert "script-src 'unsafe-inline'" in policy and "default-src 'none'" in policy


def test_static_videos_support_range_requests(tmp_path):
    with library.ThreadingHTTPServer(("127.0.0.1", 0), library.Handler) as server:
        server.runs = library.Runs(tmp_path)
        port = server.server_port
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            for asset in (
                "/assets/carton-grasp.mp4",
                "/assets/return-home.mp4",
                "/assets/pen-grasp.mp4",
                "/assets/oak-calibration.mp4",
                "/assets/multi-camera.mp4",
                "/assets/object-scan.mp4",
            ):
                conn.request("GET", asset, headers={"Host": f"127.0.0.1:{port}"})
                full = conn.getresponse()
                full_bytes = full.read()
                assert full.status == 200
                assert full.getheader("Content-Type") == "video/mp4"
                assert full.getheader("Accept-Ranges") == "bytes"
                assert len(full_bytes) > 10_000

                conn.request("GET", asset, headers={
                    "Host": f"127.0.0.1:{port}",
                    "Range": "bytes=0-1023",
                })
                partial = conn.getresponse()
                chunk = partial.read()
                assert partial.status == 206
                assert len(chunk) == 1024
                assert chunk == full_bytes[:1024]
                assert partial.getheader("Content-Range") == f"bytes 0-1023/{len(full_bytes)}"

            conn.request("GET", "/assets/pen-grasp.mp4", headers={
                "Host": f"127.0.0.1:{port}",
                "Range": "bytes=99999999-",
            })
            invalid = conn.getresponse()
            invalid.read()
            assert invalid.status == 416
            conn.close()
        finally:
            server.shutdown()
            thread.join(timeout=5)
