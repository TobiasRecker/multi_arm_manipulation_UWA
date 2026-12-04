"""Static preview video metadata and HTTP byte-range serving for the Program Library."""
import http.client
import importlib.util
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


def test_catalog_programs_have_valid_preview_media(tmp_path):
    runs = library.Runs(tmp_path)
    programs = runs.catalog()["programs"]
    assert len(programs) == 8
    corners = next(p for p in programs if p["id"] == library.CORNER_PROGRAM)
    assert corners["kind"] == "carton_corner_contact"
    assert not corners["live_available"] and corners["live_blocker"]
    for program in programs:
        if program is corners:
            continue  # The corner viewer is generated with the individual run.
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


def test_corner_proof_requires_the_declared_run_artifact(tmp_path):
    identifier = "a" * 32
    directory = tmp_path / identifier
    path = directory / "corners/plan.json"
    path.parent.mkdir(parents=True)
    path.write_text("{}", encoding="utf-8")
    run = dict(program=library.CORNER_PROGRAM, result=dict(artifacts=dict(corner_proof="corners/plan.json")))
    handler = object.__new__(library.Handler)
    handler.server = SimpleNamespace(server_port=39147, runs=SimpleNamespace(directory=tmp_path,
                                                                                get=lambda _: run))
    handler.headers = {"Host": "127.0.0.1:39147"}
    handler.path = f"/api/runs/{identifier}/artifacts/corner_proof"
    handler.serve_static = Mock()
    handler.json = Mock()
    handler.do_GET()
    handler.serve_static.assert_called_once_with(path, "application/json")

    run["program"] = library.DRAWING_PROGRAM
    handler.serve_static.reset_mock()
    handler.do_GET()
    handler.serve_static.assert_not_called()
    assert handler.json.call_args.args[0] == 404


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
