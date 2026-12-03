"""Static preview video metadata and HTTP byte-range serving for the Program Library."""
import http.client
import importlib.util
import json
from pathlib import Path
from threading import Thread

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("skill_library_server_media", REPO / "scripts/skill_library_server.py")
library = importlib.util.module_from_spec(spec)
spec.loader.exec_module(library)


def test_all_catalog_programs_have_valid_preview_media(tmp_path):
    runs = library.Runs(tmp_path)
    programs = runs.catalog()["programs"]
    assert len(programs) == 7
    for program in programs:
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
