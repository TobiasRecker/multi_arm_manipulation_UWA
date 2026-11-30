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


def test_carton_catalog_preview_matches_mode(tmp_path):
    runs = library.Runs(tmp_path)
    carton = next(p for p in runs.catalog()["programs"] if p["id"] == library.PROGRAM_ID)
    assert carton["preview"]["video"] == "/assets/carton-grasp.mp4"
    assert carton["preview"]["poster"] == "/assets/carton-grasp-poster.jpg"

    live_cfg = tmp_path / "live.json"
    live_cfg.write_text(json.dumps({"air_demo_after_grasp": True}), encoding="utf-8")
    runs_air = library.Runs(tmp_path, live_config=live_cfg)
    carton_air = next(p for p in runs_air.catalog()["programs"] if p["id"] == library.PROGRAM_ID)
    assert carton_air["preview"]["video"] == "/assets/carton-air-trial.mp4"
    assert carton_air["preview"]["poster"] == "/assets/carton-air-trial-poster.jpg"


def test_static_video_supports_range_requests(tmp_path):
    with library.ThreadingHTTPServer(("127.0.0.1", 0), library.Handler) as server:
        server.runs = library.Runs(tmp_path)
        port = server.server_port
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/assets/carton-grasp.mp4", headers={"Host": f"127.0.0.1:{port}"})
            full = conn.getresponse()
            full_bytes = full.read()
            assert full.status == 200
            assert full.getheader("Content-Type") == "video/mp4"
            assert full.getheader("Accept-Ranges") == "bytes"
            assert len(full_bytes) > 10_000

            conn.request("GET", "/assets/carton-grasp.mp4", headers={
                "Host": f"127.0.0.1:{port}",
                "Range": "bytes=0-1023",
            })
            partial = conn.getresponse()
            chunk = partial.read()
            assert partial.status == 206
            assert len(chunk) == 1024
            assert chunk == full_bytes[:1024]
            assert partial.getheader("Content-Range") == f"bytes 0-1023/{len(full_bytes)}"

            conn.request("GET", "/assets/carton-grasp.mp4", headers={
                "Host": f"127.0.0.1:{port}",
                "Range": f"bytes={len(full_bytes) + 100}-",
            })
            invalid = conn.getresponse()
            invalid.read()
            assert invalid.status == 416
            conn.close()
        finally:
            server.shutdown()
            thread.join(timeout=5)
