"""Tests for Cell Registry revision tracking, compatibility checks, agent escalation, and Git rollback."""

import http.client
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
from threading import Thread
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from cell_registry import CellRegistry, active_work_claims, read_n100_todos
from cell_registry_agent import CellRegistryAgentManager

SPEC = importlib.util.spec_from_file_location("cell_registry_server", REPO / "scripts/skill_library_server.py")
library = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(library)


def _git(repo, *args):
    proc = subprocess.run(
        ["git", "-C", str(repo), *args],
        text=True, capture_output=True, check=False,
    )
    assert proc.returncode == 0, proc.stderr or proc.stdout
    return proc.stdout.strip()


def _init_sample_repo(root: Path):
    repo = root / "repo"
    (repo / "uwa_cell_description/config/calibration/hw_v1").mkdir(parents=True)
    (repo / "uwa_cell_description/config/calibration/hw_v2").mkdir(parents=True)
    (repo / "uwa_cell_description/urdf").mkdir(parents=True)
    (repo / "uwa_cell_description/assets/box_ok_v1").mkdir(parents=True)
    (repo / "uwa_cell_description/assets/box_mismatch_v1").mkdir(parents=True)
    (repo / "docs").mkdir(parents=True)
    (repo / "work").mkdir(parents=True)
    (repo / "setup/n100").mkdir(parents=True)

    (repo / "uwa_cell_description/config/cell_layout.yaml").write_text(
        "tables:\n  left:\n    xyz: [-0.5, 0, 0]\n    rpy: [0, 0, 0]\n    height: 0.9\n"
        "  right:\n    xyz: [0.5, 0, 0]\n    rpy: [0, 0, 0]\n    height: 0.9\n"
        "charuco:\n  enabled: true\n  squares_x: 7\n  squares_y: 5\n  square_length: 0.04\n"
        "  boards:\n    left: {center_xyz: [0, 0, 0.003], yaw: 0}\n    right: {center_xyz: [0, 0, 0.003], yaw: 0}\n"
        "scene_objects:\n  - id: ok_box\n    asset: box_ok_v1\n    enabled: true\n",
        encoding="utf-8",
    )
    (repo / "uwa_cell_description/config/cell_layout_calibrated.yaml").write_text(
        "base_layout: cell_layout.yaml\ncalibration_profile: calibration/hw_v2/profile.json\n",
        encoding="utf-8",
    )
    (repo / "uwa_cell_description/config/calibration/hw_v1/profile.json").write_text(
        json.dumps({"schema_version": 1, "kind": "hardware", "profile_id": "hw_v1",
                    "created_at": "2026-11-18", "previous_profile": None,
                    "application": "Initial profile", "robots": {"right_rear": {"ur_type": "ur5e"}}}),
        encoding="utf-8",
    )
    (repo / "uwa_cell_description/config/calibration/hw_v2/profile.json").write_text(
        json.dumps({"schema_version": 1, "kind": "hardware", "profile_id": "hw_v2",
                    "created_at": "2026-11-30", "previous_profile": "hw_v1",
                    "application": "Updated PRO optics",
                    "robots": {"right_rear": {"ur_type": "ur5e", "intrinsics": {"file": "i.json", "sha256": "abc"}}}}),
        encoding="utf-8",
    )
    (repo / "uwa_cell_description/urdf/cell.urdf.xacro").write_text("<robot name='uwa_cell'/>\n", encoding="utf-8")

    mesh_a = repo / "uwa_cell_description/assets/box_ok_v1/model.dae"
    mesh_a.write_text("<COLLADA/>", encoding="utf-8")
    import hashlib
    sha_a = hashlib.sha256(mesh_a.read_bytes()).hexdigest()
    (repo / "uwa_cell_description/assets/box_ok_v1/asset.json").write_text(json.dumps({
        "schema": 1, "asset_id": "box_ok_v1", "title": "Verified Box",
        "units": "m", "up_axis": "Z", "visual_mesh": "model.dae",
        "dimensions_m": [0.2, 0.2, 0.1],
        "reference_pose": {"frame": "right_charuco", "T_frame_object": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]},
        "use": "visual_only",
        "files": {"model.dae": sha_a},
    }), encoding="utf-8")

    mesh_b = repo / "uwa_cell_description/assets/box_mismatch_v1/model.dae"
    mesh_b.write_text("<COLLADA/>", encoding="utf-8")
    sha_b = hashlib.sha256(mesh_b.read_bytes()).hexdigest()
    (repo / "uwa_cell_description/assets/box_mismatch_v1/asset.json").write_text(json.dumps({
        "schema": 1, "asset_id": "box_mismatch_v1", "title": "Mismatched Carton",
        "units": "m", "up_axis": "Z", "visual_mesh": "model.dae",
        "dimensions_m": [0.40, 0.34, 0.16],
        "reference_pose": {"frame": "right_charuco", "T_frame_object": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]},
        "use": "visual_only",
        "files": {"model.dae": sha_b},
    }), encoding="utf-8")
    (repo / "uwa_cell_description/assets/box_mismatch_v1/physical_dimensions.json").write_text(json.dumps({
        "length_m": 0.44, "width_range_m": [0.34, 0.345], "rim_height_range_m": [0.175, 0.18],
    }), encoding="utf-8")

    (repo / "docs/n100_protection_todos.md").write_text(
        "# N100 Protection & Safety Maintenance TODOs\n\n## Open TODOs\n\n", encoding="utf-8",
    )
    (repo / "work/other-agent.md").write_text(
        "# Other task\n\n- **Agent:** Codex\n- **Status:** in Arbeit\n- `uwa_cell_description/urdf/cell.urdf.xacro`\n",
        encoding="utf-8",
    )
    (repo / "work/done-agent.md").write_text(
        "# Done task\n\n- **Agent:** Codex\n- **Status:** abgeschlossen\n- `uwa_cell_description/assets/box_ok_v1/asset.json`\n",
        encoding="utf-8",
    )
    (repo / "setup/n100/minimal_protection.py").write_text("# protected\n", encoding="utf-8")

    _git(repo, "init")
    _git(repo, "config", "user.name", "Test User")
    _git(repo, "config", "user.email", "test@example.com")
    _git(repo, "add", ".")
    _git(repo, "commit", "-m", "Initial test cell")
    return repo


def _wait_for_job(manager, job_id, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        job = manager.get_job(job_id)
        if job["status"] != "running":
            return job
        time.sleep(0.02)
    raise TimeoutError(f"Job {job_id} stayed running")


def test_real_repo_revision_and_assets_summary(tmp_path):
    runs = tmp_path / "runs"
    scans = runs / "object-scans/e6fa878e0efe44d0aefbc0e4186ca121"
    scans.mkdir(parents=True)
    (scans / "session.json").write_text(json.dumps({
        "id": "e6fa878e0efe44d0aefbc0e4186ca121",
        "name": "Holzbalken – linker Tisch",
        "description": "Beam",
        "status": "ready",
        "captures": [{"id": "c1", "files": [{"camera": "oak4", "image_path": "x.png"}]}],
        "coverage": None,
        "asset": None,
    }), encoding="utf-8")

    catalog_dir = runs / "trajectory-catalog"
    catalog_dir.mkdir(parents=True)
    sig_cur = "3f1960812ef0fff7a62ca57ea4c8b948d2241a672b7944250a92766745bcdffd"
    (catalog_dir / "index.json").write_text(json.dumps({
        "version": 1,
        "programs": {
            "carton-supported-weigh-v1": {
                "high": [
                    {"completed_at": "2026-12-01T10:00:00Z", "context": {"clearance_scope": {"model": sig_cur, "checker": "chk1"}}},
                    {"completed_at": "2026-11-26T10:00:00Z", "context": {"clearance_scope": {"model": "old000000000", "checker": "chk0"}}},
                ]
            }
        }
    }), encoding="utf-8")

    registry = CellRegistry(tmp_path / "cell-reg", runs, repo=REPO, workspace=REPO.parents[1])
    overview = registry.overview()
    rev = overview["revision"]
    assert rev["active_profile_id"] == "hardware_20261130_pro_optics_v1"
    assert rev["right_table_mount_in_urdf"] is True
    assert len(rev["revisions"]) >= 6
    current_rev = next(item for item in rev["revisions"] if item["current"])
    assert any("right_rear" in line for line in current_rev["changes_vs_previous"])

    by_id = {item["id"]: item for item in overview["assets"]}
    assert "carton_avocado_v1" in by_id
    assert by_id["carton_avocado_v1"]["compatibility"] == "needs_check"
    assert any("physical_dimensions.json" in f for f in by_id["carton_avocado_v1"]["findings"])
    assert by_id["right_table_mount"]["in_urdf"] is True
    assert by_id["scan:e6fa878e0efe44d0aefbc0e4186ca121"]["kind"] == "object_scan"

    prog = overview["programs"]["catalog_entries"][0]
    assert prog["total_entries"] == 2
    assert prog["matching_current"] == 1
    assert prog["outdated_entries"] == 1
    assert prog["compatibility"] == "partial"


def test_agent_escalation_chat_worktree_apply_and_revert(tmp_path):
    repo = _init_sample_repo(tmp_path)
    runs = tmp_path / "runs"
    runs.mkdir()
    claims = active_work_claims(repo)
    assert len(claims) == 1
    assert "uwa_cell_description/urdf/cell.urdf.xacro" in claims[0]["files"]

    # Leave an unrelated dirty file in the main checkout to verify selective apply preserves it.
    unrelated = repo / "docs/unrelated.txt"
    unrelated.write_text("user local note\n", encoding="utf-8")

    turns = []

    def fake_runner(job, bundle, wt_path, log_path):
        turns.append((job["model_tier"], len(job["messages"])))
        wt = Path(wt_path)
        if job["model_tier"] == "fast":
            return {
                "status": "escalate",
                "compatible": False,
                "summary": "Dimension mismatch requires full geometry reasoning.",
                "escalation_reason": "Compare 400mm scan against 440mm measured carton.",
            }
        # On escalated tier, first ask operator for input, then apply update after reply.
        user_replies = [m for m in job["messages"] if m["role"] == "user"]
        if not user_replies:
            return {
                "status": "needs_input",
                "compatible": False,
                "summary": "Need confirmation to update carton manifest dimensions to 440x342.5x180 mm.",
                "question": "Confirm updating dimensions_m to [0.44, 0.3425, 0.18]?",
                "n100_todos": ["Consider exposing active revision_id alongside model_signature in N100 status JSON."],
            }
        # Attempt to edit both an allowed asset file AND a forbidden N100 file + claimed file!
        asset_json = wt / "uwa_cell_description/assets/box_mismatch_v1/asset.json"
        data = json.loads(asset_json.read_text(encoding="utf-8"))
        data["dimensions_m"] = [0.44, 0.3425, 0.18]
        asset_json.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        (wt / "setup/n100/minimal_protection.py").write_text("# tampered\n", encoding="utf-8")
        (wt / "uwa_cell_description/urdf/cell.urdf.xacro").write_text("<!-- claimed -->\n", encoding="utf-8")
        return {
            "status": "completed",
            "compatible": True,
            "summary": "Updated box_mismatch_v1 dimensions to measured 440x342.5x180 mm.",
            "actions_taken": ["Updated uwa_cell_description/assets/box_mismatch_v1/asset.json"],
        }

    registry = CellRegistry(tmp_path / "cell-reg", runs, repo=repo, workspace=tmp_path)
    manager = CellRegistryAgentManager(registry, runner=fake_runner)
    registry.agent_manager = manager

    job = manager.start_check("box_mismatch_v1")
    job = _wait_for_job(manager, job["id"])
    assert job["status"] == "needs_input"
    assert job["escalated"] is True
    assert job["model_tier"] == "escalated"
    assert turns[0][0] == "fast" and turns[1][0] == "escalated"

    todos = read_n100_todos(repo)
    assert len(todos) == 1
    assert "revision_id" in todos[0]["details"][0]

    job = manager.send_message(job["id"], "Yes, apply 440x342.5x180 mm.")
    job = _wait_for_job(manager, job["id"])
    assert job["status"] == "completed"
    assert job["compatible"] is True
    assert job["git"]["applied_to_main"] is True
    assert job["git"]["changed_files"] == ["uwa_cell_description/assets/box_mismatch_v1/asset.json"]
    blocked = {item["path"] for item in job["git"]["blocked_files"]}
    assert "setup/n100/minimal_protection.py" in blocked
    assert "uwa_cell_description/urdf/cell.urdf.xacro" in blocked

    # Forbidden & claimed files stayed untouched on main checkout; unrelated dirty file preserved!
    assert (repo / "setup/n100/minimal_protection.py").read_text(encoding="utf-8") == "# protected\n"
    assert (repo / "uwa_cell_description/urdf/cell.urdf.xacro").read_text(encoding="utf-8") == "<robot name='uwa_cell'/>\n"
    assert unrelated.read_text(encoding="utf-8") == "user local note\n"

    updated = json.loads((repo / "uwa_cell_description/assets/box_mismatch_v1/asset.json").read_text(encoding="utf-8"))
    assert updated["dimensions_m"] == [0.44, 0.3425, 0.18]
    assert registry.overview()["assets"][0]["compatibility"] == "compatible"

    reverted = manager.revert_job(job["id"])
    assert reverted["status"] == "reverted"
    assert reverted["git"]["reverted"] is True
    restored = json.loads((repo / "uwa_cell_description/assets/box_mismatch_v1/asset.json").read_text(encoding="utf-8"))
    assert restored["dimensions_m"] == [0.40, 0.34, 0.16]


def test_dirty_main_checkout_keeps_commit_on_branch(tmp_path):
    repo = _init_sample_repo(tmp_path)
    runs = tmp_path / "runs"
    runs.mkdir()

    # Dirty the target asset file in main checkout to simulate parallel user edit.
    target = repo / "uwa_cell_description/assets/box_ok_v1/asset.json"
    original_text = target.read_text(encoding="utf-8")
    target.write_text(original_text + "\n", encoding="utf-8")

    def fake_runner(job, bundle, wt_path, log_path):
        p = Path(wt_path) / "uwa_cell_description/assets/box_ok_v1/asset.json"
        data = json.loads(p.read_text(encoding="utf-8"))
        data["title"] = "Updated on branch"
        p.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        return {"status": "completed", "compatible": True, "summary": "Updated title on branch."}

    registry = CellRegistry(tmp_path / "cell-reg", runs, repo=repo, workspace=tmp_path)
    manager = CellRegistryAgentManager(registry, runner=fake_runner)
    job = _wait_for_job(manager, manager.start_check("box_ok_v1")["id"])
    assert job["status"] == "branch_ready"
    assert job["git"]["applied_to_main"] is False
    assert target.read_text(encoding="utf-8") == original_text + "\n"


def test_http_cell_registry_endpoints_and_origin_guard(tmp_path):
    repo = _init_sample_repo(tmp_path)
    runs_dir = tmp_path / "runs"
    with library.ThreadingHTTPServer(("127.0.0.1", 0), library.Handler) as server:
        server.runs = library.Runs(runs_dir)
        server.runs.cell = CellRegistry(
            runs_dir / "cell-registry",
            runs_dir,
            repo=repo,
            workspace=tmp_path,
            n100_probe=lambda: {"model_signature": "deadbeef12345678", "source": "mock_n100"},
        )
        server.runs.cell_agent = CellRegistryAgentManager(
            server.runs.cell,
            runner=lambda job, bundle, wt, log: {
                "status": "needs_input" if not any(m["role"] == "user" for m in job["messages"]) else "completed",
                "compatible": bool(any(m["role"] == "user" for m in job["messages"])),
                "summary": "Waiting for operator" if not any(m["role"] == "user" for m in job["messages"]) else "Verified!",
                "question": "Approve?" if not any(m["role"] == "user" for m in job["messages"]) else None,
            },
        )
        server.runs.cell.agent_manager = server.runs.cell_agent
        port = server.server_port
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            headers = {"Host": f"127.0.0.1:{port}", "Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}

            conn.request("GET", "/cell-registry.js", headers={"Host": f"127.0.0.1:{port}"})
            js_resp = conn.getresponse()
            assert js_resp.status == 200
            assert "renderCellView" in js_resp.read().decode("utf-8")

            conn.request("GET", "/api/cell", headers={"Host": f"127.0.0.1:{port}"})
            cell_resp = conn.getresponse()
            assert cell_resp.status == 200
            cell_data = json.loads(cell_resp.read())
            assert cell_data["revision"]["active_profile_id"] == "hw_v2"
            assert len(cell_data["assets"]) == 2

            # CSRF origin check
            conn.request("POST", "/api/cell/n100/refresh", body="{}", headers={"Host": f"127.0.0.1:{port}", "Content-Type": "application/json"})
            bad = conn.getresponse()
            bad.read()
            assert bad.status == 403

            conn.request("POST", "/api/cell/n100/refresh", body="{}", headers=headers)
            ref = conn.getresponse()
            ref_data = json.loads(ref.read())
            assert ref.status == 200
            assert ref_data["model_signature"] == "deadbeef12345678"

            conn.request("POST", "/api/cell/assets/box_ok_v1/check", body="{}", headers=headers)
            chk = conn.getresponse()
            job = json.loads(chk.read())
            assert chk.status == 202
            job = _wait_for_job(server.runs.cell_agent, job["id"])
            assert job["status"] == "needs_input"

            conn.request("POST", f"/api/cell/jobs/{job['id']}/escalate", body=json.dumps({"reason": "Test"}), headers=headers)
            esc = conn.getresponse()
            esc.read()
            assert esc.status == 202
            job = _wait_for_job(server.runs.cell_agent, job["id"])
            assert job["escalated"] is True

            conn.request("POST", f"/api/cell/jobs/{job['id']}/message", body=json.dumps({"message": "Approved"}), headers=headers)
            msg = conn.getresponse()
            msg.read()
            assert msg.status == 202
            job = _wait_for_job(server.runs.cell_agent, job["id"])
            assert job["status"] == "completed"
            assert job["compatible"] is True
            conn.close()
        finally:
            server.shutdown()
            thread.join(timeout=5)


def test_app_js_uses_dynamic_cell_registry_import():
    app_js = (REPO / "scripts/skill_library/app.js").read_text(encoding="utf-8")
    assert 'from "./cell-registry.js"' not in app_js
    assert 'import("./cell-registry.js")' in app_js
