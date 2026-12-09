"""Tests for Cell Registry revision tracking, compatibility checks, agent escalation, and Git rollback."""

import http.client
import importlib.util
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
from threading import Thread
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from cell_registry import CellRegistry, active_work_claims, read_n100_todos
from cell_registry_geometry import collision_fingerprint
import cell_registry_agent
from cell_registry_agent import CellRegistryAgentManager
from carton_trajectory_catalog import TrajectoryCatalog, source_file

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


def test_real_repo_revision_and_assets_summary(tmp_path, monkeypatch):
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

    catalog = TrajectoryCatalog(runs / "trajectory-catalog")
    sig_cur = "3f1960812ef0fff7a62ca57ea4c8b948d2241a672b7944250a92766745bcdffd"
    monkeypatch.setattr("cell_registry._latest_lightweight_cache", lambda _files: {"signature": sig_cur})
    source = tmp_path / "proof.json"
    source.write_text("{}")
    points = [dict(time=t, positions=[q], velocities=[0.], accelerations=[0.])
              for t, q in ((0., 0.), (1., .1))]
    for index, model in enumerate((sig_cur, "old000000000")):
        prefix = f"j{index}"
        group = dict(arms=["right_front"], start={prefix: 0.}, duration_s=1.,
                     trajectories={"right_front": dict(joint_names=[prefix], points=points)})
        catalog.record("carton-supported-weigh-v1", "high", run_id=prefix, status="offline_qualified",
                       completed_at=f"2026-12-0{2-index}T00:00:00Z", groups=[group], source=source_file(source),
                       context={"clearance_scope": {"model": model, "checker": "chk1"}})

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
    carton = by_id["carton_avocado_v1"]
    assert carton["compatibility"] == "compatible"
    assert "404.0 × 342.3 × 163.3 mm" in carton["findings"][0]
    assert "440.0 × 342.5 × 180.0 mm" in carton["findings"][1]
    assert "440.0 × 345.0 × 180.0 mm" in carton["findings"][1]
    assert by_id["right_table_mount"]["in_urdf"] is True
    for asset in ("ur_arms", "oak4_right", "oak_pro_left", "mobile_charuco_board", "pen_grasp_v1", "robotiq_2f85_v1"):
        assert by_id[asset]["compatibility"] == "compatible"
    assert by_id["scan:e6fa878e0efe44d0aefbc0e4186ca121"]["kind"] == "object_scan"

    prog = overview["programs"]["catalog_entries"][0]
    assert prog["total_entries"] == 2
    assert prog["matching_current"] == 1
    assert prog["outdated_entries"] == 1
    assert prog["compatibility"] == "compatible"
    source.write_text("changed")
    changed = registry.collect_programs(rev)["catalog_entries"][0]
    assert changed["matching_current"] == 0
    assert changed["unverified_entries"] == 1
    assert changed["compatibility"] == "needs_check"


def test_carton_scaling_compatibility_requires_checked_asset_and_profile(tmp_path):
    repo = tmp_path / "repo"
    relative_asset = Path("uwa_cell_description/assets/carton_avocado_v1")
    shutil.copytree(REPO / relative_asset, repo / relative_asset)
    profile = Path("uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml")
    (repo / profile).parent.mkdir(parents=True)
    shutil.copyfile(REPO / profile, repo / profile)
    registry = CellRegistry(tmp_path / "registry", tmp_path / "runs", repo=repo, workspace=tmp_path)
    revision = dict(revision_id="test", scene_objects=[dict(id="avocado_carton", asset="carton_avocado_v1")])

    def status():
        return registry._repo_asset_entries(revision, {})[0]["compatibility"]

    assert status() == "compatible"
    config = (repo / profile).read_text()
    (repo / profile).write_text(config.replace("measured_carton: true", "measured_carton: false"))
    assert status() == "needs_check"
    (repo / profile).write_text(config)

    (repo / relative_asset / "carton.stl").write_text("changed")
    assert status() == "incompatible"


def test_tactile_context_keeps_registered_and_published_evidence(tmp_path, monkeypatch):
    repo = _init_sample_repo(tmp_path)
    runs = tmp_path / "runs"
    registry = CellRegistry(tmp_path / "cell-reg", runs, repo=repo, workspace=tmp_path)
    profile = dict(target=dict(suitability="limited", assessment="operator", conditions="Supported side wall."))
    props = dict(asset_id="box_ok_v1", tactile_probing=profile)
    (repo / "uwa_cell_description/assets/box_ok_v1/properties.json").write_text(json.dumps(props))
    bundle = registry.build_context_bundle("box_ok_v1")
    assert bundle["asset_details"]["properties.json"] == props

    scan_id = "a" * 32
    scan = runs / "object-scans" / scan_id
    current = scan / "published" / "current" / "scan-manifest.json"
    stale = scan / "published" / "previous" / "scan-manifest.json"
    artifacts = {}
    for path in (stale, current):
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps({"generation": path.parent.name}))
        artifacts[f"asset/{path.parent.name}/scan-manifest.json"] = path.relative_to(scan).as_posix()
    scan_asset = dict(manipulation_approved=False, properties=props, files=[
        dict(url=f"/api/scans/{scan_id}/files/asset/current/scan-manifest.json")])
    session = dict(id=scan_id, asset=scan_asset, tactile_probing=profile, artifacts=artifacts)
    (scan / "session.json").write_text(json.dumps(session))
    bundle = registry.build_context_bundle(f"scan:{scan_id}")
    assert bundle["asset_details"]["session"] == session
    assert bundle["asset_details"]["scan-manifest.json"] == {"generation": "current"}

    async def review(prompt, *args, read_only):
        assert read_only is True
        assert "actual contacting probe" in prompt
        assert "It rests on the table." in prompt
        return {"status": "completed"}

    monkeypatch.setattr(cell_registry_agent, "_run_agy_acp_async", review)
    job = dict(asset_kind="object_scan", model_tier="fast",
               messages=[dict(role="user", text="It rests on the table.")])
    assert cell_registry_agent.run_agy_turn(job, bundle, tmp_path, None, tmp_path / "agent.log") == {
        "status": "completed"}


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


def test_n100_refresh_queries_configured_runtime_and_reads_status_detail(tmp_path, monkeypatch):
    registry = CellRegistry(tmp_path / "cell-registry", tmp_path / "runs", repo=tmp_path, workspace=tmp_path)
    ssh_config = tmp_path / "setup/n100/ssh_config"
    ssh_config.parent.mkdir(parents=True)
    ssh_config.touch()
    runtime = "/home/rosmatch/uwa-ur-runtime/minimal-candidates/runtime with $spaces"
    monkeypatch.setenv("UWA_MINIMAL_RUNTIME", runtime)
    sig = "c3b777bdd1b266a861953f32feb3e062745ccbd55148fa30a95b6d6a0c673be9"
    monkeypatch.setattr(registry, "revision_summary", lambda: {"model_signature": sig})

    def run_ssh(cmd, **kwargs):
        assert cmd[:3] == ["/usr/bin/ssh", "-F", str(ssh_config)]
        assert cmd[-2] == "uwa-n100-robot-lan"
        assert shlex.split(cmd[-1]) == ["bash", f"{runtime}/protection.sh", "status", "--mode", "hardware"]
        output = {"success": True, "detail": {"model_signature": sig}, "standstill_confirmed": False}
        return subprocess.CompletedProcess(cmd, 0, stdout=json.dumps(output), stderr="")

    monkeypatch.setattr("cell_registry.subprocess.run", run_ssh)
    result = registry.refresh_n100_status()
    assert result["state"] == "match"
    assert result["model_signature"] == sig
    assert result["source"] == "n100_ssh:uwa-n100-robot-lan"
    assert result["error"] is None
    assert registry.n100_status(sig) == result

    monkeypatch.setenv("UWA_MINIMAL_RUNTIME", "relative-runtime")
    result = registry.refresh_n100_status()
    assert result["state"] == "error"
    assert "UWA_MINIMAL_RUNTIME" in result["error"]


def test_n100_geometry_comparison_preserves_live_data_status(tmp_path, monkeypatch):
    registry = CellRegistry(tmp_path / "registry", tmp_path / "runs", repo=tmp_path, workspace=tmp_path)
    ssh_config = tmp_path / "setup/n100/ssh_config"
    ssh_config.parent.mkdir(parents=True)
    ssh_config.touch()
    monkeypatch.setenv("UWA_MINIMAL_RUNTIME", "/n100/runtime")
    fingerprint = "f" * 64
    monkeypatch.setattr(registry, "revision_summary",
                        lambda: {"model_signature": "local", "collision_fingerprint": fingerprint})

    def run_ssh(cmd, **kwargs):
        command = shlex.split(cmd[-1])
        if command[0] == "bash":
            output = json.dumps({"detail": {"model_signature": "remote",
                                            "collision_data_available": False,
                                            "unavailable_arms": ["right_front", "right_rear"]}})
        else:
            assert command[:2] == ["python3", "-c"]
            assert command[-2:] == ["/n100/runtime/prepared-protection/model-config.json", "remote"]
            output = fingerprint
        return subprocess.CompletedProcess(cmd, 0, stdout=output, stderr="")

    monkeypatch.setattr("cell_registry.subprocess.run", run_ssh)
    result = registry.refresh_n100_status()
    assert result["state"] == "geometry_match"
    assert result["collision_data_available"] is False
    assert result["unavailable_arms"] == ["right_front", "right_rear"]
    assert registry.n100_status("local", "different")["state"] == "mismatch"


def test_collision_fingerprint_uses_mesh_bytes_and_exclusions(tmp_path):
    first = tmp_path / "first.stl"
    second = tmp_path / "second.stl"
    first.write_bytes(b"mesh")
    second.write_bytes(first.read_bytes())

    def fingerprint(path, excluded="b"):
        urdf = f'<robot><joint name="j"/><link name="a"><collision><geometry>' \
               f'<mesh filename="{path.as_uri()}"/></geometry></collision></link></robot>'
        srdf = f'<robot><disable_collisions link1="a" link2="{excluded}"/></robot>'
        return collision_fingerprint(urdf, srdf)

    assert fingerprint(first) == fingerprint(second)
    assert fingerprint(first) != fingerprint(second, "c")
    second.write_bytes(b"changed mesh")
    assert fingerprint(first) != fingerprint(second)


def test_agent_stale_read_cannot_overwrite_completed_job(tmp_path):
    registry = CellRegistry(tmp_path / "registry", tmp_path / "runs", repo=tmp_path, workspace=tmp_path)
    manager = CellRegistryAgentManager(registry)
    job_id = "b" * 32
    stale = {"id": job_id, "status": "running"}
    manager._save_job({**stale, "status": "completed"})

    assert manager._recover_if_stale(stale)["status"] == "completed"
    assert manager.get_job(job_id)["status"] == "completed"


def test_http_cell_registry_endpoints_and_origin_guard(tmp_path, monkeypatch):
    monkeypatch.setattr("cell_registry._latest_lightweight_cache", lambda _files: {"signature": "current"})
    repo = _init_sample_repo(tmp_path)
    runs_dir = tmp_path / "runs"
    catalog = TrajectoryCatalog(runs_dir / "trajectory-catalog")
    program = "carton-supported-weigh-v1"
    source = tmp_path / "saved-review.json"
    source.write_text("{}", encoding="utf-8")
    points = [dict(time=t, positions=[q], velocities=[0.], accelerations=[0.])
              for t, q in ((0., 0.), (1., .1))]
    group = dict(arms=["right_front"], start={"j": 0.}, duration_s=1.,
                 trajectories={"right_front": dict(joint_names=["j"], points=points)})
    for phase, model, date in (("high", "old", "2026-11-30"), ("entry", "current", "2026-12-01")):
        catalog.record(program, phase, run_id=phase, status="simulated", completed_at=f"{date}T00:00:00Z",
                       groups=[group], source=source_file(source),
                       context={"clearance_scope": {"model": model, "checker": "checker"}})
    original_catalog = catalog.index.read_bytes()

    def respond(job, bundle, wt, log):
        assert Path(wt).is_dir()
        if job["asset_kind"] == "program_phase":
            assert bundle["program"]["phase"] == "high"
            assert bundle["program"]["compatibility"] == "outdated"
            assert bundle["evidence"] == [dict(run_id="high", status="simulated", model_signature="old",
                                               checker_identity="checker", matches_active_scope=False)]
            (Path(wt) / "docs/unapproved-change.md").write_text("Only a proposal", encoding="utf-8")
        if any(message["role"] == "user" for message in job["messages"]):
            return dict(status="completed", compatible=True, summary="Verified!")
        return dict(status="needs_input", compatible=False, summary="Waiting for operator", question="Approve?")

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
            runner=respond,
        )
        server.runs.cell.agent_manager = server.runs.cell_agent
        port = server.server_port
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            headers = {"Host": f"127.0.0.1:{port}", "Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}

            conn.request("GET", "/api/assets/tactile-probing?target=carton_avocado_v1&probe=robotiq_2f85_v1",
                         headers=headers)
            tactile = conn.getresponse()
            pairing = json.loads(tactile.read())
            assert tactile.status == 200 and pairing["matching_qualifications"] == ["target", "probe"]
            assert pairing["program_speed"]["max_mm_s"] == 25

            conn.request("GET", "/api/assets/robotiq_2f85_v1/files/properties.json", headers=headers)
            properties = conn.getresponse()
            assert properties.status == 200
            assert json.loads(properties.read())["tactile_probing"]["probe"]["assessment"] == "measured"

            conn.request("GET", "/api/assets/tactile-probing?target=carton_avocado_v1", headers=headers)
            invalid_tactile = conn.getresponse()
            assert invalid_tactile.status == 400
            invalid_tactile.read()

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

            conn.request("POST", f"/api/cell/programs/{program}%3Amissing/check", body="{}", headers=headers)
            invalid = conn.getresponse()
            invalid.read()
            assert invalid.status == 404

            conn.request("POST", f"/api/cell/programs/{program}%3Ahigh/check", body="{}", headers=headers)
            check = conn.getresponse()
            program_job = json.loads(check.read())
            assert check.status == 202
            job_id = program_job["id"]
            assert _wait_for_job(server.runs.cell_agent, job_id)["status"] == "needs_input"

            conn.request("GET", "/api/cell", headers=headers)
            overview = json.loads(conn.getresponse().read())
            entry, high = overview["programs"]["catalog_entries"]
            assert entry["agent_job"] is None
            assert high["agent_job"]["id"] == job_id
            assert high["name"] == "Carton grasp and weighing"
            assert any("mass" in point for point in high["info"])
            assert overview["needs_input_count"] == 1
            assert all(item["agent_job"] is None or item["agent_job"]["id"] != job_id for item in overview["assets"])

            for message in ("Explain why the evidence is outdated.", "Which proof needs to be refreshed?"):
                conn.request("POST", f"/api/cell/jobs/{job_id}/message", body=json.dumps({"message": message}), headers=headers)
                reply = conn.getresponse()
                reply.read()
                assert reply.status == 202
                program_job = _wait_for_job(server.runs.cell_agent, job_id)
                assert program_job["status"] == "completed"
                assert program_job["compatible"] is False
            assert not (repo / "docs/unapproved-change.md").exists()
            assert not server.runs.cell.read_verification(f"{program}:high")
            assert catalog.index.read_bytes() == original_catalog
            conn.close()
        finally:
            server.shutdown()
            thread.join(timeout=5)


def test_app_js_uses_dynamic_cell_registry_import():
    app_js = (REPO / "scripts/skill_library/app.js").read_text(encoding="utf-8")
    assert 'from "./cell-registry.js"' not in app_js
    assert 'import("./cell-registry.js")' in app_js


def test_acp_permission_reply_and_guardrails():
    from cell_registry_agent import _ACPClient

    params = {
        "toolCall": {"kind": "execute", "name": "run_command", "args": {"CommandLine": "pytest uwa_cell_tasks/test/"}},
        "options": [
            {"optionId": "allow", "name": "Allow", "kind": "allow_once"},
            {"optionId": "deny", "name": "Deny", "kind": "reject_once"},
        ],
    }
    client = _ACPClient(None, active_claims=[{"work_file": "work/other.md", "files": ["uwa_cell_tasks/test/test_carton_drawing_1to1.py"]}])
    assert client._permission_allowed(params) is True
    assert client._permission_reply(params, True) == {"outcome": {"outcome": "selected", "optionId": "allow"}}
    assert client._permission_reply(params, False) == {"outcome": {"outcome": "selected", "optionId": "deny"}}
    assert client._permission_reply({"options": []}, True) == {"outcome": {"outcome": "cancelled"}}

    # Read tools allowed even on claimed file paths
    assert client._permission_allowed({
        "toolCall": {"kind": "read", "name": "read_file", "args": {"Path": "uwa_cell_tasks/test/test_carton_drawing_1to1.py"}},
    }) is True

    # Edit tools blocked on claimed files and protected N100 paths
    assert client._permission_allowed({
        "toolCall": {"kind": "edit", "name": "edit_file", "args": {"Path": "uwa_cell_tasks/test/test_carton_drawing_1to1.py"}},
    }) is False
    assert client._permission_allowed({
        "toolCall": {"kind": "edit", "name": "write_file", "args": {"Path": "setup/n100/protection.sh"}},
    }) is False

    # Dangerous shell commands blocked
    assert client._permission_allowed({
        "toolCall": {"kind": "execute", "name": "run_command", "args": {"CommandLine": "ssh uwa-n100 status"}},
    }) is False

    program_client = _ACPClient(None, read_only=True)
    assert not program_client._permission_allowed(params)
    assert not program_client._permission_allowed({"toolCall": {"kind": "edit", "name": "edit_file"}})
    assert program_client._permission_allowed({"toolCall": {"kind": "read", "name": "read_file"}})


def test_active_work_claims_ignores_prose_and_wildcards(tmp_path):
    work = tmp_path / "work"
    work.mkdir()
    (work / "old-prose.md").write_text(
        "# Old note\n\n- Die aktive Kollisionsgeometrie wurde 2026-11-30 geprüft.\n- `uwa_cell_description/urdf/cell.urdf.xacro`\n",
        encoding="utf-8",
    )
    (work / "real-active.md").write_text(
        "# Active task\n\n- **Status:** in Arbeit\n- `tools/some_module.py`\n- `work/*.md`\n",
        encoding="utf-8",
    )
    claims = active_work_claims(tmp_path)
    assert len(claims) == 1
    assert claims[0]["work_file"] == "work/real-active.md"
    assert claims[0]["files"] == ["tools/some_module.py"]
