"""Cell revisions, asset and program compatibility, and N100 status for Cell Registry."""

from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
from uuid import uuid4
import yaml
import xml.etree.ElementTree as ET

import cell_registry_geometry

from carton_trajectory_catalog import TrajectoryCatalog
from published_motion import checked_wood_plan, preferred_drawing_reference


REPO = Path(__file__).resolve().parents[1]
WORKSPACE = REPO.parents[1]
VALID_ANCHORS = ("world", "left_table_top", "right_table_top", "left_charuco", "right_charuco")
JOB_ID_RE = re.compile(r"[a-f0-9]{32}")
SAFE_ASSET_KEY_RE = re.compile(r"[^a-zA-Z0-9._-]+")
CLAIM_PATH_RE = re.compile(r"`([a-zA-Z0-9_./*-]+\.[a-zA-Z0-9_]+)`")
PROGRAM_PHASE = "program_phase"
# Source versions checked in the 1:1 Gazebo drawing scene. The static scene
# uses the manifest's source mesh at its original scale.
SCALED_CARTON_ASSET = "carton_avocado_v1"
SCALED_CARTON_MANIFEST_SHA = "5474559a81314fccfe5fee13c479fbf40c3759abd885f1382162f5ba966a5c47"
SCALED_CARTON_MEASUREMENT_SHA = "b53b57de2c7a5758c2c956dc67ee7861025c67adfd0aa1dbd67737619ae80b9b"
PROGRAM_INFO = {
    "carton-supported-simulation-v1": (
        "Simulation-derived carton grasp",
        ("Uses a carton grasp design developed in simulation.",
         "Coordinates the two right arms to approach the supported carton."),
    ),
    "carton-supported-weigh-v1": (
        "Carton grasp and weighing",
        ("Uses both right arms to grasp and lift the carton.",
         "Estimates carton mass and how the load is shared between the arms."),
    ),
    "carton-supported-v1": (
        "Supported carton grasp",
        ("Uses the two right arms to grasp a carton supported by the table.",),
    ),
}
PHASE_INFO = {
    "high": "High approach: brings both arms to their pregrasp poses.",
    "entry": "Open entry: moves the open grippers to the grasp pose for inspection before closing.",
    "followup": "Follow-up: covers the saved sequence after the initial approach.",
}


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def read_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return {} if default is None else default


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{uuid4().hex}.tmp")
    try:
        tmp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def file_sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while chunk := handle.read(1 << 20):
            digest.update(chunk)
    return digest.hexdigest()


def safe_asset_filename(asset_id):
    return SAFE_ASSET_KEY_RE.sub("_", asset_id).strip("_") or "asset"


def short_hash(value, length=12):
    if not isinstance(value, str) or not value:
        return None
    return value[:length]


def _resolve_relative(base_dir, reference):
    if not isinstance(reference, str) or not reference.strip():
        return None
    candidate = (Path(base_dir) / reference).resolve()
    return candidate if candidate.is_file() else None


def _profile_changes(current, previous):
    if not previous:
        return ["Initial hardware calibration profile."]
    changes = []
    cur_robots = current.get("robots") or {}
    prev_robots = previous.get("robots") or {}
    for arm in sorted(set(cur_robots) | set(prev_robots)):
        cur_arm = cur_robots.get(arm) or {}
        prev_arm = prev_robots.get(arm) or {}
        if arm not in prev_robots:
            changes.append(f"Added arm calibration entry: {arm}.")
            continue
        if arm not in cur_robots:
            changes.append(f"Removed arm entry: {arm}.")
            continue
        parts = []
        for field in ("kinematics", "intrinsics", "handeye", "camera_info"):
            cur_sha = (cur_arm.get(field) or {}).get("sha256")
            prev_sha = (prev_arm.get(field) or {}).get("sha256")
            if cur_sha != prev_sha:
                parts.append(field)
        if cur_arm.get("operator_acceptance") != prev_arm.get("operator_acceptance"):
            parts.append("operator acceptance")
        if parts:
            changes.append(f"{arm}: updated {', '.join(parts)}.")
    if (current.get("base_bindings") or {}).get("sha256") != (previous.get("base_bindings") or {}).get("sha256"):
        changes.append("Updated robot base-to-board bindings.")
    if current.get("working_reference_policy") != previous.get("working_reference_policy"):
        if current.get("working_reference_policy"):
            changes.append("Adopted fixed base mounts as working reference.")
    if (current.get("pro_board_reference") or {}).get("sha256") != (previous.get("pro_board_reference") or {}).get("sha256"):
        changes.append("Added/updated PRO board bridge reference.")
    cur_oak = current.get("overview_camera") or {}
    prev_oak = previous.get("overview_camera") or {}
    oak_diff = [
        k for k in ("extrinsics", "relative_fit", "factory_intrinsics", "simulation_optics", "camera_info")
        if (cur_oak.get(k) or {}).get("sha256") != (prev_oak.get(k) or {}).get("sha256")
    ]
    if oak_diff:
        changes.append(f"Overview OAK4 camera: updated {', '.join(oak_diff)}.")
    if (current.get("named_poses") or {}).get("sha256") != (previous.get("named_poses") or {}).get("sha256"):
        changes.append("Updated named joint poses.")
    if not changes:
        changes.append("Metadata or policy update without artifact hash changes.")
    return changes


def load_profile_history(config_dir, active_profile_id=None):
    calibration_dir = Path(config_dir) / "calibration"
    if not calibration_dir.is_dir():
        return []
    profiles = {}
    for path in calibration_dir.glob("*/profile.json"):
        data = read_json(path)
        pid = data.get("profile_id") or path.parent.name
        if isinstance(data, dict) and data.get("kind") == "hardware":
            profiles[pid] = (path, data)
    entries = []
    for pid, (path, data) in profiles.items():
        prev_id = data.get("previous_profile")
        prev_data = profiles[prev_id][1] if prev_id in profiles else None
        entries.append(dict(
            profile_id=pid,
            created_at=str(data.get("created_at") or ""),
            previous_profile=prev_id,
            application=data.get("application") or "",
            working_reference_policy=data.get("working_reference_policy"),
            current=(pid == active_profile_id),
            changes_vs_previous=_profile_changes(data, prev_data),
            path=str(path),
        ))
    entries.sort(key=lambda item: (item["created_at"], item["profile_id"]), reverse=True)
    return entries


def _latest_lightweight_cache(expected_files):
    cache_dir = Path.home() / ".cache/uwa_cell/lightweight_hardware_model"
    if not expected_files or not cache_dir.is_dir():
        return {}
    candidates = sorted(cache_dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    for cache_file in candidates[:12]:
        payload = read_json(cache_file)
        inputs = payload.get("inputs")
        sig = payload.get("signature")
        if not isinstance(inputs, dict) or not isinstance(sig, str) or not sig:
            continue
        if not all(inputs.get(str(path)) == sha for path, sha in expected_files.items()):
            continue
        try:
            if all(file_sha256(path) == sha for path, sha in inputs.items()):
                return payload
        except OSError:
            continue
    return {}


def _trajectory_catalog_signatures(runs_dir, model_signature=None):
    index = read_json(Path(runs_dir) / "trajectory-catalog/index.json")
    programs = index.get("programs") if isinstance(index, dict) else None
    if not isinstance(programs, dict):
        return None, None, None
    best_ts = ""
    best_model = None
    best_checker = None
    for phases in programs.values():
        if not isinstance(phases, dict):
            continue
        for items in phases.values():
            if not isinstance(items, list):
                continue
            for item in items:
                if not isinstance(item, dict):
                    continue
                scope = (item.get("context") or {}).get("clearance_scope") or {}
                model = scope.get("model")
                checker = scope.get("checker")
                ts = str(item.get("completed_at") or "")
                if (isinstance(model, str) and model and (not model_signature or model == model_signature)
                        and (best_model is None or ts >= best_ts)):
                    best_ts = ts
                    best_model = model
                    best_checker = checker if isinstance(checker, str) else None
    if best_model:
        return best_model, best_checker, "trajectory_catalog"
    return None, None, None


ACTIVE_STATUS_RE = re.compile(r"(?:^|\*\*|\s)status\s*:?\*?\*?\s*.*\b(in arbeit|aktiv|laufend|running)\b", re.IGNORECASE)
CLOSED_STATUS_RE = re.compile(r"\b(abgeschlossen|freigegeben|erledigt|completed|done)\b", re.IGNORECASE)


def active_work_claims(repo, *, exclude_files=("cell-registry-20261201.md", "cell-registry-acp-fix-20261202.md")):
    work_dir = Path(repo) / "work"
    claims = []
    if not work_dir.is_dir():
        return claims
    for path in sorted(work_dir.glob("*.md")):
        if path.name in exclude_files:
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except OSError:
            continue
        lines = text.splitlines()
        head_lines = lines[:25]
        head_text = "\n".join(head_lines).replace("**", "")
        is_closed = bool(CLOSED_STATUS_RE.search(head_text))
        is_active = any(ACTIVE_STATUS_RE.search(line.replace("**", "")) for line in lines[:15])
        if not is_active or is_closed:
            continue
        files = []
        for match in CLAIM_PATH_RE.findall(text):
            if "*" in match or "?" in match:
                continue
            if "/" in match and not match.startswith(("http", "setup/")):
                files.append(match)
        claims.append(dict(work_file=f"work/{path.name}", files=sorted(set(files))))
    return claims


def read_n100_todos(repo):
    path = Path(repo) / "docs/n100_protection_todos.md"
    if not path.is_file():
        return []
    todos = []
    current = None
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if line.startswith("### "):
            if current:
                todos.append(current)
            current = dict(title=line[4:].strip(), details=[], source="docs/n100_protection_todos.md")
        elif current and line.startswith("- "):
            current["details"].append(line[2:].strip())
    if current:
        todos.append(current)
    return todos


def append_n100_todos(repo, asset_id, job_id, todos):
    items = [str(item).strip() for item in (todos or []) if str(item).strip()]
    if not items:
        return []
    path = Path(repo) / "docs/n100_protection_todos.md"
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("# N100 Protection & Safety Maintenance TODOs\n\n## Open TODOs\n\n", encoding="utf-8")
    existing = path.read_text(encoding="utf-8")
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    lines = [f"### [{stamp}] {asset_id} (job {job_id[:8]})"]
    for item in items:
        lines.append(f"- [ ] {item}")
    addition = "\n".join(lines) + "\n\n"
    path.write_text(existing.rstrip() + "\n\n" + addition, encoding="utf-8")
    return items


class CellRegistry:
    """Read-only revision, compatibility, and N100 status aggregator for the UWA cell."""

    def __init__(self, storage_dir, runs_dir, *, repo=REPO, workspace=WORKSPACE,
                 live_config=None, n100_probe=None, agent_manager=None):
        self.storage_dir = Path(storage_dir).resolve()
        self.runs_dir = Path(runs_dir).resolve()
        self.repo = Path(repo).resolve()
        self.workspace = Path(workspace).resolve()
        self.live_config = Path(live_config).resolve() if live_config else None
        self.n100_probe = n100_probe
        self.agent_manager = agent_manager
        self.storage_dir.mkdir(parents=True, exist_ok=True)
        self.verifications_dir = self.storage_dir / "verifications"
        self.verifications_dir.mkdir(parents=True, exist_ok=True)
        self.n100_status_path = self.storage_dir / "n100-status.json"

    def _desc_dir(self):
        return self.repo / "uwa_cell_description"

    def _active_layout_paths(self):
        config_dir = self._desc_dir() / "config"
        calibrated = config_dir / "cell_layout_calibrated.yaml"
        nominal = config_dir / "cell_layout.yaml"
        selected = calibrated if calibrated.is_file() else nominal
        files = {}
        base_layout = nominal if nominal.is_file() else None
        profile_path = None
        geometry_path = None
        raw = {}
        if selected.is_file():
            raw = yaml.safe_load(selected.read_text(encoding="utf-8")) or {}
            files[selected] = file_sha256(selected)
            if "base_layout" in raw:
                base_layout = _resolve_relative(selected.parent, raw.get("base_layout")) or base_layout
            else:
                base_layout = selected
            profile_path = _resolve_relative(selected.parent, raw.get("calibration_profile"))
            geometry_path = _resolve_relative(selected.parent, raw.get("physical_geometry"))
        if base_layout and base_layout.is_file():
            files[base_layout] = file_sha256(base_layout)
        if profile_path and profile_path.is_file():
            files[profile_path] = file_sha256(profile_path)
        if geometry_path and geometry_path.is_file():
            files[geometry_path] = file_sha256(geometry_path)
        urdf_xacro = self._desc_dir() / "urdf/cell.urdf.xacro"
        if urdf_xacro.is_file():
            files[urdf_xacro] = file_sha256(urdf_xacro)
        return dict(
            config_dir=config_dir,
            selected_layout=selected if selected.is_file() else None,
            base_layout=base_layout,
            profile_path=profile_path,
            geometry_path=geometry_path,
            urdf_xacro=urdf_xacro if urdf_xacro.is_file() else None,
            file_hashes=files,
        )

    def _git_info(self):
        if not (self.repo / ".git").exists():
            return dict(head_commit=None, head_short=None, dirty_description_files=[], git_changes=[])
        head = subprocess.run(
            ["git", "-C", str(self.repo), "rev-parse", "HEAD"],
            text=True, capture_output=True, timeout=5, check=False,
        )
        head_commit = head.stdout.strip() if head.returncode == 0 else None
        status = subprocess.run(
            ["git", "-C", str(self.repo), "status", "--porcelain", "--", "uwa_cell_description"],
            text=True, capture_output=True, timeout=5, check=False,
        )
        dirty = [line[3:].strip() for line in status.stdout.splitlines() if line.strip()] if status.returncode == 0 else []
        log = subprocess.run(
            ["git", "-C", str(self.repo), "log", "-n", "10", "--format=%H%x1f%h%x1f%ad%x1f%s",
             "--date=short", "--", "uwa_cell_description/config", "uwa_cell_description/urdf", "uwa_cell_description/assets"],
            text=True, capture_output=True, timeout=5, check=False,
        )
        changes = []
        if log.returncode == 0:
            for line in log.stdout.splitlines():
                parts = line.split("\x1f")
                if len(parts) == 4:
                    changes.append(dict(sha=parts[0], short=parts[1], date=parts[2], subject=parts[3]))
        return dict(
            head_commit=head_commit,
            head_short=short_hash(head_commit, 7),
            dirty_description_files=dirty,
            git_changes=changes,
        )

    def revision_summary(self):
        paths = self._active_layout_paths()
        rev_input = {
            str(path.relative_to(self.repo)) if path.is_relative_to(self.repo) else str(path): sha
            for path, sha in paths["file_hashes"].items()
        }
        revision_hash = hashlib.sha256(json.dumps(rev_input, sort_keys=True).encode()).hexdigest()
        profile_data = read_json(paths["profile_path"]) if paths["profile_path"] else {}
        geometry_data = read_json(paths["geometry_path"]) if paths["geometry_path"] else {}
        base_data = yaml.safe_load(paths["base_layout"].read_text(encoding="utf-8")) if paths["base_layout"] else {}
        urdf_text = paths["urdf_xacro"].read_text(encoding="utf-8") if paths["urdf_xacro"] else ""
        active_profile_id = profile_data.get("profile_id")

        cache_inputs = {str(path): sha for path, sha in paths["file_hashes"].items()}
        cache = _latest_lightweight_cache(cache_inputs)
        model_sig = cache.get("signature")
        binding = cache.get("binding")
        sig_source = "lightweight_cache" if model_sig else None
        _, checker_sig, _ = _trajectory_catalog_signatures(self.runs_dir, model_sig)
        collision_fingerprint = None
        if cache.get("robot_urdf") and cache.get("srdf_text"):
            try:
                collision_fingerprint = cell_registry_geometry.collision_fingerprint(
                    cache["robot_urdf"], cache["srdf_text"])
            except (OSError, ValueError, KeyError, ET.ParseError):
                pass

        revisions = load_profile_history(paths["config_dir"], active_profile_id=active_profile_id)
        git = self._git_info()
        mount_in_urdf = "right_table_mount/assembly.dae" in urdf_text
        active_scene_objects = [
            item for item in (base_data.get("scene_objects") or [])
            if isinstance(item, dict) and item.get("enabled", True)
        ]

        return dict(
            revision_id=revision_hash[:12],
            revision_sha256=revision_hash,
            layout_file=(
                str(paths["selected_layout"].relative_to(self.repo))
                if paths["selected_layout"] and paths["selected_layout"].is_relative_to(self.repo)
                else None
            ),
            base_layout_file=(
                str(paths["base_layout"].relative_to(self.repo))
                if paths["base_layout"] and paths["base_layout"].is_relative_to(self.repo)
                else None
            ),
            active_profile_id=active_profile_id,
            active_profile_created_at=profile_data.get("created_at"),
            active_profile_application=profile_data.get("application"),
            physical_geometry_status=geometry_data.get("status"),
            camera_support_radial_inflation_m=geometry_data.get("camera_support_radial_inflation_m"),
            right_table_mount_in_urdf=mount_in_urdf,
            model_signature=model_sig,
            model_signature_short=short_hash(model_sig),
            model_signature_source=sig_source,
            hardware_binding=binding,
            collision_fingerprint=collision_fingerprint,
            checker_identity=checker_sig,
            checker_identity_short=short_hash(checker_sig),
            tracked_files=rev_input,
            scene_objects=active_scene_objects,
            revisions=revisions,
            **git,
        )

    def _latest_cached_n100_run_signature(self):
        best_ts = ""
        best_sig = None
        best_run = None
        for snap in self.runs_dir.glob("*/n100-snapshot.json"):
            data = read_json(snap)
            sig = data.get("model_signature")
            ts = str(data.get("assembled_wall_time_s") or data.get("recorded_at") or "")
            if isinstance(sig, str) and sig and ts >= best_ts:
                best_ts = ts
                best_sig = sig
                best_run = snap.parent.name
        return best_sig, best_run

    def n100_status(self, current_model_signature=None, current_fingerprint=None):
        cached = read_json(self.n100_status_path)
        sig = cached.get("model_signature")
        source = cached.get("source")
        checked_at = cached.get("checked_at")
        error = cached.get("error")
        run_id = cached.get("run_id")
        remote_fingerprint = cached.get("collision_fingerprint")
        if not sig and not error:
            snap_sig, snap_run = self._latest_cached_n100_run_signature()
            if snap_sig:
                sig = snap_sig
                source = "run_snapshot"
                run_id = snap_run
        if error:
            match_state = "error"
        elif not sig:
            match_state = "not_checked"
        elif source == "run_snapshot":
            match_state = "snapshot"
        elif current_fingerprint and remote_fingerprint:
            if current_fingerprint != remote_fingerprint:
                match_state = "mismatch"
            else:
                match_state = "match" if sig == current_model_signature else "geometry_match"
        elif current_model_signature and sig == current_model_signature:
            match_state = "match"
        elif current_model_signature:
            match_state = "mismatch"
        else:
            match_state = "known"
        return dict(
            state=match_state,
            model_signature=sig,
            model_signature_short=short_hash(sig),
            checked_at=checked_at,
            source=source or "none",
            run_id=run_id,
            error=error,
            collision_comparison_error=cached.get("collision_comparison_error"),
            collision_data_available=cached.get("collision_data_available"),
            unavailable_arms=cached.get("unavailable_arms", []),
            todos=read_n100_todos(self.repo),
        )

    def refresh_n100_status(self):
        revision = self.revision_summary()
        current_sig = revision.get("model_signature")
        current_fingerprint = revision.get("collision_fingerprint")
        checked_at = utc_now()
        if self.n100_probe is not None:
            try:
                probe = self.n100_probe()
                payload = dict(
                    model_signature=probe.get("model_signature"),
                    source=probe.get("source", "n100_live"),
                    checked_at=checked_at,
                    error=probe.get("error"),
                )
            except Exception as exc:
                payload = dict(model_signature=None, source="n100_live", checked_at=checked_at, error=str(exc))
            write_json(self.n100_status_path, payload)
            return self.n100_status(current_sig, current_fingerprint)

        ssh_config = self.workspace / "setup/n100/ssh_config"
        runtime = Path(os.environ.get("UWA_MINIMAL_RUNTIME", ""))
        error = None
        if not ssh_config.is_file():
            error = "N100 SSH configuration (setup/n100/ssh_config) not found on this workstation."
        elif not runtime.is_absolute():
            error = "Set UWA_MINIMAL_RUNTIME to the absolute path of the active N100 protection runtime."
        if error:
            payload = dict(
                model_signature=None,
                source="n100_live",
                checked_at=checked_at,
                error=error,
            )
            write_json(self.n100_status_path, payload)
            return self.n100_status(current_sig, current_fingerprint)

        remote_command = shlex.join(["bash", str(runtime / "protection.sh"), "status", "--mode", "hardware"])
        last_err = "Could not query N100 minimal protection status."
        for host_alias in ("uwa-n100-robot-lan", "uwa-n100"):
            cmd = [
                "/usr/bin/ssh", "-F", str(ssh_config),
                "-o", "ConnectTimeout=5", "-o", "BatchMode=yes",
                host_alias, remote_command,
            ]
            try:
                proc = subprocess.run(cmd, text=True, capture_output=True, timeout=10, check=False)
            except (OSError, subprocess.SubprocessError) as exc:
                last_err = str(exc)
                continue
            if proc.returncode == 0 and proc.stdout.strip():
                try:
                    data = json.loads(proc.stdout.strip().splitlines()[-1])
                except ValueError:
                    data = None
                if not isinstance(data, dict):
                    last_err = f"Unexpected N100 status response from {host_alias}."
                    continue
                sig = None
                for status in (data.get("detail"), data, data.get("status")):
                    if isinstance(status, dict):
                        candidate = status.get("model_signature")
                        if isinstance(candidate, str) and candidate.strip():
                            sig = candidate.strip()
                            break
                detail = data.get("detail")
                detail = detail if isinstance(detail, dict) else data
                unavailable_arms = detail.get("unavailable_arms")
                payload = dict(
                    model_signature=sig,
                    source=f"n100_ssh:{host_alias}",
                    checked_at=checked_at,
                    error=None if sig else (data.get("error") or "N100 protection did not report model_signature."),
                    collision_data_available=detail.get("collision_data_available"),
                    unavailable_arms=[arm for arm in unavailable_arms if isinstance(arm, str)]
                    if isinstance(unavailable_arms, list) else [],
                )
                if sig and current_fingerprint:
                    self._compare_n100_geometry(payload, cmd[:-1], runtime, sig)
                write_json(self.n100_status_path, payload)
                return self.n100_status(current_sig, current_fingerprint)
            stderr = proc.stderr.strip() or proc.stdout.strip()
            if stderr:
                last_err = f"{host_alias}: {stderr.splitlines()[-1]}"

        write_json(self.n100_status_path, dict(
            model_signature=None, source="n100_ssh", checked_at=checked_at, error=last_err,
        ))
        return self.n100_status(current_sig, current_fingerprint)

    @staticmethod
    def _compare_n100_geometry(payload, ssh, runtime, reported_signature):
        source = Path(cell_registry_geometry.__file__).read_text(encoding="utf-8")
        remote = shlex.join(["python3", "-c", source,
                             str(runtime / "prepared-protection/model-config.json"), reported_signature])
        try:
            proc = subprocess.run([*ssh, remote], text=True, capture_output=True, timeout=10, check=False)
        except (OSError, subprocess.SubprocessError):
            proc = None
        fingerprint = proc.stdout.strip() if proc and proc.returncode == 0 else ""
        if re.fullmatch(r"[a-f0-9]{64}", fingerprint):
            payload["collision_fingerprint"] = fingerprint
        else:
            payload["collision_comparison_error"] = "Could not verify the mounted N100 collision geometry."

    def _verification_path(self, asset_id):
        return self.verifications_dir / f"{safe_asset_filename(asset_id)}.json"

    def read_verification(self, asset_id):
        return read_json(self._verification_path(asset_id))

    def save_verification(self, asset_id, payload):
        write_json(self._verification_path(asset_id), payload)

    def delete_verification(self, asset_id):
        self._verification_path(asset_id).unlink(missing_ok=True)

    @staticmethod
    def _dimension_findings(asset_dir, manifest):
        phys_path = asset_dir / "physical_dimensions.json"
        if not phys_path.is_file():
            return [], None
        phys = read_json(phys_path)
        findings = []
        dims_m = manifest.get("dimensions_m")
        length_m = phys.get("length_m")
        width_range = phys.get("width_range_m")
        height_range = phys.get("rim_height_range_m")
        if isinstance(dims_m, list) and len(dims_m) == 3 and isinstance(length_m, (int, float)):
            model_mm = sorted(round(v * 1000, 1) for v in dims_m)
            meas_parts = [round(length_m * 1000, 1)]
            if isinstance(width_range, list) and len(width_range) == 2:
                meas_parts.append(round(sum(width_range) * 500, 1))
            if isinstance(height_range, list) and len(height_range) == 2:
                meas_parts.append(round(sum(height_range) * 500, 1))
            if len(meas_parts) == 3:
                meas_sorted = sorted(meas_parts)
                diffs = [abs(a - b) for a, b in zip(model_mm, meas_sorted)]
                if max(diffs) > 5.0:
                    findings.append(
                        f"Manifest dimensions ({'×'.join(str(x) for x in model_mm)} mm) differ from "
                        f"measured physical_dimensions.json ({'×'.join(str(x) for x in meas_sorted)} mm; "
                        f"max diff {max(diffs):.1f} mm)."
                    )
        return findings, phys

    def _scaled_carton_findings(self, manifest_path, manifest, phys, scene_entries):
        if (manifest.get("asset_id") != SCALED_CARTON_ASSET
                or not str(manifest.get("use", "")).startswith("visual_only")
                or not isinstance(phys, dict)):
            return []
        config_path = self.repo / "uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml"
        try:
            config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            return []
        if (not isinstance(config, dict) or config.get("measured_carton") is not True
                or not any(item.get("id") == config.get("object_id") for item in scene_entries)):
            return []

        def dimensions_text(dimensions):
            return " × ".join(f"{value * 1000:.1f}" for value in dimensions) + " mm"

        length, widths, heights = phys["length_m"], phys["width_range_m"], phys["rim_height_range_m"]
        nominal = [length, sum(widths) / 2, max(heights)]
        outer = [length, max(widths), max(heights)]
        return [
            f"Static cell visual uses the source mesh at {dimensions_text(manifest['dimensions_m'])}.",
            f"The 1:1 Gazebo drawing program uses measured task dimensions {dimensions_text(nominal)} "
            f"and scales the carton visual and collision shell to {dimensions_text(outer)}.",
        ]

    def _repo_asset_entries(self, revision, jobs_by_asset):
        assets_dir = self._desc_dir() / "assets"
        if not assets_dir.is_dir():
            return []
        scene_by_asset = {}
        for item in revision.get("scene_objects") or []:
            scene_by_asset.setdefault(item.get("asset"), []).append(item)
        urdf_path = self._desc_dir() / "urdf/cell.urdf.xacro"
        urdf_text = urdf_path.read_text(encoding="utf-8") if urdf_path.is_file() else ""

        rows = []
        for directory in sorted(p for p in assets_dir.iterdir() if p.is_dir()):
            asset_id = directory.name
            manifest_path = directory / "asset.json"
            alt_manifest_path = directory / "manifest.json"
            manifest = {}
            manifest_kind = None
            if manifest_path.is_file():
                manifest = read_json(manifest_path)
                manifest_kind = "asset.json"
            elif alt_manifest_path.is_file():
                manifest = read_json(alt_manifest_path)
                manifest_kind = "manifest.json"

            findings = []
            integrity_errors = []
            if not manifest_kind:
                mesh_files = [p.name for p in sorted(directory.iterdir()) if p.is_file()]
                findings.append(f"No asset.json manifest ({len(mesh_files)} file(s): {', '.join(mesh_files[:4])}).")
            else:
                for field, base in (("files", directory), ("repo_files", self.repo)):
                    files = manifest.get(field, {})
                    if not isinstance(files, dict):
                        integrity_errors.append(f"Invalid {field} map in {manifest_kind}.")
                        continue
                    for rel_name, expected_sha in files.items():
                        rel_path = Path(rel_name)
                        target = (base / rel_path).resolve()
                        if rel_path.is_absolute() or ".." in rel_path.parts or not target.is_relative_to(base):
                            integrity_errors.append(f"Unsafe relative path in manifest: {rel_name}")
                            continue
                        try:
                            if file_sha256(target) != expected_sha:
                                integrity_errors.append(f"SHA-256 mismatch: {rel_name}")
                        except OSError:
                            integrity_errors.append(f"Unreadable file: {rel_name}")
                findings.extend(integrity_errors)

            ref_pose = manifest.get("reference_pose") if isinstance(manifest.get("reference_pose"), dict) else None
            anchor_frame = ref_pose.get("frame") if ref_pose else None
            anchor_ok = True
            scene_entries = scene_by_asset.get(asset_id, [])
            if anchor_frame and anchor_frame not in VALID_ANCHORS:
                anchor_ok = False
                findings.append(f"Unknown reference anchor frame: {anchor_frame}.")
            for scene_entry in scene_entries:
                eff_anchor = scene_entry.get("anchor_frame") or anchor_frame
                if eff_anchor and eff_anchor not in VALID_ANCHORS:
                    anchor_ok = False
                    findings.append(f"Scene object {scene_entry.get('id')} uses invalid anchor {eff_anchor}.")

            dim_findings, phys_dims = self._dimension_findings(directory, manifest)

            in_urdf = f"assets/{asset_id}/" in urdf_text
            use_mode = manifest.get("use") or ("urdf_visual_mount" if in_urdf else "unclassified")
            scope_note = manifest.get("scope_note")
            known_use = (
                bool(manifest.get("files") or manifest.get("repo_files"))
                and isinstance(scope_note, str) and bool(scope_note)
                and (str(use_mode).startswith("visual_only")
                     or use_mode in {"cell_model_reference", "registered_tool"}
                     or (use_mode == "urdf_visual_mount" and in_urdf))
            )
            is_visual_only = str(use_mode).startswith("visual_only")
            quality_status = (manifest.get("quality") or {}).get("status")
            verification = self.read_verification(asset_id)
            scaled_findings = []
            if (asset_id == SCALED_CARTON_ASSET and dim_findings and not integrity_errors and anchor_ok
                    and manifest_kind == "asset.json" and (verification or {}).get("compatible") is not False):
                scaled_findings = self._scaled_carton_findings(manifest_path, manifest, phys_dims, scene_entries)
            findings.extend(scaled_findings or dim_findings)
            verified_current = bool(
                verification
                and verification.get("compatible") is True
                and verification.get("cell_revision_id") == revision["revision_id"]
                and (not revision.get("model_signature")
                     or not verification.get("model_signature")
                     or verification.get("model_signature") == revision["model_signature"])
            )

            if integrity_errors or not anchor_ok:
                compat = "incompatible"
            elif scaled_findings:
                compat = "compatible"
            elif (known_use or verified_current) and not dim_findings:
                compat = "compatible"
                if scope_note:
                    findings.append(scope_note)
            elif dim_findings or not manifest_kind:
                compat = "needs_check"
            elif is_visual_only and not verification:
                compat = "visual_only"
            elif verification and verification.get("cell_revision_id") != revision["revision_id"]:
                compat = "needs_check"
                findings.append(
                    f"Previously checked for cell revision {verification.get('cell_revision_id')} "
                    f"(current is {revision['revision_id']})."
                )
            elif verification and verification.get("compatible") is False:
                compat = "incompatible"
                if verification.get("summary"):
                    findings.append(verification["summary"])
            else:
                compat = "needs_check"

            if not findings and compat == "visual_only":
                findings.append("Integrity OK; visual-only asset (not qualified as planning obstacle).")
            elif not findings and compat == "needs_check":
                findings.append(f"Not yet checked against current cell revision {revision['revision_id']}.")

            job = jobs_by_asset.get(asset_id)
            rows.append(dict(
                id=asset_id,
                kind="repo_asset",
                name=manifest.get("title") or asset_id,
                asset_id=asset_id,
                path=f"uwa_cell_description/assets/{asset_id}",
                manifest_kind=manifest_kind,
                use=use_mode,
                quality_status=quality_status,
                anchor_frame=anchor_frame,
                in_scene_layout=bool(scene_entries),
                in_urdf=in_urdf,
                dimensions_m=manifest.get("dimensions_m"),
                physical_dimensions=phys_dims,
                integrity_ok=not integrity_errors,
                compatibility=compat,
                findings=findings,
                verification=verification or None,
                verified_revision_id=(verification or {}).get("cell_revision_id"),
                agent_job=job,
                check_allowed=True,
            ))
        return rows

    def _scan_asset_entries(self, revision, jobs_by_asset):
        scans_dir = self.runs_dir / "object-scans"
        if not scans_dir.is_dir():
            return []
        rows = []
        for session_path in sorted(scans_dir.glob("*/session.json")):
            data = read_json(session_path)
            scan_id = data.get("id") or session_path.parent.name
            asset_id = f"scan:{scan_id}"
            asset = data.get("asset")
            photos = [
                photo for group in (data.get("captures") or [])
                for photo in (group.get("files") or []) if "image_path" in photo
            ]
            findings = []
            if not photos:
                findings.append("No captured images yet.")
            if not data.get("coverage"):
                findings.append("Coverage assessment pending.")
            if asset is None:
                findings.append("No published Asset Library draft yet.")
            elif not asset.get("manipulation_approved"):
                findings.append("Published photo or model draft. Physical manipulation qualification is pending.")
                if summary := (data.get("coverage") or {}).get("summary"):
                    findings.append(summary)

            verification = self.read_verification(asset_id)
            verified_current = bool(
                verification
                and verification.get("compatible") is True
                and verification.get("cell_revision_id") == revision["revision_id"]
            )
            if verified_current:
                compat = "compatible"
            elif asset is None or not photos:
                compat = "needs_check"
            else:
                compat = "draft"
                if verification and verification.get("cell_revision_id") != revision["revision_id"]:
                    findings.append(
                        f"Previously checked for cell revision {verification.get('cell_revision_id')} "
                        f"(current is {revision['revision_id']})."
                    )

            rows.append(dict(
                id=asset_id,
                kind="object_scan",
                scan_id=scan_id,
                name=data.get("name") or scan_id,
                description=data.get("description") or "",
                path=f"object-scans/{scan_id}",
                use="scan_draft" if asset else "scan_in_progress",
                quality_status=(asset or {}).get("status") or data.get("status"),
                photo_count=len(photos),
                has_draft=asset is not None,
                manipulation_approved=bool((asset or {}).get("manipulation_approved")),
                compatibility=compat,
                findings=findings,
                verification=verification or None,
                verified_revision_id=(verification or {}).get("cell_revision_id"),
                agent_job=jobs_by_asset.get(asset_id),
                check_allowed=True,
            ))
        return rows

    def collect_programs(self, revision, jobs_by_phase=None):
        current_sig = revision.get("model_signature")
        checker_sig = revision.get("checker_identity")
        catalog = TrajectoryCatalog(self.runs_dir / "trajectory-catalog")
        index_path = self.runs_dir / "trajectory-catalog/index.json"
        index = read_json(index_path)
        catalog_programs = index.get("programs") if isinstance(index, dict) else {}
        if not isinstance(catalog_programs, dict):
            catalog_programs = {}

        entries = []
        for prog_id, phases in sorted(catalog_programs.items()):
            if not isinstance(phases, dict):
                continue
            for phase_name, records in sorted(phases.items()):
                if not isinstance(records, list):
                    continue
                total = len(records)
                same_model = 0
                sigs = set()
                checkers = set()
                for record in records:
                    if not isinstance(record, dict):
                        continue
                    scope = (record.get("context") or {}).get("clearance_scope") or {}
                    msig = scope.get("model")
                    csig = scope.get("checker")
                    if isinstance(msig, str) and msig:
                        sigs.add(msig[:12])
                    if isinstance(csig, str) and csig:
                        checkers.add(csig[:12])
                    if current_sig and msig == current_sig:
                        same_model += 1
                matching = (len(catalog.candidates(prog_id, phase_name, model_signature=current_sig))
                            if same_model else 0)
                outdated = total - same_model
                unverified = max(0, same_model - matching)
                if total == 0:
                    compat = "empty"
                elif not current_sig:
                    compat = "needs_check"
                elif unverified:
                    compat = "partial" if matching else "needs_check"
                elif matching:
                    compat = "compatible"
                else:
                    compat = "outdated"
                phase_id = f"{prog_id}:{phase_name}"
                name, info = PROGRAM_INFO.get(prog_id, (prog_id, ()))
                entries.append(dict(
                    id=phase_id,
                    name=name,
                    kind=PROGRAM_PHASE,
                    program=prog_id,
                    phase=phase_name,
                    info=[*info, PHASE_INFO.get(phase_name, f"Catalog phase: {phase_name}.")],
                    total_entries=total,
                    matching_current=matching,
                    outdated_entries=outdated,
                    unverified_entries=unverified,
                    signatures=sorted(sigs),
                    checkers=sorted(checkers),
                    compatibility=compat,
                    agent_job=(jobs_by_phase or {}).get(phase_id),
                ))
        return dict(
            published_references=self._published_references(current_sig),
            current_model_signature=current_sig,
            current_model_signature_short=short_hash(current_sig),
            current_checker_identity_short=short_hash(checker_sig),
            catalog_entries=entries,
        )

    def _published_references(self, current_signature):
        rows = []
        if drawing := preferred_drawing_reference(workspace=self.workspace):
            root, proof = drawing
            hashes = proof.get("controller_files") or {}
            try:
                valid = bool(hashes) and all(
                    Path(name).name == name
                    and file_sha256(root / "hardware_0p1" / f"{name}.json") == digest
                    for name, digest in hashes.items()
                )
            except OSError:
                valid = False
            matching = current_signature and proof.get("model_signature") == current_signature
            rows.append(dict(name="Turn and draw held carton", href="/model-previews/carton",
                             compatibility="compatible" if valid and matching else "needs_check",
                             info=f"{len(hashes)} controller phases · {proof['total_duration_s']:.3f} s · "
                                  "published offline drawing reference"))
        if wood := checked_wood_plan(workspace=self.workspace):
            _, metadata = wood
            rows.append(dict(name="Wood frame assembly", href="/model-previews/wood-frame",
                             compatibility="compatible",
                             info=f"{metadata['phases']} phases · {metadata['duration_s']:.3f} s · "
                                  "verified model plan"))
        return rows

    def _scan_context(self, scan_id):
        directory = self.runs_dir / "object-scans" / scan_id
        session = read_json(directory / "session.json")
        details = dict(session=session)
        asset = session.get("asset") or {}
        artifacts = session.get("artifacts") or {}
        url_prefix = f"/api/scans/{scan_id}/files/"
        for file in asset.get("files") or []:
            url = file.get("url")
            if not isinstance(url, str) or not (url.startswith(url_prefix) and url.endswith("/scan-manifest.json")):
                continue
            relative = artifacts.get(url.removeprefix(url_prefix))
            if isinstance(relative, str):
                path = (directory / relative).resolve()
                if path.is_relative_to(directory.resolve() / "published") and path.is_file():
                    details["scan-manifest.json"] = read_json(path)
                    break
        return details

    def build_context_bundle(self, asset_id, *, program=False):
        revision = self.revision_summary()
        if program:
            return self._program_context_bundle(asset_id, revision)
        assets = self._repo_asset_entries(revision, {}) + self._scan_asset_entries(revision, {})
        asset = next((item for item in assets if item["id"] == asset_id), None)
        if asset is None:
            raise FileNotFoundError(f"Asset '{asset_id}' not found in Cell Registry.")
        extra = {}
        if asset["kind"] == "repo_asset":
            asset_dir = self._desc_dir() / "assets" / asset["asset_id"]
            for candidate in ("asset.json", "manifest.json", "physical_dimensions.json", "properties.json"):
                fp = asset_dir / candidate
                if fp.is_file():
                    extra[candidate] = read_json(fp)
            extra["files_on_disk"] = sorted(
                str(p.relative_to(asset_dir)) for p in asset_dir.rglob("*") if p.is_file()
            )
        else:
            extra = self._scan_context(asset["scan_id"])
        return dict(
            generated_at=utc_now(),
            asset=asset,
            asset_details=extra,
            cell_revision=revision,
            n100_status=self.n100_status(revision.get("model_signature"), revision.get("collision_fingerprint")),
            programs=self.collect_programs(revision),
            active_work_claims=active_work_claims(self.repo),
        )

    def _program_context_bundle(self, phase_id, revision):
        entries = self.collect_programs(revision)["catalog_entries"]
        row = next((item for item in entries if item["id"] == phase_id), None)
        if row is None:
            raise FileNotFoundError(f"Program phase '{phase_id}' not found in Cell Registry.")

        catalog = TrajectoryCatalog(self.runs_dir / "trajectory-catalog")
        candidates = catalog.candidates(row["program"], row["phase"])
        current_model = revision.get("model_signature")
        current_checker = revision.get("checker_identity")
        evidence = []
        for candidate in candidates:
            scope = (candidate.get("context") or {}).get("clearance_scope") or {}
            evidence.append(dict(
                run_id=candidate["run_id"],
                status=candidate["status"],
                model_signature=scope.get("model"),
                checker_identity=scope.get("checker"),
                matches_active_scope=bool(current_model and scope.get("model") == current_model
                                          and (not current_checker or scope.get("checker") == current_checker)),
            ))
        findings = [
            f"{row['matching_current']} of {row['total_entries']} catalog entries match the active model/checker scope.",
            f"{len(evidence)} saved references passed source and controller data integrity checks.",
        ]
        return dict(
            generated_at=utc_now(),
            program=dict(row, name=f"{row['name']} · {row['phase']}", findings=findings),
            evidence=evidence,
            cell_revision=revision,
            n100_status=self.n100_status(current_model, revision.get("collision_fingerprint")),
            active_work_claims=active_work_claims(self.repo),
        )

    def overview(self):
        revision = self.revision_summary()
        jobs = self.agent_manager.list_jobs() if self.agent_manager else []
        jobs_by_asset = {}
        jobs_by_phase = {}
        for job in jobs:
            # Jobs are ordered newest-first.
            by_target = jobs_by_phase if job.get("asset_kind") == PROGRAM_PHASE else jobs_by_asset
            by_target.setdefault(job["asset_id"], job)
        assets = self._repo_asset_entries(revision, jobs_by_asset) + self._scan_asset_entries(revision, jobs_by_asset)
        needs_input_jobs = [job for job in jobs if job.get("status") == "needs_input"]
        return dict(
            generated_at=utc_now(),
            revision=revision,
            n100=self.n100_status(revision.get("model_signature"), revision.get("collision_fingerprint")),
            assets=assets,
            programs=self.collect_programs(revision, jobs_by_phase),
            jobs=jobs,
            needs_input_count=len(needs_input_jobs),
            active_work_claims=active_work_claims(self.repo),
        )
