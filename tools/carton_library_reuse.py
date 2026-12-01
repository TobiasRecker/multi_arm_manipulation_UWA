"""Admit completed Program Library plans to the local trajectory catalog."""

import argparse
import json
from pathlib import Path

from carton_trajectory_catalog import TrajectoryCatalog, source_file, trajectory_sha256


ENTRY_SOURCES = {"high": "high-plan/evidence.json", "entry": "entry-plan/result.json"}
CONTACT_PHASES = {"SUPPORTED_CONTACT_HELD", "CARTON_LIFTED_AND_WEIGHED",
                  "CARTON_LIFTED_WEIGHING_UNAVAILABLE"}
DRAWING_PROGRAM = "carton-supported-simulation-v1"


def read(path):
    return json.loads(path.read_bytes())


def verified_groups(root, phase, bundle, motion, staged):
    name = f"review-{phase}.json"
    executed = root / "handoff/prepared" / name
    digest = source_file(executed)["sha256"]
    event, = (item for item in motion["events"] if item["phase"] == phase)
    command = event["command"]
    if (staged["files"][name] != digest or event["returncode"] != 0
            or command[command.index("--reviewed-sha256") + 1] != digest
            or command[command.index("--review-id") + 1] != motion["motion_review"]
            or "--execute" not in command
            or trajectory_sha256(read(executed)["groups"]) != trajectory_sha256(bundle["groups"])):
        raise ValueError(f"{phase}: completed controller groups differ from the local reference")


def real_approach(root, program):
    motion = read(root / "n100-motion-workflow.json")
    contact = read(root / "n100-contact-workflow.json")
    handoff = root / "handoff/prepared/stage-receipt.json"
    identity = source_file(handoff)["sha256"]
    if (motion["phase"] != "WAITING_VISUAL_REVIEW" or motion["execute"] is not True
            or contact["execute"] is not True or contact["success"] is not True
            or contact["phase"] not in CONTACT_PHASES or not contact.get("contact_review")
            or not motion["motion_review"] or contact["motion_review"] != motion["motion_review"]
            or contact["scene_session"] != motion["scene_session"]
            or any(item["program"]["id"] != program
                   or item["staged_approach"]["receipt_sha256"] != identity for item in (motion, contact))):
        raise ValueError("Matching executed motion and completed carton contact receipts required")
    high = motion
    if previous := motion.get("previous_motion_review"):
        high = read(root / "n100-initial-motion-workflow.json")
        if (high["phase"] != "STOPPED_NO_AUTOMATIC_RECOVERY" or high["execute"] is not True
                or high["motion_review"] != previous or previous == motion["motion_review"]
                or contact.get("previous_motion_review") != previous
                or high["scene_session"] != motion["scene_session"] or high["program"]["id"] != program
                or high["staged_approach"]["receipt_sha256"] != identity
                or any(item["phase"] == "entry" for item in high["events"])
                or not any(item["phase"] == "prepare_grippers" and item["returncode"] != 0
                           for item in high["events"])
                or [item for item in high["events"] if item["phase"] == "high"] !=
                   [item for item in motion["events"] if item["phase"] == "high"]):
            raise ValueError("Resumed entry does not match the original executed high approach")
    return {"high": high, "entry": motion}, read(handoff)


def approach_candidates(root, *, status, completed_at):
    plan = root / "plan"
    workflow = read(plan / "workflow.json")
    if (workflow["success"] is not True or workflow["execute"] is not False
            or workflow["phase"] != "OFFLINE_APPROACH_PREPARED"):
        raise ValueError("Complete offline carton preparation required")
    program = workflow["program"]["id"]
    real = real_approach(root, program) if status == "real_executed" else None
    for phase, evidence in ENTRY_SOURCES.items():
        path = plan / f"review-{phase}.json"
        bundle = read(path)
        bound_source = source_file(plan / evidence)
        if bundle["phase"] != phase or bundle["source_sha256"] != bound_source["sha256"]:
            raise ValueError(f"{phase}: the review is bound to different source evidence")
        if real:
            runs, staged = real
            verified_groups(root, phase, bundle, runs[phase], staged)
        proofs = [group["proof"] for group in bundle["groups"]]
        scope = dict(checker=bundle["checker"]["sha256"], model=bundle["model_signature"],
                     arms=[group["arms"] for group in bundle["groups"]],
                     pairs=[[(pair["arms"], pair["model_margin_m"], pair["reserve_policy"])
                             for pair in proof["pairs"]] for proof in proofs],
                     joint_limit=bundle["joint_limit_rad_s"], tcp_limit=bundle["tcp_limit_m_s"])
        clearance = min(proof["min_clearance_m"] - proof["model_margin_m"] for proof in proofs)
        yield program, phase, dict(run_id=root.name, status=status, completed_at=completed_at,
            groups=bundle["groups"], source=source_file(path), clearance_m=clearance,
            poses=[bundle["carton"]["world_pose"]],
            context=dict(run_directory=str(root), evidence=bound_source, clearance_scope=scope))


def reference_context(root, followup, qualified):
    context = {"run_directory": str(root)}
    if reference := qualified.get("reference_manifest"):
        manifest = (followup / reference["path"]).resolve(strict=True)
        if not manifest.is_relative_to(followup):
            raise ValueError("Air trial manifest must belong to the completed run")
        context["manifest"] = source_file(manifest)
        if context["manifest"]["sha256"] != reference["sha256"]:
            raise ValueError("Qualified air trial manifest changed")
    return context


def followup_candidate(root, completed_at, program):
    followup = root / "air-followup"
    command_plan = followup / "execution/plan.json"
    result = read(followup / "execution/result.json")
    source = source_file(command_plan)
    plan = read(command_plan)
    groups = plan["phases"]
    if (result.get("success") is not True or result.get("phase") != "CARTON_AIR_TRIAL_COMPLETED"
            or plan.get("kind") != "carton_air_demo" or result["plan_sha256"] != source["sha256"]
            or len(groups) != len(result["segments"])
            or any(segment.get("executed") is not True or segment["phase"] != group["phase"]
                   or segment["arms"] != group["arms"]
                   for segment, group in zip(result["segments"], groups, strict=True))):
        raise ValueError("Complete air trial controller receipts matching the plan required")
    return program, "followup", dict(run_id=root.name, status="real_executed",
        completed_at=completed_at, groups=groups, source=source,
        context=reference_context(root, followup, read(followup / "qualified.json")))


def record_offline_followup(catalog_path, root, completed_at):
    root = root.resolve(strict=True)
    followup = root / "air-followup"
    qualified = read(followup / "qualified.json")
    directory = followup / "result/output/qualified"
    proof_path = directory / "proof.json"
    source = source_file(proof_path)
    proof = read(proof_path)
    if (qualified["success"] is not True or qualified["executable"] is not False
            or qualified["proof_sha256"] != source["sha256"] or proof["success"] is not True
            or proof["robot_commands_sent"] is not False or proof["executable"] is not False):
        raise ValueError("Complete offline air sequence proof required")
    groups = []
    for summary in proof["phases"]:
        phase = summary["id"]
        path = directory / (phase + ".json")
        if not path.resolve(strict=True).is_relative_to(directory) or source_file(path)["sha256"] != proof["controller_files"][phase]:
            raise ValueError(f"{phase}: qualified controller file changed")
        group = read(path)
        trajectories = group["trajectories"]
        groups.append(dict(phase=phase, arms=sorted(trajectories), start=group["start"],
                           trajectories=trajectories, duration_s=group["duration_s"]))
    context = reference_context(root, followup, qualified)
    retained = TrajectoryCatalog(catalog_path).record(DRAWING_PROGRAM, "followup", run_id=root.name,
        status="offline_qualified", completed_at=completed_at, groups=groups, source=source, context=context)
    return {"followup": retained is not None and retained["run_id"] == root.name}


def followup_references(catalog_path):
    catalog = TrajectoryCatalog(catalog_path)
    manifests = []
    for ref in catalog.candidates(DRAWING_PROGRAM, "followup", statuses={"real_executed", "offline_qualified"}):
        manifest = ref["context"].get("manifest")
        if manifest:
            path = Path(manifest["path"])
            try:
                if source_file(path) == manifest:
                    manifests.append(path)
            except OSError:
                continue
    return manifests


def record_completed(catalog_path, root, *, status, completed_at, followup=False):
    root = root.resolve(strict=True)
    candidates = list(approach_candidates(root, status=status, completed_at=completed_at))
    if followup:
        candidates.append(followup_candidate(root, completed_at, candidates[0][0]))
    catalog = TrajectoryCatalog(catalog_path)
    published = {}
    for program, phase, data in candidates:
        retained = catalog.record(program, phase, **data)
        published[phase] = retained is not None and retained["run_id"] == root.name
    return published


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", required=True, type=Path)
    parser.add_argument("--import-reviewed-run", required=True, type=Path, action="append")
    args = parser.parse_args()
    for root in args.import_reviewed_run:
        metadata, final, progress = (read(root / name) for name in ("run.json", "exit.json", "progress.json"))
        if (metadata["id"] != root.resolve().name or metadata["mode"] != "live"
                or metadata["program"] != "carton-supported-v1" or final["code"] != 0
                or progress["phase"] != "done"):
            raise ValueError(f"{root.name}: a completed real carton Library run is required")
        published = record_completed(args.catalog, root, status="real_executed", completed_at=final["at"],
                                     followup=bool(progress["result"].get("air_demo")))
        print(json.dumps(dict(run_id=root.name, catalogued=published)))


if __name__ == "__main__":
    main()
