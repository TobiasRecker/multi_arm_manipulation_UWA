#!/usr/bin/env python3
"""Plan the moving-carton grasp and prepare a contact-free real pilot."""

import argparse
from pathlib import Path
import re
from shutil import copyfile

from run_carton_drawing_continuation import held_drawing_reference, validate_request
from run_carton_program import Progress, WORKSPACE, load_json, logged_command, offline_tool
from run_return_home import observe, sha, write


PROGRAM = "carton-sync-grasp-v1"
KIND = "carton_sync_grasp"
MODES = ("demo", "mock", "video", "plan", "live")
DEFAULT_RUNS = WORKSPACE / "setup/tasks/uwa_program_library"
REFERENCE = WORKSPACE / "setup/tasks/carton-drawing-repeat-20261203/offline-repeat"
REFERENCE_BLOCKER = "The archived held-carton reference is unavailable."
# Same four-arm start tolerance as the reviewed carton motion.
PILOT_SNAPSHOT_TOLERANCE_RAD = 0.0005


def catalog(runs=DEFAULT_RUNS, live=False):
    available = (REFERENCE / "hardware_0p1/proof.json").is_file()
    repeat = source = None
    plan_blocker = None
    if live:
        try:
            repeat, source, _ = held_drawing_reference(runs)
        except (OSError, ValueError, TypeError, KeyError) as error:
            plan_blocker = str(error)
    else:
        plan_blocker = "Open the N100-enabled UWA Robot Power Library to prepare a real pilot."
    return dict(
        id=PROGRAM,
        kind=KIND,
        title="Synchronize and grasp held carton",
        object="Held avocado carton",
        arms=["Right front", "Right rear", "Left rear"],
        description="Two arms turn the carton while Left rear follows, advances along its approach axis and models a moving grip.",
        demo_available=available,
        mock_available=available,
        video_available=available,
        plan_available=live,
        live_available=live and available,
        plan_blocker=plan_blocker,
        grasp_run=source.name if source else None,
        held_drawing_run=repeat.name if repeat else None,
        archive_blocker=None if available else REFERENCE_BLOCKER,
        stages=[
            dict(id="planning", title="Check the coordinated path",
                 description="Use the archived held carton to plan entry, the periodic motion, axial approach and closing window."),
            dict(id="preview", title="Build the motion preview",
                 description="Show the carton, arms, changing approach distance and modeled finger closure."),
            dict(id="mock", title="Rehearse in mock control",
                 description="Measure moving-frame tracking and the Left rear response to simulated force in isolated ROS control."),
            dict(id="pilot_review", title="Prepare the 100 mm real pilot",
                 description="Bind the confirmed grip, fresh arm positions and a carton photo to a contact-free rotation."),
            dict(id="pilot_motion", title="Run the reviewed 100 mm pilot",
                 description="Follow the checked entry, hold the 100 mm stand-off through one rotation and finish upright."),
        ],
    )


def render(package, progress, *, mock=None):
    filename = "viewer.html" if mock is None else "viewer-with-mock.html"
    preview = package / filename
    command = offline_tool(
        "export_carton_sync_preview.py", "--plan", package, "--output", preview,
    )
    if mock is not None:
        command.extend(("--mock", mock))
    log_name = "sync-preview.log" if mock is None else "sync-preview-mock.log"
    logged_command(command, progress.output / log_name, 120)
    if not preview.is_file():
        raise ValueError("The synchronization preview was not created.")
    if mock is not None:
        preview.replace(package / "viewer.html")


def validate_pilot_request(request):
    if not isinstance(request, dict) or request.get("left_rear_open") is not True:
        raise ValueError("Confirm that the left-rear gripper is open and empty.")
    if "previous_pilot_run" in request and (not isinstance(request["previous_pilot_run"], str)
            or not re.fullmatch(r"[0-9a-f]{32}", request["previous_pilot_run"])):
        raise ValueError("Choose a recorded carton synchronization pilot.")
    validate_request({key: value for key, value in request.items()
                      if key not in {"left_rear_open", "previous_pilot_run"}})


def pilot_inputs(progress, result, runs, request):
    validate_pilot_request(request)
    repeat, source, _ = held_drawing_reference(runs)
    if "held_drawing_run" in request and (repeat is None or repeat.name != request["held_drawing_run"]):
        raise ValueError("The drawing reference changed. Refresh the Library and confirm the current grip again.")
    progress.update("snapshot", "Reading the current four-arm start for the confirmed carton grip.", result=result)
    snapshot, status = observe(progress.output)
    snapshot_path = progress.output / "n100-snapshot.json"
    write(snapshot_path, snapshot)
    result["grasp_run"] = source.name
    args = ["--profile", "pilot", "--held-run", source, "--snapshot-file", snapshot_path]
    if repeat:
        args.extend(("--repeat-from", repeat))
        result["held_drawing_run"] = repeat.name
    if "previous_pilot_run" in request:
        previous = runs / request["previous_pilot_run"]
        record = load_json(previous / "run.json")
        if record.get("program") != PROGRAM or record.get("mode") != "live":
            raise ValueError("The previous presentation needs a recorded real carton pilot.")
        args.extend(("--previous-presentation", previous / "sync"))
    return source, snapshot_path, args, status


def pilot_review(progress, result, source, snapshot, proof_path):
    from stage_carton_drawing_continuation import capture_review_photo

    out = progress.output
    progress.update("pilot_review", "Capturing the held carton for the pilot review package.", result=result)
    capture = capture_review_photo(out, source)
    photo = out / "pilot-photo.jpg"
    copyfile(capture["display"] or capture["photo"], photo)
    result["artifacts"]["sync_photo"] = "pilot-photo.jpg"
    # Confirm the snapshot and the still photograph describe the same start.
    after = out / "after-photo"
    after.mkdir()
    readback, _ = observe(after)
    original = load_json(snapshot)
    if (readback["model_identity"] != original["model_identity"]
            or readback["arms"].keys() != original["arms"].keys()):
        raise ValueError("The N100 model or arm set changed during preparation.")
    drift = max(abs(a - b) for arm, state in original["arms"].items()
                for a, b in zip(state["samples"][-1]["actual_q"],
                                readback["arms"][arm]["samples"][-1]["actual_q"], strict=True))
    if drift > PILOT_SNAPSHOT_TOLERANCE_RAD:
        raise ValueError(f"The arm positions changed during preparation ({drift * 1000:.3f} mrad). Plan again.")
    confirmed_snapshot = after / "n100-snapshot.json"
    write(confirmed_snapshot, readback)
    proof = load_json(proof_path)
    review = dict(
        schema_version=1, kind="carton_sync_pilot_preparation",
        profile="100_mm_contact_free", risk="high",
        operator_confirmed=dict(held_carton=True, left_grippers_empty=True, left_rear_open=True),
        bound_held_run=proof["bound_held_run"], snapshot_sha256=sha(snapshot),
        after_photo_snapshot_sha256=sha(confirmed_snapshot), after_photo_max_drift_rad=drift,
        qualification_sha256=sha(proof_path), controller_sha256=proof["controller_sha256"],
        photo_sha256=sha(photo), original_photo_sha256=sha(capture["photo"]),
        photo_metadata_sha256=sha(capture["metadata"]),
        motion_review_submitted=False, robot_commands_sent=False, executable=False,
        remaining="Use Review 100 mm pilot to bind a fresh photograph and start to the qualified execution.",
    )
    write(out / "pilot-review.json", review)
    result["artifacts"]["sync_review"] = "pilot-review.json"
    return capture


def run(mode, progress, result, *, runs=DEFAULT_RUNS, request=None):
    out = progress.output
    package = out / "sync"
    artifacts = result["artifacts"]
    proof_path = package / "proof.json"
    planner = offline_tool(
        "plan_carton_sync_grasp.py", "--reference", REFERENCE, "--output", package,
    )
    real_start = mode in {"plan", "live"}
    if real_start:
        source, snapshot, args, status = pilot_inputs(progress, result, runs, request)
        planner.extend(args)
        if mode == "live":
            if not status["area_released"]:
                raise ValueError("Release the current work area in UWA Robot Power before requesting Motion Review.")
            planner.extend(("--speed-percent", status["settings"]["speed_percent"]))
        message = "Checking entry and one contact-free cycle from the measured start."
    elif mode == "video":
        planner.extend(("--profile", "video"))
        message = "Planning from the archived held-carton start."
    else:
        message = "Planning from the archived held-carton start."
    progress.update("planning", message, result=result)
    planning_error = None
    try:
        logged_command(planner, out / "sync-plan.log", 1800)
    except RuntimeError as error:
        planning_error = str(error)
    if not proof_path.is_file():
        raise ValueError(planning_error or "The planner did not produce a synchronization proof.")
    artifacts["sync_proof"] = "sync/proof.json"
    proof = load_json(proof_path)
    result["sync_qualified"] = False
    if planning_error or proof.get("success") is not True:
        raise ValueError(proof.get("error") or planning_error or "No complete synchronization path passed.")
    if proof.get("executable") is not False or proof.get("robot_commands_sent") is not False:
        raise ValueError("Expected an offline synchronization proof from archived inputs.")
    offsets = proof.get("approach_offsets_m")
    if mode == "video" and (not offsets or offsets[0] != 0.1):
        raise ValueError("The synchronization proof must confirm the 100 mm video approach.")
    if real_start and (offsets != [0.1] or proof.get("profile") != "pilot"
                           or proof["bound_held_run"].get("snapshot_sha256") != sha(snapshot)):
        raise ValueError("The pilot proof must bind the measured start and fixed 100 mm stand-off.")
    result["sync_qualified"] = True
    if offsets:
        result["starting_standoff_mm"] = 1000 * offsets[0]
    gap = proof.get("minimum_neighbor_gap_m")
    if gap is not None:
        result["min_neighbor_gap_mm"] = 1000 * gap
    for key in ("cycle_period_s", "duration_s"):
        if key in proof:
            result[key] = proof[key]

    progress.update("preview", "Building the checked motion preview.", result=result)
    render(package, progress)
    artifacts["sync_preview"] = "sync/viewer.html"
    if mode == "plan":
        pilot_review(progress, result, source, snapshot, proof_path)
        return "The contact-free pilot package is ready for inspection."
    if mode not in {"mock", "live"}:
        return "The complete offline path passed. Open the motion preview and qualification report."

    progress.update("mock", "Rehearsing the synchronized motion in isolated mock control.", result=result)
    mock_path = package / "mock-result.json"
    mock_command = offline_tool(
        "run_carton_sync_mock.py", "--plan", package / "controller.json", "--output", mock_path,
    )
    if mode == "live":
        mock_command.append("--cartesian-holders")
    mock_error = None
    try:
        logged_command(mock_command, out / "sync-mock.log", 1800)
    except RuntimeError as error:
        mock_error = str(error)
    result["sync_mock_passed"] = False
    if not mock_path.is_file():
        raise ValueError(mock_error or "Mock control did not produce a result.")
    artifacts["sync_mock"] = "sync/mock-result.json"
    mock = load_json(mock_path)
    if mock_error or mock.get("success") is not True:
        raise ValueError(mock.get("error") or mock_error or "The mock synchronization check did not pass.")
    result["sync_mock_passed"] = True
    if mode == "live":
        from stage_carton_sync_pilot import stage_and_run

        capture = pilot_review(progress, result, source, snapshot, proof_path)
        result["sync_execution"] = stage_and_run(progress, result, snapshot, status, capture, mock_path)
        return "The 100 mm pilot completed. The two right arms still hold the upright carton."
    try:
        render(package, progress, mock=mock_path)
    except (OSError, RuntimeError, ValueError):
        result["sync_preview_note"] = "The geometry preview and mock report are available separately."
    return "The mock rehearsal passed. Open the preview and the mock measurements."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=MODES, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--runs", type=Path, default=DEFAULT_RUNS)
    parser.add_argument("--request", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    progress = Progress(args.output.resolve())
    result = {"artifacts": {}}
    try:
        request = load_json(args.request) if args.request is not None else None
        message = run(args.mode, progress, result, runs=args.runs, request=request)
    except (ValueError, KeyError, OSError, RuntimeError, TypeError, KeyboardInterrupt) as error:
        message = str(error) or "The synchronization program was interrupted."
        progress.update("failed", message, error=message, result=result)
        return 1
    progress.update("done", message, result=result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
