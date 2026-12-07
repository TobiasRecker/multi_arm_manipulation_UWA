#!/usr/bin/env python3
"""Plan the moving-carton grasp and prepare a contact-free real pilot."""

import argparse
from pathlib import Path
import re
from shutil import copyfile

from carton_sync_standoff import (DEFAULT_STANDOFF_MM, NEAR_GRASP_STANDOFFS_MM, PILOT_CARTON_RAISE_MM, PILOT_STANDOFFS_MM,
                                  RAISED_PILOT_AMPLITUDE_DEG, RAISED_PILOT_STANDOFF_MM, pilot_standoff_mm)
from run_carton_drawing_continuation import RUN_ID, held_drawing_reference, validate_request
from run_carton_program import Progress, WORKSPACE, load_json, logged_command, offline_tool
from run_return_home import observe, sha, write


PROGRAM = "carton-sync-grasp-v1"
KIND = "carton_sync_grasp"
SYNC_TASK = "carton_sync_pilot"
MODES = ("demo", "mock", "video", "plan", "live")
DEFAULT_RUNS = WORKSPACE / "setup/tasks/uwa_program_library"
REFERENCE = WORKSPACE / "setup/tasks/carton-drawing-repeat-20261203/offline-repeat"
REFERENCE_BLOCKER = "The archived held-carton reference is unavailable."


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
        description="Two arms turn the carton while Left rear follows, advances and grips during the rotation.",
        demo_available=available,
        mock_available=available,
        video_available=available,
        plan_available=live,
        live_available=live and available,
        pilot_standoffs_mm=PILOT_STANDOFFS_MM,
        pilot_carton_raise_available=live,
        pilot_near_grasp_standoffs_mm=NEAR_GRASP_STANDOFFS_MM,
        pilot_close_on_return_available=live,
        plan_blocker=plan_blocker,
        grasp_run=source.name if source else None,
        held_drawing_run=repeat.name if repeat else None,
        archive_blocker=None if available else REFERENCE_BLOCKER,
        stages=[
            dict(id="snapshot", title="Read the current arm positions",
                 description="Read all four arm positions from N100."),
            dict(id="planning", title="Check the coordinated path",
                 description="Use the archived held carton to plan entry, the periodic motion, axial approach and closing window."),
            dict(id="preview", title="Build the motion preview",
                 description="Show the carton, arms, changing approach distance and modeled finger closure."),
            dict(id="mock", title="Rehearse in mock control",
                 description="Measure moving-frame tracking and the Left rear response to simulated force in isolated ROS control."),
            dict(id="pilot_review", title="Prepare the real pilot",
                 description="Bind the held-carton reference, fresh arm positions and a carton photo to the checked path."),
            dict(id="motion_review", title="Review the checked motion",
                 description="Inspect the checked path, mock report and photo in UWA Robot Power."),
            dict(id="pilot_motion", title="Run the reviewed pilot",
                 description="Follow the checked path and finish upright."),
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


def validate_pilot_request(request, mode='live'):
    if request is None:
        if mode == 'live':
            raise ValueError("Confirm that the left-rear gripper is open and empty.")
        return
    if not isinstance(request, dict):
        raise ValueError("Invalid pilot request options.")
    full_grasp = request.get("full_grasp", False)
    reopen = request.get("reopen_left_first", False)
    if type(full_grasp) is not bool or type(reopen) is not bool or (reopen and not full_grasp):
        raise ValueError("Stationary opening belongs to the full moving-grasp sequence.")
    if mode == 'live' and not reopen and request.get("left_rear_open") is not True:
        raise ValueError("Confirm that the left-rear gripper is open and empty.")
    if "previous_pilot_run" in request and (not isinstance(request["previous_pilot_run"], str)
            or not re.fullmatch(r"[0-9a-f]{32}", request["previous_pilot_run"])):
        raise ValueError("Choose a recorded carton synchronization pilot.")
    distance = request.get("pilot_standoff_mm", DEFAULT_STANDOFF_MM)
    if type(distance) is not int or distance not in PILOT_STANDOFFS_MM:
        allowed = " or ".join(str(distance) for distance in PILOT_STANDOFFS_MM)
        raise ValueError(f"Choose {allowed} mm for the contact-free pilot.")
    raise_carton = request.get("raise_carton", False)
    if type(raise_carton) is not bool or (raise_carton and distance != RAISED_PILOT_STANDOFF_MM):
        raise ValueError(f"The {PILOT_CARTON_RAISE_MM} mm carton raise requires the {RAISED_PILOT_STANDOFF_MM} mm pilot.")
    close_on_return = request.get("close_on_return", False)
    if type(close_on_return) is not bool or (close_on_return and distance != 0):
        raise ValueError("Closing on the return requires the open grasp position (0 mm).")
    if full_grasp and (distance != 30 or raise_carton or close_on_return):
        raise ValueError("The full moving-grasp sequence starts at a 30 mm stand-off at the current height.")
    if (reopen and mode == 'live' and (request.get("left_grippers_empty") is not False or
                                       request.get("held_carton_confirmed") is not True)):
        raise ValueError("Confirm the starting grip before opening Left rear in the review.")
    held_options = {key: value for key, value in request.items()
                    if key not in {"left_rear_open", "previous_pilot_run", "pilot_standoff_mm", "raise_carton",
                                   "close_on_return", "full_grasp", "reopen_left_first"}}
    validate_request(held_options, mode='plan' if reopen else mode)


def recent_pilot_presentation(runs, source):
    candidates = []
    for path in runs.glob("*/sync/proof.json"):
        directory = path.parent.parent
        if not RUN_ID.fullmatch(directory.name):
            continue
        try:
            record = load_json(directory / "run.json")
            proof = load_json(path)
            if (record["program"] == PROGRAM and record["mode"] in {"plan", "live"}
                    and proof["profile"] == "pilot" and proof["success"] is True
                    and proof["bound_held_run"]["run_id"] == source.name):
                if proof.get("pilot_carton_raise_mm") and not load_json(directory / "execution/result.json").get("success"):
                    continue
                candidates.append((path.stat().st_mtime, directory))
        except (OSError, ValueError, TypeError, KeyError):
            continue
    return max(candidates)[1] if candidates else None


def pilot_inputs(progress, result, runs, request, *, mode='live'):
    request = request or {}
    validate_pilot_request(request, mode=mode)
    distance = request.get("pilot_standoff_mm", DEFAULT_STANDOFF_MM)
    repeat, source, _ = held_drawing_reference(runs)
    if "held_drawing_run" in request and (repeat is None or repeat.name != request["held_drawing_run"]):
        raise ValueError("The drawing reference changed. Refresh the Library and confirm the current grip again.")
    progress.update("snapshot", "Reading the current four-arm start for the held-carton reference.", result=result)
    result["grasp_run"] = source.name
    if repeat:
        result["held_drawing_run"] = repeat.name
    snapshot, status = observe(progress.output, task=SYNC_TASK)
    snapshot_path = progress.output / "n100-snapshot.json"
    write(snapshot_path, snapshot)
    args = ["--profile", "pilot", "--pilot-standoff-mm", distance,
            "--held-run", source, "--snapshot-file", snapshot_path]
    if repeat:
        args.extend(("--repeat-from", repeat))
    if request.get("close_on_return"):
        args.append("--close-on-return")
    if request.get("full_grasp"):
        args.append("--full-grasp")
    if request.get("reopen_left_first"):
        args.append("--reopen-left-first")
    if request.get("raise_carton"):
        args.append("--raise-carton")
        return source, snapshot_path, args, status, distance
    if "previous_pilot_run" in request:
        previous = runs / request["previous_pilot_run"]
        record = load_json(previous / "run.json")
        if record.get("program") != PROGRAM or record.get("mode") != "live":
            raise ValueError("The previous presentation needs a recorded real carton pilot.")
    else:
        previous = recent_pilot_presentation(runs, source)
    if previous is not None:
        args.extend(("--previous-presentation", previous / "sync"))
    return source, snapshot_path, args, status, distance


def pilot_review(progress, result, source, snapshot, proof_path, request=None):
    from stage_carton_drawing_continuation import capture_review_photo

    out = progress.output
    proof = load_json(proof_path)
    full_grasp = proof.get("full_grasp") is True
    distance = pilot_standoff_mm(proof.get("approach_offsets_m"), full_grasp=full_grasp)
    carton_raise = proof.get("pilot_carton_raise_mm", 0)
    close_on_return = proof.get("close_on_return") is True
    close_mid_cycle = proof.get("close_mid_cycle") is True
    reopen_left_first = bool(proof.get("reopen_left_first"))
    variant = " raised" if carton_raise else ""
    subject = ("full moving grasp" if full_grasp else
               "first moving grasp" if close_on_return else f"{distance} mm{variant} pilot")
    progress.update("pilot_review", f"Capturing the held carton for the {subject} review package.", result=result)
    capture = capture_review_photo(out, source)
    photo = out / "pilot-photo.jpg"
    copyfile(capture["display"] or capture["photo"], photo)
    result["artifacts"]["sync_photo"] = "pilot-photo.jpg"
    request = request or {}
    review = dict(
        schema_version=1, kind="carton_sync_pilot_preparation",
        profile=("full_grasp" if full_grasp else "close_on_return" if close_on_return else
                 f"{distance}_mm_contact_free" + ("_raised" if carton_raise else "")),
        pilot_standoff_mm=distance, pilot_carton_raise_mm=carton_raise, risk="high" if close_on_return else "medium",
        close_mid_cycle=close_mid_cycle, reopen_left_first=reopen_left_first,
        operator_confirmed=dict(held_carton=request.get("held_carton_confirmed") is True,
                                left_grippers_empty=request.get("left_grippers_empty") is True,
                                left_rear_open=request.get("left_rear_open") is True),
        bound_held_run=proof["bound_held_run"], snapshot_sha256=sha(snapshot),
        qualification_sha256=sha(proof_path), controller_sha256=proof["controller_sha256"],
        photo_sha256=sha(photo), original_photo_sha256=sha(capture["photo"]),
        photo_metadata_sha256=sha(capture["metadata"]),
        motion_review_submitted=False, robot_commands_sent=False, executable=False,
        remaining="Use the Review action to bind a fresh photograph and start to the qualified execution.",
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
        source, snapshot, args, status, distance = pilot_inputs(progress, result, runs, request, mode=mode)
        planner.extend(args)
        planner.extend(("--speed-percent", status["settings"]["speed_percent"]))
        carton_raise = PILOT_CARTON_RAISE_MM if (request or {}).get("raise_carton") else 0
        full_grasp = (request or {}).get("full_grasp", False)
        close_on_return = full_grasp or (request or {}).get("close_on_return", False)
        if full_grasp:
            message = "Checking the moving approach, mid-rotation grasp, full shared period and upright hold."
        elif close_on_return:
            message = "Checking the entry, moving close and upright hold from the measured start."
        elif carton_raise:
            message = (f"Checking a {carton_raise} mm vertical lift and ±{RAISED_PILOT_AMPLITUDE_DEG}° rotation "
                       f"at {distance} mm stand-off from the measured start.")
        elif distance in NEAR_GRASP_STANDOFFS_MM:
            message = (f"Checking the open gripper at {distance} mm stand-off through ±{RAISED_PILOT_AMPLITUDE_DEG}° "
                       "rotation at the current carton height.")
        else:
            message = f"Checking entry and one contact-free cycle at {distance} mm from the measured start."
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
    if real_start and (pilot_standoff_mm(offsets, full_grasp=full_grasp) != distance or proof.get("profile") != "pilot"
                           or proof["bound_held_run"].get("snapshot_sha256") != sha(snapshot)):
        raise ValueError(f"The pilot proof must bind the measured start and fixed {distance} mm stand-off.")
    if real_start:
        fixed_rotation = full_grasp or carton_raise > 0 or distance in NEAR_GRASP_STANDOFFS_MM
        if (proof.get("pilot_carton_raise_mm", 0) != carton_raise or
                (proof.get("full_grasp") is True) != full_grasp or
                bool(proof.get("reopen_left_first")) != (request or {}).get("reopen_left_first", False) or
                (proof.get("close_on_return") is True) != close_on_return or
                (fixed_rotation and proof.get("rotation_amplitudes_deg") != [RAISED_PILOT_AMPLITUDE_DEG] * 2)):
            raise ValueError("The pilot proof must match the selected carton motion.")
        result["pilot_carton_raise_mm"] = carton_raise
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
        pilot_review(progress, result, source, snapshot, proof_path, request=request)
        if close_on_return:
            return "The moving grasp package is ready for inspection."
        return f"The contact-free {distance} mm pilot package is ready for inspection."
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

        capture = pilot_review(progress, result, source, snapshot, proof_path, request=request)
        result["sync_execution"] = stage_and_run(progress, result, snapshot, status, capture, mock_path)
        if close_on_return:
            return "The moving grasp trial ended in an upright hold. Inspect the recorded gripper result."
        variant = " raised" if carton_raise else ""
        return f"The {distance} mm{variant} pilot completed. The two right arms still hold the upright carton."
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
