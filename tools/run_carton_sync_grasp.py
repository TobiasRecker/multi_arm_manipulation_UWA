#!/usr/bin/env python3
"""Plan and rehearse the moving-carton grasp using archived inputs."""

import argparse
from pathlib import Path

from run_carton_program import Progress, WORKSPACE, load_json, logged_command, offline_tool


PROGRAM = "carton-sync-grasp-v1"
KIND = "carton_sync_grasp"
MODES = ("demo", "mock", "video")
REFERENCE = WORKSPACE / "setup/tasks/carton-drawing-repeat-20261203/offline-repeat"
REFERENCE_BLOCKER = "The archived held-carton reference is unavailable."


def catalog():
    available = (REFERENCE / "hardware_0p1/proof.json").is_file()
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
        live_available=False,
        archive_blocker=None if available else REFERENCE_BLOCKER,
        stages=[
            dict(id="planning", title="Check the coordinated path",
                 description="Use the archived held carton to plan entry, the periodic motion, axial approach and closing window."),
            dict(id="preview", title="Build the motion preview",
                 description="Show the carton, arms, changing approach distance and modeled finger closure."),
            dict(id="mock", title="Rehearse in mock control",
                 description="Measure moving-frame tracking and the Left rear response to simulated force in isolated ROS control."),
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


def run(mode, progress, result):
    out = progress.output
    package = out / "sync"
    artifacts = result["artifacts"]
    proof_path = package / "proof.json"
    progress.update("planning", "Planning from the archived held-carton start.", result=result)
    planner = offline_tool(
        "plan_carton_sync_grasp.py", "--reference", REFERENCE, "--output", package,
    )
    if mode == "video":
        planner.extend(("--profile", "video"))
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
    if mode != "mock":
        return "The complete offline path passed. Open the motion preview and qualification report."

    progress.update("mock", "Rehearsing the synchronized motion in isolated mock control.", result=result)
    mock_path = package / "mock-result.json"
    mock_command = offline_tool(
        "run_carton_sync_mock.py", "--plan", package / "controller.json", "--output", mock_path,
    )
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
    try:
        render(package, progress, mock=mock_path)
    except (OSError, RuntimeError, ValueError):
        result["sync_preview_note"] = "The geometry preview and mock report are available separately."
    return "The mock rehearsal passed. Open the preview and the mock measurements."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=MODES, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    progress = Progress(args.output.resolve())
    result = {"artifacts": {}}
    try:
        message = run(args.mode, progress, result)
    except (ValueError, KeyError, OSError, RuntimeError, TypeError, KeyboardInterrupt) as error:
        message = str(error) or "The synchronization program was interrupted."
        progress.update("failed", message, error=message, result=result)
        return 1
    progress.update("done", message, result=result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
