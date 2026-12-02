#!/usr/bin/env python3
"""Run the carton library program on recorded inputs or through N100 review."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import uuid

import carton_hydrogen
from carton_camera_session import create_session, measure_fixed_reference, validate_session, write_session

REPO = Path(__file__).resolve().parents[1]
WORKSPACE = REPO.parents[1]
CELL = REPO.relative_to(WORKSPACE)
PROGRAM = "carton-supported-v1"
WEIGH_PROGRAM = "carton-supported-weigh-v1"
CAMERA_PROGRAM = "oak4-camera-calibration-v1"
LIVE_PROFILE = CELL / "uwa_cell_motion/config/hardware_carton_supported_trend.yaml"
RECIPE_CACHE = WORKSPACE / "setup/skill_library/carton-recipes"
CHECKER_PREFIX = WORKSPACE / "setup/skill_library/n100-checker"
CHECKER_QUERY = """import json
from pathlib import Path
import sys
cell = Path(sys.argv[1]).resolve(strict=True)
sys.path.insert(0, str(cell / 'uwa_cell_tasks'))
from uwa_cell_tasks.reviewed_carton import checker_identity
print(json.dumps(checker_identity(cell / 'tools')))
"""
N100_HOST = "uwa-n100-robot-lan"
SSH_CONFIG = WORKSPACE / "setup/n100/ssh_config"
SSH_OPTIONS = [
    "-F", str(SSH_CONFIG), "-o", "BatchMode=yes", "-o", "ConnectTimeout=6",
    "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",
]
N100_WORKSPACE = """set -e
test "$(hostname)" = miniminiPC
cd "$HOME/uwa-ur-runtime"
"""
DEMO_REGISTRATION = WORKSPACE / "setup/tasks/physical-cell-model-20261130/verified-pro-layout"
DEMO_OBSERVATIONS = WORKSPACE / "setup/tasks/carton-pre-motion-continuation-20261130/observations-before-plan.json"
DEMO_WRISTS = WORKSPACE / "setup/tasks/carton_grasp_20261118_wrist01"
DRAWING_REPLAY = WORKSPACE / "setup/tasks/carton-air-demo-20261126/input-cache01"
ENTRY_PHOTO_CLOCK_CHECK = """import sys
import time

finished = float(sys.argv[1])
deadline = time.monotonic() + 15.0
while (remaining := finished - time.time()) > 0:
    available = deadline - time.monotonic()
    if available <= 0:
        sys.exit('The N100 clock is still behind the entry photo after 15 seconds. Contact review was not requested.')
    time.sleep(min(remaining, available, 0.25))
print(f'Entry photo finished_at={finished:.6f}; N100 now={time.time():.6f}', flush=True)
"""


class Progress:
    def __init__(self, output):
        self.output = output
        self.path = output / "progress.json"
        self.events = []
        self._lock = threading.Lock()

    def update(self, phase, message, **fields):
        with self._lock:
            self.events.append({
                "phase": phase, "message": message,
                "at": datetime.now(timezone.utc).isoformat(),
            })
            temporary = self.path.with_suffix(".tmp")
            temporary.write_text(json.dumps({
                "phase": phase, "message": message, "events": self.events, **fields,
            }, indent=2, allow_nan=False) + "\n")
            temporary.replace(self.path)


def load_json(path):
    return json.loads(path.read_text())


def logged_command(command, log_path, timeout, *, separate_stdout=False):
    with log_path.open("w+") as log:
        try:
            completed = subprocess.run([str(arg) for arg in command], cwd=WORKSPACE,
                                       stdout=subprocess.PIPE if separate_stdout else log,
                                       stderr=log if separate_stdout else subprocess.STDOUT,
                                       text=True, timeout=timeout)
        except subprocess.TimeoutExpired as error:
            raise RuntimeError(f"{log_path.stem} timed out after {timeout} s. See {log_path.name}.") from error
        if separate_stdout:
            log.write(completed.stdout)
        log.seek(0)
        output = log.read()
    if completed.returncode:
        lines = output.strip().splitlines()
        reason = lines[-1] if lines and lines[-1] not in {"{", "}"} else f"See {log_path.name}."
        raise RuntimeError(f"{log_path.stem} failed: {reason}")
    return completed.stdout if separate_stdout else output


def offline_command(*args, checker_prefix=None):
    environment = WORKSPACE / "setup/lyrical_env.bash"
    return [
        "/bin/bash", "-c",
        'source "$1" || exit $?; if [[ -n $2 ]]; then export AMENT_PREFIX_PATH="$2:$AMENT_PREFIX_PATH"; fi; '
        'export PYTHONPATH="$3/uwa_cell_motion:${PYTHONPATH:-}"; '
        'shift 3; export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST '
        'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; exec "$@"',
        "uwa-carton-program", environment, checker_prefix or "", REPO, *args,
    ]


def offline_tool(script, *args, checker_prefix=None):
    return offline_command(sys.executable, REPO / "tools" / script, *args, checker_prefix=checker_prefix)


def run_demo(program, progress, *, trajectory_catalog=None):
    out = progress.output
    progress.update("oak_registration", "Loading the checked carton pose from the recorded USB OAK image.")
    registration = out / "registration"
    recorded_pose = DEMO_REGISTRATION / "carton-near-side.offline-pose.json"
    pose = load_json(recorded_pose)
    evidence = DEMO_REGISTRATION / "carton-registered"
    fit = load_json(evidence / "registration.json")
    if fit.get("success") is not True:
        raise ValueError("The recorded USB OAK image has no checked carton pose.")
    registration.mkdir()
    write_session(registration / "registration.json", dict(fit, source="recorded USB OAK carton fit",
                  T_world_object=pose["T_world_object_candidate"], object_pose=str(recorded_pose)))
    shutil.copyfile(evidence / "pose-preview.jpg", registration / "pose-preview.jpg")

    progress.update("offline_plan", "Preparing and checking the approach from recorded arm observations.")
    plan = out / "plan"
    planner = ("run_carton_reuse_plan.py", "--trajectory-catalog", trajectory_catalog) if trajectory_catalog else (
        "run_carton_cycle.py", "--plan-only")
    command = offline_tool(
        *planner, "--program", program,
        "--observations", DEMO_OBSERVATIONS, "--object-pose", recorded_pose,
        "--output", plan,
    )
    logged_command(command, out / "offline-plan.log", 240)
    workflow = load_json(plan / "workflow.json")
    if workflow.get("phase") != "OFFLINE_APPROACH_PREPARED":
        raise ValueError("The offline planner did not prepare a checked approach.")
    high = load_json(plan / "review-high.json")
    entry = load_json(plan / "review-entry.json")
    parallel = all(
        len(bundle["groups"]) == 1 and set(bundle["groups"][0]["arms"]) == {"right_front", "right_rear"}
        for bundle in (high, entry)
    )
    timing = sum(group["duration_s"] for bundle in (high, entry) for group in bundle["groups"])

    progress.update("wrist_diagnostic", "Checking the carton rim in separate recorded wrist-camera images.")
    wrist = out / "wrist"
    command = offline_tool("check_carton_wrist.py", "--fixture-dir", DEMO_WRISTS, "--output", wrist)
    logged_command(command, out / "wrist-diagnostic.log", 90)
    diagnostic = load_json(wrist / "result.json")
    position = ", ".join(f"{row[3]:.3f}" for row in pose["T_world_object_candidate"][:3])
    wrist_summary = ", ".join(f"{camera.replace('_', ' ').title()}: {value['status'].replace('_', ' ')}"
                              for camera, value in diagnostic["arms"].items())
    return {
        "pose": f"Recorded USB OAK fit at ({position}) m in world coordinates",
        "plan": f"{'Parallel approach' if parallel else 'Grouped approach'} · {timing:.1f} s nominal motion",
        "wrist": f"Separate recorded images · {wrist_summary} · operator review required",
        "artifacts": {
            "registration": "registration/registration.json",
            "oak_preview": "registration/pose-preview.jpg",
            "plan": "plan/workflow.json",
            "wrist": "wrist/result.json",
            **{f"{camera}_preview": f"wrist/{value['overlay']}" for camera, value in diagnostic["arms"].items()
               if value.get("overlay")},
        },
    }


def run_drawing_demo(progress, trajectory_catalog):
    out = progress.output
    progress.update("offline_followup", "Replaying the checked drawing sequence with exact controller data.")
    references = []
    if trajectory_catalog:
        from carton_library_reuse import followup_references

        references = followup_references(trajectory_catalog)
    command = offline_tool("prepare_carton_air_followup.py", "--replay-bundle", DRAWING_REPLAY,
                           "--output", out / "air-followup", "--local-replay", "--exact-reuse",
                           *[arg for reference in references for arg in ("--reference-manifest", reference)])
    logged_command(command, out / "offline-followup.log", 1200)
    report = load_json(out / "air-followup/qualified.json")
    if report.get("success") is not True or report.get("executable") is not False:
        raise ValueError("The offline drawing replay did not produce a complete qualification.")
    return {"plan": f"Offline drawing sequence · {report['phases']} checked phases"}


def run_drawing_plan(progress, args):
    from carton_library_reuse import DRAWING_PROGRAM, followup_references

    references = followup_references(args.trajectory_catalog)
    rejected = []
    for grip in (DRAWING_PROGRAM, WEIGH_PROGRAM, PROGRAM):
        attempt = progress.output / grip
        attempt.mkdir()
        plan, followup = attempt / "plan", attempt / "air-followup"
        progress.update("offline_plan", f"Checking acquisition and weighing with {grip}.")
        try:
            logged_command(offline_tool("run_carton_reuse_plan.py", "--program", grip,
                "--observations", args.observations.resolve(strict=True),
                "--object-pose", args.object_pose.resolve(strict=True), "--weigh",
                "--trajectory-catalog", args.trajectory_catalog.resolve(), "--output", plan),
                attempt / "offline-plan.log", 240)
            progress.update("offline_followup", f"Checking the complete drawing sequence with {grip}.")
            target = ["--local-replay"] if args.local_replay else ["--job", "carton-reuse-" + uuid.uuid4().hex[:12]]
            logged_command(offline_tool("prepare_carton_air_followup.py", "--plan", plan, "--output", followup,
                "--exact-reuse", *target, *[arg for path in references for arg in ("--reference-manifest", path)]),
                attempt / "offline-followup.log", 1500)
            report = load_json(followup / "qualified.json")
            if report.get("success") is not True or report.get("executable") is not False:
                raise ValueError("The drawing sequence did not qualify offline.")
        except (OSError, RuntimeError, ValueError) as error:
            rejected.append(dict(grasp=grip, reason=str(error)))
            continue
        return dict(plan=f"{report['phases']} checked drawing phases", grasp=grip,
                    approach=str(plan), followup=str(followup), rejected_grasps=rejected)
    raise ValueError("No complete grasp and drawing plan. " + " · ".join(
        f"{item['grasp']}: {item['reason']}" for item in rejected))


def live_inputs(path, *, camera_id="oak4"):
    if path is None:
        raise ValueError("Live mode requires an explicit, locally enabled camera configuration.")
    config = load_json(path)
    if not isinstance(config, dict) or config.get("enabled") is not True:
        raise ValueError("Live mode is disabled in the local configuration.")
    fields = {"enabled", "intrinsics", "roi", "face_roi", "camera_reference_pose", "camera_session", "planar_texture", "localization_method"}
    if camera_id == "oak4":
        fields.update(("secondary_camera", "weigh_after_grasp", "depth_geometry", "grasp_program", "air_demo_after_grasp"))
    else:
        fields.add("gemini_enabled")
    if set(config) - fields:
        raise ValueError("Live config contains unknown fields.")
    if not isinstance(config.get('air_demo_after_grasp',False),bool):
        raise ValueError('air_demo_after_grasp must be true or false')
    if config.get('air_demo_after_grasp') and (config.get('grasp_program')!='carton-supported-simulation-v1' or config.get('weigh_after_grasp')is not True):
        raise ValueError('Air demo requires the named simulation grip and weighing lift')
    if 'grasp_program' in config:
        from prepare_carton_recipe import load_program
        load_program(config['grasp_program'])
    if config.get('localization_method','texture') not in ('texture','mesh_landmarks'):
        raise ValueError('Unknown carton localization method')
    if not isinstance(config.get('depth_geometry',False),bool):
        raise ValueError('depth_geometry must be true or false')
    if not isinstance(config.get("planar_texture", False), bool):
        raise ValueError("planar_texture must be true or false.")
    if not isinstance(config.get('weigh_after_grasp',False),bool):
        raise ValueError('weigh_after_grasp must be true or false.')
    if "camera_session" in config:
        session = config["camera_session"]
        if not isinstance(session, str) or not session.strip() or config.get("camera_reference_pose"):
            raise ValueError("Configure a camera session file or a legacy camera reference.")
        config["camera_session"] = (path.parent / session).resolve()
    for key in ("intrinsics", "camera_reference_pose"):
        value = config.get(key)
        if value is None and key == "camera_reference_pose":
            continue
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"Live config needs a file path for {key}.")
        file = (path.parent / value).resolve(strict=True)
        if not file.is_file():
            raise ValueError(f"{key} is not a file.")
        config[key] = file

    intrinsics = load_json(config["intrinsics"])
    intrinsics = intrinsics.get("intrinsics", intrinsics)
    if type(intrinsics.get("focus")) is not int or not 0 <= intrinsics["focus"] <= 255:
        raise ValueError("Live OAK intrinsics need a manual focus value from 0 to 255.")
    size = [8000, 6000] if camera_id == "oak4" else [4056, 3040]
    device = "1479883285" if camera_id == "oak4" else "18443010314F3B1300"
    if intrinsics.get("image_size") != size or intrinsics.get("device_id") != device:
        raise ValueError(f"Live {camera_id} optics must match its physical device and native {size} image.")
    if not all(name in intrinsics for name in ("K", "D")):
        raise ValueError("Live OAK intrinsics need K and D calibration data.")
    for key in ("roi", "face_roi"):
        roi = config.get(key)
        if (not isinstance(roi, list) or len(roi) != 4 or any(type(value) is not int for value in roi)
                or not (0 <= roi[0] < roi[2] <= size[0] and 0 <= roi[1] < roi[3] <= size[1])):
            raise ValueError(f"Live config {key} needs a valid crop [x0, y0, x1, y1] in native pixels.")
    reference = config.get("camera_reference_pose")
    if reference and not reference.with_name("registration.json").is_file():
        raise ValueError("Camera reference needs its original sibling registration.json.")
    config["focus"] = intrinsics["focus"]
    if camera_id == "oak_usb":
        if not config.get("camera_session") or config.get("camera_reference_pose"):
            raise ValueError("OAK Pro requires its own time-limited camera session.")
        if not isinstance(config.get("gemini_enabled", False), bool):
            raise ValueError("gemini_enabled must be true or false.")
        config["hydrogen_geometry"] = dict(native_size=size, image_window=(0, 0, *size),
                                            window_sizes=((1800, 1600), (1800, 1400)))
    if "secondary_camera" in config:
        secondary = config["secondary_camera"]
        if not isinstance(secondary, str) or not secondary.strip():
            raise ValueError("secondary_camera must name a separate USB-OAK config file.")
        config["secondary_camera"] = live_inputs((path.parent / secondary).resolve(), camera_id="oak_usb")
    return config


def selected_runtime():
    backend = os.environ.get('UWA_PROTECTION_BACKEND', 'legacy')
    if backend not in ('legacy','minimal'):
        raise ValueError('Unknown protection backend')
    candidate = os.environ.get('UWA_MINIMAL_RUNTIME', '')
    if backend == 'minimal' and candidate:
        if not PurePosixPath(candidate).is_absolute():
            raise ValueError('UWA_MINIMAL_RUNTIME must be an absolute N100 runtime path')
        return Path(os.path.normpath(candidate))
    return None


def remote_location(relative):
    payload = PurePosixPath(str(relative))
    if payload.is_absolute() or '..' in payload.parts or not payload.parts:
        raise ValueError('Remote payload must be a nonempty relative path without traversal')
    suffix = payload.as_posix() + ('/' if str(relative).endswith('/') else '')
    return f'{N100_HOST}:{selected_runtime() or "uwa-ur-runtime"}/{suffix}'


def n100(script, *args):
    candidate = selected_runtime()
    backend = os.environ.get('UWA_PROTECTION_BACKEND', 'legacy')
    prefix = N100_WORKSPACE
    if backend == 'minimal':
        if candidate:
            prefix += 'cd -- '+shlex.quote(str(candidate))+'\n'
        prefix += 'export UWA_PROTECTION_BACKEND=minimal\n'
        prefix += 'export UWA_MINIMAL_RUNTIME="$PWD"\n'
        prefix += 'export UWA_MINIMAL_INSTALL="$PWD/install_lyrical"\n'
    command = shlex.join(["/bin/bash", "-c", prefix + script, "uwa-carton-program",
                          *map(str, args)])
    return ["/usr/bin/ssh", *SSH_OPTIONS, "-T", N100_HOST, command]


def n100_preflight(out, program, *, weigh=False, geometry=False, grasp_program=None):
    files = [
        CELL / "tools/run_carton_cycle.py",
        CELL / "uwa_cell_tasks/uwa_cell_tasks/carton_review.py",
        CELL / "tools/carton_gripper_phase.py",
        CELL / "tools/carton_camera_session.py",
        CELL / "tools/hardware_board_reference.py",
        CELL / "uwa_cell_description/config/hardware_charuco_pro_v1.yaml",
        CELL / "uwa_cell_description/config/calibration/pro_boards_20261130/base_bindings.json",
        CELL / "tools/start_carton_browser_programs.py",
        CELL / "scripts/ur_bringup.py",
        CELL / "config/carton_programs" / f"{program}.json",
        LIVE_PROFILE,
    ]
    if geometry:
        files.extend(CELL/'tools'/name for name in ('register_carton_geometry.py','carton_geometry.py',
            'carton_geometry_agent.py','carton_hydrogen.py','carton_depth_geometry.py'))
        files.append(CELL/'docs/agent_trials/PROMPT_CARTON_GEOMETRY.md')
        files.append(CELL/'uwa_cell_description/assets/carton_avocado_v1/physical_dimensions.json')
    else:
        files.append(CELL/'tools/register_carton_from_oak.py')
    # Task code only; the collision core and controllers are not modified.
    if weigh:
        files.extend(CELL/path for path in ('tools/carton_weigh_phase.py','tools/prepare_carton_weigh.py',
            'uwa_cell_tasks/uwa_cell_tasks/carton_weighing.py',
            f'config/carton_programs/{WEIGH_PROGRAM}.json'))
    if grasp_program is not None:
        from prepare_carton_recipe import load_program
        load_program(grasp_program)
        files.append(CELL / 'config/carton_programs' / (grasp_program+'.json'))
    arguments = []
    for file in files:
        with (WORKSPACE / file).open("rb") as source:
            arguments.extend([hashlib.file_digest(source, "sha256").hexdigest(), file])
    command = n100("""test -r install_lyrical/setup.bash
while [[ $# -gt 2 ]]; do
    actual=$(sha256sum -- "$2")
    if [[ ${actual%% *} != "$1" ]]; then
        printf 'N100 needs the matching qualified version of %s.\n' "$2" >&2
        exit 1
    fi
    shift 2
done
printf '%s\n' "$PWD"
./review.sh status
source "$1/scripts/control_env.bash"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -c "$2" "$1"
""", *arguments, CELL, CHECKER_QUERY)
    workspace_path, status_text, checker_text = logged_command(
        command, out / "n100-preflight.log", 25, separate_stdout=True,
    ).splitlines()
    target_workspace = Path(workspace_path)
    expected_runtime = selected_runtime()
    if (not target_workspace.is_absolute() or
            (target_workspace != expected_runtime if expected_runtime is not None
             else target_workspace.name != "uwa-ur-runtime")):
        raise ValueError("Unexpected N100 runtime workspace.")
    status = json.loads(status_text)
    if not status.get("area_released"):
        raise ValueError("Release the physical work area in UWA Robot Power before starting the live program.")
    if any(item.get("status") in {"pending", "approved", "running"} for item in status.get("pending", [])):
        raise ValueError("A motion review is already open. Finish it in UWA Robot Power before starting a new run.")
    prefix = CHECKER_PREFIX if CHECKER_PREFIX.is_dir() else None
    local = logged_command(offline_command(sys.executable, "-c", CHECKER_QUERY, REPO, checker_prefix=prefix),
                           out / "rosmini-checker.log", 25, separate_stdout=True)
    local_checker = json.loads(local)
    target_checker = json.loads(checker_text)
    if local_checker != target_checker:
        parts = local_checker["components"]
        target_parts = target_checker["components"]
        changed = sorted(key for key in parts.keys() | target_parts.keys() if parts.get(key) != target_parts.get(key))
        raise ValueError("ROSmini and N100 use different trajectory checker components: " + ", ".join(changed))
    return target_workspace, status, prefix


def carton_camera(out, focus):
    import yaml
    live = subprocess.run(['systemctl', '--user', 'is-active', '--quiet', 'uwa-oak4-live.service'],
                          capture_output=True, timeout=5)
    if live.returncode == 0:
        raise RuntimeError("OAK4 live view is active. Close it before starting the carton photo session.")
    # The library runner uses system Python without sourcing a ROS overlay.
    sys.path.insert(0, str(REPO / "uwa_cell_control"))
    try:
        from uwa_cell_control.oak4_capture_session import Oak4CaptureSession
    finally:
        sys.path.pop(0)
    inventory = yaml.safe_load((REPO / "config/hardware_inventory.yaml").read_text())
    return Oak4CaptureSession(WORKSPACE, inventory["cameras"]["oak4"], out / "oak4-stream",
                              focus, preview=False)


def capture_oak(out, name, camera):
    directory = out / f"{name}-photo"
    directory.mkdir()
    image, report = camera.capture(directory)
    metadata = directory / "metadata.json"
    if (report.get("mode") != "standard" or report.get("success") is not True
            or report["standard"]["lens_position"] != camera.focus or image != directory / "standard.png"
            or not image.is_file()):
        raise ValueError("Expected a fresh native fixed-focus OAK4 Standard image.")
    write_session(metadata, report)
    return image, metadata


def capture_usb(out, name, config):
    """Reuse the existing N100 camera-only transport and keep its raw evidence."""
    control_path = str(REPO / "uwa_cell_control")
    if control_path not in sys.path:
        sys.path.append(control_path)
    from uwa_cell_control.n100_usb_camera import N100UsbCamera
    directory = out / f"{name}-photo"
    directory.mkdir()
    started = datetime.now(timezone.utc).isoformat()
    image, raw = N100UsbCamera(WORKSPACE, directory / "transport", config["focus"]).capture(directory)
    # The transport checks device, native dimensions, focus, closure and lease.
    # started_at is a conservative request bound, not a hardware clock timestamp.
    standard = dict(raw["photo"], path="standard.png", width=4056, height=3040)
    report = dict(success=True, mode="standard", source="fixed_focus_single_capture",
                  camera_kind="oak_usb", device_id=raw["device_id"], standard=standard,
                  started_at=started, finished_at=datetime.now(timezone.utc).isoformat(),
                  timestamp_basis="ROSmini request/completion bounds; raw N100 acquisition evidence retained",
                  raw_metadata="native/metadata.json")
    target = directory / "standard.png"
    try:
        os.link(image, target)
    except OSError:
        shutil.copyfile(image, target)
    write_session(directory / "metadata.json", report)
    return target, directory / "metadata.json"


def _calibrate_secondary_work(out, config):
    folder = out / "oak-usb"
    folder.mkdir()
    requested = datetime.now(timezone.utc)
    image, _ = capture_usb(folder, "reference", config)
    measured = measure_fixed_reference(image.parent, config["intrinsics"], WORKSPACE, folder)
    if measured is None:
        raise ValueError("The OAK Pro right-board reference could not be measured at focus 112.")
    session = create_session(measured, config["intrinsics"], requested_at=requested)
    write_session(folder / "camera-session.json", session)
    summary = dict(valid_from=session["valid_from"], valid_until=session["valid_until"],
                   markers=session["right_marker_count"], held_out_rms_px=session["held_out_rms_px"])
    return session, summary


def calibrate_secondary(progress, config):
    path = config["camera_session"]
    path.unlink(missing_ok=True)
    progress.update("usb_calibration", "Capturing the OAK Pro right-board reference at its calibrated focus.")
    session, summary = _calibrate_secondary_work(progress.output, config)
    write_session(path, session)
    return summary


def calibrate_camera(progress, config_path):
    config = live_inputs(config_path)
    session_path = config.get("camera_session")
    if session_path is None:
        raise ValueError("Enable the local ChArUco camera session in the program configuration.")
    # Starting a calibration after moving the camera revokes the old reference
    # even if the new capture fails. Successful prior runs keep their copies.
    session_path.unlink(missing_ok=True)
    secondary = config.get("secondary_camera")
    pool = ThreadPoolExecutor(max_workers=1) if secondary else None
    secondary_future = (
        pool.submit(_calibrate_secondary_work, progress.output, secondary)
        if pool is not None else None
    )
    try:
        progress.update("oak_calibration", "Capturing and fitting the OAK4 right table reference with ChArUco.")
        requested = datetime.now(timezone.utc)
        photo_tool = WORKSPACE / "src/oak_camera_calibration/tools/oak4_photo.sh"
        raw = logged_command(["/bin/bash", photo_tool, "capture", "--mode", "standard", "--focus", config["focus"]],
                             progress.output / "fixed-right-capture.log", 65)
        source = Path(json.loads(raw)["directory"]).resolve(strict=True)
        directory = measure_fixed_reference(source, config["intrinsics"], WORKSPACE, progress.output)
        if directory is None:
            progress.update("oak_calibration", "Fixed-focus right-board fit was insufficient. Searching focus and exposure.")
            raw = logged_command(["/bin/bash", photo_tool, "capture", "--mode", "charuco"],
                                 progress.output / "charuco-capture.log", 320)
            result = json.loads(raw)
            directory = Path(result["directory"]).resolve(strict=True)
            if result.get("mode") != "charuco" or Path(result["metadata"]).resolve() != directory / "metadata.json":
                raise ValueError("Expected a native ChArUco capture and its metadata.")
        progress.update("camera_reference", "Determining the camera pose from the right table board and matching optics.")
        session = create_session(directory, config["intrinsics"], requested_at=requested)
        write_session(progress.output / "camera-session.json", session)
        import cv2
        image = cv2.imread(str(directory / 'right/pose/standard.png'))
        if image is None:
            raise ValueError('The saved camera calibration image cannot be decoded.')
        preview = cv2.resize(image, (1280, 960))
        cv2.rectangle(preview, (0, 0), (1280, 52), (255, 255, 255), -1)
        cv2.putText(preview, f"Right board: {session['right_marker_count']} markers | "
                    f"check RMS {session['held_out_rms_px']:.2f}px", (15, 34),
                    cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 0), 2)
        if not cv2.imwrite(str(progress.output / 'camera-preview.jpg'), preview):
            raise ValueError('Could not save the camera calibration preview.')
        progress.update("camera_publish", "Publishing the checked camera reference for 12 hours from capture.")
        write_session(session_path, session)
        result = {"calibration": f"Right table · {session['right_marker_count']} markers · "
                f"{session['held_out_rms_px']:.2f} px held-out RMS", "valid_until": session["valid_until"],
                "valid_from": session["valid_from"], "artifacts": {"camera_preview": "camera-preview.jpg"}}
        if secondary_future is not None:
            try:
                sec_session, sec_summary = secondary_future.result()
                write_session(secondary["camera_session"], sec_session)
                result["secondary_camera"] = sec_summary
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                secondary["camera_session"].unlink(missing_ok=True)
                result["secondary_camera"] = dict(available=False, reason=str(error))
                progress.update("usb_calibration_unavailable", f"OAK4 reference saved; OAK Pro unavailable: {error}")
        return result
    finally:
        if pool is not None:
            pool.shutdown(wait=True)


def upload(remote, local_file, log_path, *additional_files):
    command = [
        "/usr/bin/scp", *SSH_OPTIONS, local_file, *additional_files,
        remote_location(remote),
    ]
    logged_command(command, log_path, 100)


def observe_start(remote, out, scene, progress):
    command = n100("""mkdir -p -- "$(dirname -- "$1")"
mkdir -- "$1"
mkdir -- "$1/entry"
source "$2/scripts/control_env.bash"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 "$2/tools/start_carton_browser_programs.py" --output "$1" \
  --config "$3" --scene-session "$4"
""", remote, CELL, LIVE_PROFILE, scene)
    minimal = os.environ.get('UWA_PROTECTION_BACKEND') == 'minimal'
    progress.update("snapshot", "Checking External Control on the two carton arms." if minimal else
                    "Preparing holds on the four idle arms and checking External Control on the two carton arms.")
    logged_command(command, out / "n100-browser-play.log", 75)
    progress.update("snapshot", "Reading the shared four-arm joint snapshot for planning." if minimal else
                    "Reading the four arms and grippers for planning.")
    command = n100("""source "$2/scripts/control_env.bash"
/usr/bin/python3 "$2/tools/prepare_carton_hardware.py" --observe \
  --stationarity-config "$3" --output "$1/observed" > "$1/observe.log"
exec cat -- "$1/observed/observations.json"
""", remote, CELL, LIVE_PROFILE)
    observations = out / "observations.json"
    observations.write_text(logged_command(command, out / "n100-snapshot.log", 25, separate_stdout=True))
    logged_command(offline_tool("prepare_carton_hardware.py", "--validate-planning-snapshot", observations),
                   out / "check-snapshot.log", 20)
    # Generic offline planning accepts a stopped program. This live snapshot
    # follows the explicit Play step and must describe the two arms that will run.
    observation = load_json(observations)
    if observation.get('protection_backend') == 'minimal':
        return observations
    states = observation["arms"]
    for arm in ("right_front", "right_rear"):
        runtime = states[arm]["samples"][-1]["runtime_state"]
        if runtime != 2:
            state = "STOPPED" if runtime == 1 else f"runtime_state={runtime}"
            raise RuntimeError(f"{arm}: ros.urp reported {state} after External Control setup. "
                               "Carton setup stopped before the photo and motion. Check UWA Robot Power → Safety log.")
    return observations


class CartonFitRejected(ValueError):
    """The camera inputs were valid, but the current carton fit was rejected."""

    def __init__(self, message, registration):
        super().__init__(message)
        self.registration = registration


def register_attempt(config, out, recipe, image, metadata, windows, suffix="", *, feedback=False, quad=None):
    options = []
    if config.get("camera_session"):
        options.extend(["--camera-session", config.get("session_copy", out / "camera-session.json")])
    elif reference := config.get("camera_reference_pose"):
        options.extend(["--camera-reference-pose", reference])
    if config.get("planar_texture"):
        options.append("--planar-texture")
    if feedback:
        options.extend(["--feedback-viewport", *config.get("hydrogen_geometry", {}).get("image_window", carton_hydrogen.IMAGE_WINDOW)])
    if quad is not None:
        options.extend(["--front-quad", *quad])

    registration = out / f"registration{suffix}"
    roi, face_roi = windows
    command = offline_tool("register_carton_from_oak.py", "--image", image, "--metadata", metadata,
                           "--intrinsics", config["intrinsics"], "--description", recipe / "hardware.urdf",
                           "--roi", *roi, "--face-roi", *face_roi,
                           "--output", registration, *options)
    try:
        logged_command(command, out / f"oak-registration{suffix}.log", 120)
    except RuntimeError as error:
        result = registration / "registration.json"
        if result.is_file():
            report = load_json(result)
            reason = report.get("error")
            if report.get("success") is False and reason in (
                "Fewer than two valid supported image-pose hypotheses",
                "Supported image hypotheses disagree",
            ):
                raise CartonFitRejected(f"OAK4 registration failed. {reason}", registration) from error
            if reason:
                raise ValueError(f"OAK4 registration failed. {reason}") from error
        raise
    pose = registration / "object-pose.json"
    if not pose.is_file():
        raise ValueError(f"OAK4 registration did not write {pose.relative_to(out)}.")
    return pose


def register_current_carton(config, progress, recipe, image, metadata, *, window_cache=None, peer_accepted_flag=None):
    out = progress.output
    if config.get('localization_method')=='mesh_landmarks':
        progress.update('oak_registration','Measuring the four outer carton corner seams with the calibrated camera and existing mesh; no print matching.')
        folder=out/'registration-geometry'
        options=[]
        if config.get('_rgbd_directory'):
            options=['--rgbd-directory',config['_rgbd_directory']]
        scene = recipe/'scene.json'
        if scene.is_file() and load_json(scene).get('physical_carton'):
            options.append('--measured-carton')
        if 'corner_limit_mm' in config:
            options.extend(['--corner-limit-mm', config['corner_limit_mm']])
        if peer_accepted_flag is not None:
            options.extend(['--peer-accepted-flag', peer_accepted_flag])
        command=offline_tool('register_carton_geometry.py','--image',image,'--metadata',metadata,
            '--intrinsics',config['intrinsics'],'--camera-session',config.get('session_copy',out/'camera-session.json'),
            '--description',recipe/'hardware.urdf','--output',folder,*options)
        try:
            logged_command(command,out/'geometry-registration.log',200)
        except RuntimeError as error:
            report=folder/'registration.json'
            reason=(load_json(report).get('error') if report.exists() else None) or str(error)
            if reason == carton_hydrogen.INDIVIDUAL_QUOTA_REACHED:
                raise CartonFitRejected(reason, folder) from error
            audit = folder/'hydrogen-geometry.json'
            try:
                fits = [entry['geometry'] for entry in load_json(audit).get('rounds', []) if 'geometry' in entry]
                if fits:
                    best = min(fits, key=lambda fit: fit['max_corner_error_mm'])
                    reason = (f"Best corner residual {best['max_corner_error_mm']:.1f} mm"
                              f" (limit {best['limits']['corner_error_mm']:g} mm),"
                              f" centre spread {best['leave_one_out_centre_spread_mm']:.1f} mm,"
                              f" angle spread {best['leave_one_out_angle_spread_deg']:.1f}°.")
            except (OSError, ValueError, KeyError, TypeError):
                pass
            raise CartonFitRejected(reason, folder) from error
        return folder/'object-pose.json'
    progress.update("oak_registration", "Locating the carton in the current OAK4 image on ROSmini.")
    default_windows = config["roi"], config["face_roi"]
    geometry = config.get("hydrogen_geometry")
    if geometry:
        # USB has separate optics, image orientation and search coordinates. No OAK4 window cache.
        try:
            return register_attempt(config, out, recipe, image, metadata, default_windows, feedback=True)
        except CartonFitRejected as rejected:
            if not config.get("gemini_enabled", False):
                raise
            def measure(number, windows, quad):
                try:
                    pose = register_attempt(config, out, recipe, image, metadata, windows,
                                            f"-hydrogen-{number}", feedback=True, quad=quad)
                    return pose, pose.parent
                except CartonFitRejected as error:
                    return None, error.registration
            preview = carton_hydrogen.tabletop_preview(image, native_size=geometry['native_size'],
                                                       image_window=geometry['image_window'])
            try:
                return carton_hydrogen.guide_measurements(preview, out, rejected.registration, measure,
                                                          geometry=geometry)[0]
            except ValueError as error:
                raise CartonFitRejected(str(error), rejected.registration) from error
    if window_cache is None or not config.get("camera_session"):
        return register_attempt(config, out, recipe, image, metadata, default_windows)

    calibration_sha = hashlib.sha256((out / "camera-session.json").read_bytes()).hexdigest()
    preview = signature = None
    if window_cache.is_file():
        preview = carton_hydrogen.tabletop_preview(image)
        signature = carton_hydrogen.scene_signature(preview)
        if windows := carton_hydrogen.cached_windows(window_cache, calibration_sha, signature):
            progress.update("oak_registration", "Fitting the current OAK4 image in previously successful search windows.")
            try:
                return register_attempt(config, out, recipe, image, metadata, windows, "-reused")
            except CartonFitRejected:
                progress.update("oak_registration", "Trying the standard search windows on the current OAK4 image.")

    try:
        return register_attempt(config, out, recipe, image, metadata, default_windows, feedback=True)
    except CartonFitRejected as primary_error:
        progress.update("oak_registration", "The standard carton fit was rejected. Asking Hydrogen to locate the carton or its front wall.")

        def measure(number, windows, quad):
            progress.update("oak_registration", f"Measuring the current photo with Hydrogen guidance (pass {number}).")
            suffix = "-hydrogen" if number == 1 else f"-hydrogen-{number}"
            try:
                pose = register_attempt(config, out, recipe, image, metadata, windows, suffix,
                                        feedback=True, quad=quad)
            except CartonFitRejected as rejected:
                progress.update("oak_registration", "Sending Hydrogen the rejected fit and its overlay for targeted refinement.")
                return None, rejected.registration
            return pose, pose.parent

        try:
            if preview is None:
                preview = carton_hydrogen.tabletop_preview(image)
                signature = carton_hydrogen.scene_signature(preview)
            pose, windows, quad = carton_hydrogen.guide_measurements(preview, out, primary_error.registration, measure)
        except (ValueError, OSError) as error:
            raise CartonFitRejected(f"{primary_error} {error}", primary_error.registration) from error
        try:
            if quad is None:
                carton_hydrogen.save_windows(window_cache, calibration_sha, signature, windows)
        except OSError as error:
            print(f"Could not save carton search windows: {error}", flush=True)
        return pose


def refine_mesh_cross_view(config, progress, recipe, views):
    import carton_multiview as multi

    names = ('oak4', 'oak_usb')
    secondary = config.get('secondary_camera', {})
    if not secondary.get('gemini_enabled') or not all(views.get(name, {}).get('pose') for name in names):
        return
    initial = [load_json(Path(views[name]['pose'])) for name in names]
    dimensions = multi.carton_dimensions(*initial)
    try:
        multi.select_pose([binding['T_world_object_candidate'] for binding in initial], dimensions=dimensions)
        return
    except multi.PoseDisagreement as error:
        report = dict(success=False, initial_comparison=error.comparison, initial_error=str(error))

    out = progress.output/'multiview-refinement'
    out.mkdir()
    progress.update('multiview_refinement', 'The cameras disagree. Remeasuring visible corner seams on both original photos.')
    retried = {}
    failures = {}
    def remeasure(name, camera):
        view = views[name]
        folder = out/name
        folder.mkdir()
        try:
            capture = dict(camera, session_copy=Path(view['session']))
            return name, register_current_carton(capture, Progress(folder), recipe, Path(view['image']),
                                                 Path(view['metadata'])), None
        except CartonFitRejected as error:
            return name, None, str(error)
    with ThreadPoolExecutor(max_workers=2) as pool:
        for name, pose_path, failure in pool.map(lambda pair: remeasure(*pair), zip(names, (config, secondary), strict=True)):
            if pose_path is not None:
                retried[name] = pose_path
            else:
                failures[name] = failure
    report.update(remeasured={name: str(path) for name, path in retried.items()}, failed_fits=failures)
    if not failures:
        candidates = [load_json(retried[name]) for name in names]
        try:
            _, comparison = multi.select_pose([binding['T_world_object_candidate'] for binding in candidates],
                                             dimensions=multi.carton_dimensions(*candidates))
        except multi.PoseDisagreement as error:
            report.update(comparison=error.comparison, error=str(error))
        else:
            report.update(success=True, comparison=comparison)
            for name, path in retried.items():
                views[name]['pose'] = str(path)
    write_session(out/'result.json', report)


def refine_cross_view(config, progress, recipe, views):
    """Remeasure current native pixels; never waive the camera disagreement."""
    if config.get('localization_method')=='mesh_landmarks':
        return refine_mesh_cross_view(config, progress, recipe, views)
    import carton_multiview as multi
    if not config['secondary_camera'].get('gemini_enabled') or not all(
            views.get(name, {}).get('pose') for name in ('oak4', 'oak_usb')):
        return
    dimensions = load_json(REPO/'uwa_cell_description/assets/carton_avocado_v1/asset.json')['dimensions_m']
    primary, other = [load_json(Path(views[name]['pose']))['T_world_object_candidate']
                      for name in ('oak4', 'oak_usb')]
    try:
        multi.select_pose([primary, other], dimensions=dimensions)
        return
    except multi.PoseDisagreement as error:
        initial_error = str(error)
    out = progress.output/'multiview-refinement'
    out.mkdir()
    comparisons = []
    view = views['oak4']

    def feedback(source, name, reason):
        target = out/name
        target.mkdir()
        report = load_json(source/'registration.json')
        report['error'] = ('Single-camera fit passed; cross-view comparison after 180-degree '
                           'symmetry alignment failed. Remeasure the visible printed wall, '
                           'without inventing a pose or changing thresholds: ' + reason)
        write_session(target/'registration.json', report)
        if (source/'fit-feedback.jpg').exists():
            shutil.copyfile(source/'fit-feedback.jpg', target/'fit-feedback.jpg')
        return target

    initial = feedback(Path(view['pose']).parent, 'initial-feedback', initial_error)
    fit_config = dict(config, session_copy=Path(view['session'])) if view.get('session') else config

    def measure(number, windows, quad):
        progress.update('multiview_refinement', f'Remeasuring the current OAK4 printed wall (pass {number}).')
        try:
            pose = register_attempt(fit_config, out, recipe, Path(view['image']), Path(view['metadata']),
                                    windows, f'-cross-view-{number}', feedback=True, quad=quad)
        except CartonFitRejected as error:
            return None, error.registration
        candidate = load_json(pose)['T_world_object_candidate']
        try:
            _, decision = multi.select_pose([candidate, other], dimensions=dimensions)
        except multi.PoseDisagreement as error:
            comparisons.append(dict(round=number, accepted=False, **error.comparison))
            return None, feedback(pose.parent, f'comparison-feedback-{number}', str(error))
        comparisons.append(dict(round=number, accepted=True, **decision))
        return pose, pose.parent

    try:
        result = carton_hydrogen.guide_measurements(
            carton_hydrogen.tabletop_preview(Path(view['image'])), out, initial, measure)
    except (ValueError, RuntimeError, OSError) as error:
        write_session(out/'result.json', dict(success=False, error=str(error), comparisons=comparisons))
        return  # Preserve original measurements; the normal comparison still rejects them.
    previous = view['pose']
    view['pose'] = str(result[0])
    write_session(out/'result.json', dict(success=True, original_pose=previous,
                                        pose=view['pose'], comparisons=comparisons))


def _usb_capture_task(secondary, usb_out, progress):
    usb_out.mkdir(exist_ok=True)
    try:
        session = validate_session(load_json(secondary['camera_session']), secondary['intrinsics'])
        write_session(usb_out/'camera-session.json', session)
        configured = dict(secondary, session_copy=usb_out/'camera-session.json')
        progress.update('usb_capture', 'Capturing a current native OAK Pro view of the stationary carton.')
        usb_image, usb_metadata = capture_usb(usb_out, 'initial', configured)
        view = dict(image=str(usb_image), metadata=str(usb_metadata),
                    intrinsics=str(configured['intrinsics']), session=str(configured['session_copy']))
        return configured, view, usb_image, usb_metadata
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        progress.update('usb_unavailable', f'OAK Pro unavailable; retaining the existing strict OAK4 fit: {error}')
        return secondary, dict(unavailable=str(error)), None, None


class SpeculativeProjection:
    """Own the optional second-view process while both metric fits are underway."""

    def __init__(self, config, progress):
        self.enabled = config.get('secondary_camera', {}).get('gemini_enabled') is True
        self.progress = progress
        self.output = progress.output/'multiview-projection'
        self.views = {}
        self.process = None
        self.closed = False
        self.lock = threading.Lock()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def record(self, name, view, recipe):
        if not self.enabled:
            return
        with self.lock:
            if self.closed or self.process is not None:
                return
            self.views[name] = dict(view)
            if len(self.views) != 2 or sum(bool(view.get('pose')) for view in self.views.values()) != 1:
                return
            peer = next(view for view in self.views.values() if not view.get('pose'))
            if not (peer.get('image') and peer.get('session')) or peer.get('fit_rejected'):
                return
            out = self.progress.output
            manifest = out/'multiview-projection-input.json'
            try:
                write_session(manifest, dict(description=str(recipe/'hardware.urdf'), views=self.views,
                                             gemini_enabled=True))
                command = offline_tool('carton_multiview.py', '--manifest', manifest, '--output', self.output,
                                       '--project-only')
                with (out/'multiview-projection.log').open('w') as log:
                    self.process = subprocess.Popen(
                        command, cwd=WORKSPACE, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
                        start_new_session=True)
            except OSError as error:
                self.closed = True
                print(f'Could not start speculative second-view verification: {error}', file=sys.stderr, flush=True)
                return
            self.progress.update('multiview_registration', 'Checking the projected carton while the other camera fit runs.')

    def result(self, views):
        if self.process is None:
            return None
        if sum(bool(view.get('pose')) for view in views.values()) != 1:
            self.close()
            return None
        try:
            return self.output if self.process.wait(timeout=60) == 0 else None
        except subprocess.TimeoutExpired:
            self.close()
            return None

    def close(self):
        with self.lock:
            self.closed = True
            process, self.process = self.process, None
        if process is None:
            return
        process.stdin.close()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


def _finalize_multiview(config, progress, recipe, views, *, prechecked=None):
    out = progress.output
    secondary = config["secondary_camera"]
    refine_cross_view(config, progress, recipe, views)
    manifest = out/'multiview-input.json'
    write_session(manifest, dict(description=str(recipe/'hardware.urdf'), views=views,
                                 gemini_enabled=secondary.get('gemini_enabled', False)))
    progress.update('multiview_decision', 'Comparing accepted poses, or checking the projected carton in the weaker view.')
    try:
        result = json.loads(logged_command(offline_tool('carton_multiview.py', '--manifest', manifest,
            '--output', out/'multiview', *(['--prechecked', prechecked] if prechecked is not None else [])),
            out/'multiview.log', 90, separate_stdout=True))
    except RuntimeError as error:
        decision = out/'multiview/decision.json'
        quota = carton_hydrogen.INDIVIDUAL_QUOTA_REACHED
        if decision.is_file() and load_json(decision).get('error') == quota:
            raise RuntimeError(quota) from error
        raise
    progress.update('multiview_decision', f"Carton pose: {result['mode']} · metric source: {result['primary_camera']}.")
    return Path(result['pose'])


def register_multiview(config, progress, recipe, image, metadata, *, window_cache=None):
    out = progress.output
    secondary = config["secondary_camera"]
    views = {"oak4": dict(image=str(image), metadata=str(metadata), intrinsics=str(config['intrinsics']))}
    if config.get('camera_session'):
        views['oak4']['session'] = str(out/'camera-session.json')
    usb_out = out/'oak-usb'
    secondary, views['oak_usb'], usb_image, usb_metadata = _usb_capture_task(secondary, usb_out, progress)
    peer_flag = out/'.multiview-peer-accepted'
    peer_flag.unlink(missing_ok=True)

    def run_fit(name, view_config, view_progress, photo, meta, cache):
        progress.update('multiview_registration', f'Measuring the carton independently in {name}.')
        try:
            pose = str(register_current_carton(view_config, view_progress, recipe, photo, meta,
                                               window_cache=cache, peer_accepted_flag=peer_flag))
            peer_flag.write_text(f'{name}\n')
            result = dict(pose=pose)
        except CartonFitRejected as error:
            result = dict(fit_rejected=str(error))
        projection.record(name, dict(views[name], **result), recipe)
        return name, result

    tasks = [('oak4', config, progress, image, metadata, window_cache)]
    if usb_image is not None:
        tasks.append(('oak_usb', secondary, Progress(usb_out), usb_image, usb_metadata, None))
    with ThreadPoolExecutor(max_workers=len(tasks)) as pool, SpeculativeProjection(config, progress) as projection:
        for name, view in views.items():
            projection.record(name, view, recipe)
        for name, outcome in pool.map(lambda args: run_fit(*args), tasks):
            views[name].update(outcome)
        return _finalize_multiview(config, progress, recipe, views, prechecked=projection.result(views))


def select_near_carton_ends(pose_path, output):
    """Resolve the measured carton's 180-degree symmetry for the two holders."""
    import numpy as np
    from carton_multiview import carton_dimensions, half_turn

    pose = load_json(pose_path)
    if pose.get('binding_kind') != 'per_arm_camera':
        return pose_path
    frames = pose['T_world_base_by_arm']
    front_to_rear = np.asarray(frames['right_rear'])[:3, 3] - np.asarray(frames['right_front'])[:3, 3]
    if np.asarray(pose['T_world_object_candidate'])[:3, 0] @ front_to_rear >= 0.:
        return pose_path

    rotation = half_turn(carton_dimensions(pose))
    for key in ('T_camera_object', 'T_world_object_candidate'):
        pose[key] = (np.asarray(pose[key]) @ rotation).tolist()
    pose['world_object_by_arm'] = {
        arm: (np.asarray(transform) @ rotation).tolist() for arm, transform in pose['world_object_by_arm'].items()
    }
    pose['grasp_orientation_selection'] = 'Equivalent 180 degree representation; each right arm uses the nearer carton end.'
    pose['source_inputs'][str(pose_path.resolve())] = hashlib.sha256(pose_path.read_bytes()).hexdigest()
    write_session(output, pose)
    return output


def prepare_local_approach(program, progress, config, observations, status, checker_prefix, camera, *, window_cache=None):
    out = progress.output
    progress.update("oak_capture", "Capturing a current native OAK4 photo for carton registration.")
    recipe_program = config.get('grasp_program') or (WEIGH_PROGRAM if config.get('weigh_after_grasp',False) else program)
    measured = config.get('localization_method') == 'mesh_landmarks' and recipe_program != 'carton-supported-simulation-v1'
    cache_command = offline_tool("prepare_carton_recipe.py", "--program", recipe_program, "--cache-dir", RECIPE_CACHE,
                                 *(['--measured-carton'] if measured else []))
    with ThreadPoolExecutor(max_workers=1) as workers:
        recipe_ready = workers.submit(logged_command, cache_command, out / "static-recipe.log", 120,
                                      separate_stdout=True)
        image, metadata = capture_oak(out, "initial", camera)
        recipe = Path(json.loads(recipe_ready.result())["recipe"])

    if config.get("secondary_camera"):
        pose = register_multiview(config, progress, recipe, image, metadata, window_cache=window_cache)
    else:
        pose = register_current_carton(config, progress, recipe, image, metadata, window_cache=window_cache)
    pose = select_near_carton_ends(pose, out / 'carton-near-ends.json')

    progress.update("offline_plan", "Planning and checking both arm paths on ROSmini.")
    plan = out / "plan"
    command = offline_tool("run_carton_cycle.py", "--plan-only", "--recipe", recipe,
                           "--observations", observations, "--object-pose", pose,
                           "--speed-percent", status["settings"]["speed_percent"], "--output", plan,
                           *(['--weigh'] if config.get('weigh_after_grasp',False) else []),
                           checker_prefix=checker_prefix)
    try:
        logged_command(command, out / "offline-plan.log", 240)
    except RuntimeError as error:
        report = plan / "workflow.json"
        if report.is_file() and (reason := load_json(report).get("error")):
            raise ValueError(f"ROSmini planning failed. {reason}") from error
        raise
    return plan, image, metadata


def _query_n100_description_share(out):
    resources = []
    if os.environ.get('UWA_PROTECTION_BACKEND') == 'minimal':
        query = ("import json; from pathlib import Path; from ament_index_python.packages import get_package_share_directory; "
                 "p=Path(get_package_share_directory('uwa_cell_description')); "
                 "print(json.dumps(dict(share=str(p),source=str((p/'meshes/collision/2f_85/robotiq_base.stl').resolve(strict=True).parents[3]), "
                 "tasks=str(Path('setup/tasks').resolve(strict=True)))))")
        locations = json.loads(logged_command(n100('source "$1/scripts/control_env.bash"\npython3 -c "$2"\n', CELL, query),
                                             out/'n100-description-share.log', 20, separate_stdout=True))
        for kind, option in (('share', '--description-share'), ('source', '--description-source'),
                             ('tasks', '--target-tasks-root')):
            path = Path(locations[kind])
            if not path.is_absolute() or '..' in path.parts:
                raise ValueError('N100 returned an invalid model or task path')
            resources.extend([option, path])
    return resources


def transfer_approach(remote, target_workspace, plan, image, metadata, config, out, checker_prefix, *,
                      description_resources=None):
    destination = remote_location(remote+'/')
    handoff = out / "handoff"
    handoff.mkdir()
    prepared = handoff / "prepared"
    resources = _query_n100_description_share(out) if description_resources is None else list(description_resources)
    command = offline_tool("stage_carton_plan.py", "--plan", plan, "--output", prepared,
                           "--target-root", target_workspace / remote / "prepared",
                           "--target-workspace", target_workspace, *resources, checker_prefix=checker_prefix)
    logged_command(command, out / "stage-approach.log", 60)

    inputs = handoff / "input"
    inputs.mkdir()
    for file, name in ((image, "standard.png"), (metadata, "metadata.json"),
                       (config["intrinsics"], "intrinsics.json")):
        shutil.copyfile(file, inputs / name)
    sources = [prepared, inputs]
    reference_dir = handoff / "camera-reference"
    reference_dir.mkdir()
    options = []
    if config.get("camera_session"):
        shutil.copyfile(out / "camera-session.json", reference_dir / "camera-session.json")
        options.extend(["--camera-session", f"{remote}/camera-reference/camera-session.json"])
    elif reference := config.get("camera_reference_pose"):
        shutil.copyfile(reference, reference_dir / "object-pose.json")
        shutil.copyfile(reference.with_name("registration.json"), reference_dir / "registration.json")
        options.extend(["--camera-reference-pose", f"{remote}/camera-reference/object-pose.json"])
    if options:
        sources.append(reference_dir)
    command = ["/usr/bin/scp", *SSH_OPTIONS, "-r", *sources, destination]
    logged_command(command, out / "upload-approach.log", 100)
    return options


def wait_for_entry_photo_clock(progress, metadata):
    finished = datetime.fromisoformat(load_json(metadata)['finished_at'])
    if finished.utcoffset() is None or not math.isfinite(finished.timestamp()):
        raise ValueError('The entry photo needs a valid time with a timezone.')
    progress.update('contact_image_check', 'Waiting for the N100 clock to reach the entry photo timestamp.')
    command = n100('exec /usr/bin/python3 -c "$1" "$2"\n', ENTRY_PHOTO_CLOCK_CHECK, finished.timestamp())
    logged_command(command, progress.output/'n100-entry-photo-clock.log', 22)


def upload_entry_for_review(progress, remote, image, metadata, config, pose, plan, entry_report):
    out = progress.output
    attachments = [metadata]
    if entry_report.get("entry_state_sha256") and entry_report.get("entry_final_positions"):
        display = image.with_name("entry-display.jpg")
        manifest = image.with_name("entry-display.json")
        camera_options = ["--camera-session", out / "camera-session.json"] if config.get("camera_session") else []
        command = offline_tool("carton_entry_preview.py", "--image", image, "--output", display,
                               "--metadata", metadata, "--intrinsics", config["intrinsics"],
                               "--entry-review", plan / "review-entry.json", "--object-pose", pose,
                               "--positions", out / "n100-motion-workflow.json", *camera_options)
        try:
            with image.open("rb") as source:
                original_sha256 = hashlib.file_digest(source, "sha256").hexdigest()
            metadata_sha256 = hashlib.sha256(metadata.read_bytes()).hexdigest()
            logged_command(command, out / "entry-preview.log", 15)
            write_session(manifest, dict(schema_version=1, entry_state_sha256=entry_report["entry_state_sha256"],
                original_sha256=original_sha256, metadata_sha256=metadata_sha256,
                display_sha256=hashlib.sha256(display.read_bytes()).hexdigest()))
        except (OSError, RuntimeError, ValueError) as error:
            (out / "entry-preview-fallback.log").write_text(str(error) + "\n")
        else:
            attachments.extend((display, manifest))
    upload(f"{remote}/entry/", image, out / "upload-entry.log", *attachments)
    wait_for_entry_photo_clock(progress, metadata)


def request_review(progress, remote_run, stage, *args):
    command = n100(f"""source {shlex.quote(str(CELL / 'scripts/control_env.bash'))}
# Avoid competing with the controller-manager and guard callbacks on the N100.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -u {shlex.quote(str(CELL / 'tools/run_carton_cycle.py'))} "$@"
""", "--output", remote_run, "--execute", *args)
    waiting = f"WAITING_FOR_{stage.upper()}_REVIEW "
    log_path = progress.output / f"n100-{stage}.log"
    with log_path.open("w") as log, subprocess.Popen(
        command, cwd=WORKSPACE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    ) as process:
        for line in process.stdout:
            log.write(line)
            log.flush()
            if line.startswith(waiting):
                progress.update(f"{stage}_review", f"Review and approve this {stage} in UWA Robot Power.")
            elif line.startswith(f"REVIEW_ACCEPTED_{stage.upper()} "):
                progress.update(f"n100_{stage}", f"Review accepted. Executing the {stage} step on the N100.")
        code = process.wait()
    if code == 255:
        raise RuntimeError("N100 connection was interrupted. Check Motion review and Safety log for the run state.")
    report_command = n100('exec cat -- "$1"\n', f"{remote_run}/workflow.json")
    report = json.loads(logged_command(report_command, progress.output / f"n100-{stage}-workflow.json", 20))
    if code:
        raise RuntimeError(report.get("error") or report.get("last_image_error") or f"N100 {stage} failed. See {log_path.name}.")
    return report


def run_live(program, progress, config_path):
    out = progress.output
    progress.update("live_preflight", "Checking the configured optics, N100 runtime and work-area release.")
    config = live_inputs(config_path)
    if (program == PROGRAM and config.get('weigh_after_grasp') and not config.get('grasp_program')
            and config.get('localization_method') == 'mesh_landmarks'):
        from carton_geometry import PILOT_CORNER_LIMIT_MM
        config['corner_limit_mm'] = PILOT_CORNER_LIMIT_MM
        secondary = config.get('secondary_camera')
        if secondary and secondary.get('localization_method') == 'mesh_landmarks':
            secondary['corner_limit_mm'] = PILOT_CORNER_LIMIT_MM
    window_cache = None
    if config_path.with_name("carton-hydrogen.enabled").is_file():
        window_cache = config_path.with_name("carton-hydrogen-windows.json")
    if session_path := config.get("camera_session"):
        if not session_path.is_file():
            raise ValueError("Calibrate the OAK4 before starting the carton program.")
        session = validate_session(load_json(session_path), config["intrinsics"])
        write_session(out / "camera-session.json", session)
    preflight_options={}
    if config.get('weigh_after_grasp',False):preflight_options['weigh']=True
    if config.get('localization_method')=='mesh_landmarks':preflight_options['geometry']=True
    if config.get('grasp_program'):preflight_options['grasp_program']=config['grasp_program']
    remote = f"setup/tasks/skill-library-carton-{uuid.uuid4().hex}"
    (out / "n100-run.txt").write_text(remote + "\n")
    camera = carton_camera(out, config["focus"])
    recipe_program = config.get('grasp_program') or (WEIGH_PROGRAM if config.get('weigh_after_grasp',False) else program)
    measured = config.get('localization_method') == 'mesh_landmarks' and recipe_program != 'carton-supported-simulation-v1'
    cache_command = offline_tool("prepare_carton_recipe.py", "--program", recipe_program, "--cache-dir", RECIPE_CACHE,
                                 *(['--measured-carton'] if measured else []))
    camera_stop_started = False
    try:
        abort = threading.Event()
        peer_flag = (out / ".multiview-peer-accepted") if config.get("secondary_camera") else None
        if peer_flag is not None:
            peer_flag.unlink(missing_ok=True)

        def n100_task():
            try:
                target_ws, st, prefix = n100_preflight(out, program, **preflight_options)
                obs = observe_start(remote, out, st["session_id"], progress)
                return target_ws, st, prefix, obs
            except BaseException:
                abort.set()
                raise

        def recipe_task():
            return Path(json.loads(logged_command(cache_command, out / "static-recipe.log", 120,
                                                  separate_stdout=True))["recipe"])

        def oak4_task(recipe_future):
            if config.get('depth_geometry'):
                progress.update('oak_capture','Recording aligned Stereo HDR and RGB HQ HDR of the stationary carton before native pose photos.')
                depth=json.loads(logged_command(offline_tool('capture_carton_depth.py','--output',out/'rgbd',
                    '--focus',config['focus']),out/'rgbd-capture.log',180,separate_stdout=True))
                config['_rgbd_directory']=Path(depth['directory'])
            camera.start()
            progress.update("oak_capture", "Capturing a current native OAK4 photo for carton registration.")
            image, metadata = capture_oak(out, "initial", camera)
            if abort.is_set():
                return image, metadata, None
            recipe = recipe_future.result()
            view = dict(image=str(image), metadata=str(metadata), intrinsics=str(config['intrinsics']))
            if config.get('camera_session'):
                view['session'] = str(out/'camera-session.json')
            if config.get("secondary_camera"):
                projection.record('oak4', view, recipe)
                progress.update('multiview_registration', 'Measuring the carton independently in oak4.')
                try:
                    view['pose'] = str(register_current_carton(config, progress, recipe, image, metadata,
                                                               window_cache=window_cache, peer_accepted_flag=peer_flag))
                    peer_flag.write_text('oak4\n')
                except CartonFitRejected as error:
                    view['fit_rejected'] = str(error)
                if not abort.is_set():
                    projection.record('oak4', view, recipe)
                return image, metadata, view
            pose = register_current_carton(config, progress, recipe, image, metadata, window_cache=window_cache)
            return image, metadata, pose

        def usb_task(recipe_future):
            usb_out = out/'oak-usb'
            secondary, view, usb_image, usb_metadata = _usb_capture_task(config["secondary_camera"], usb_out, progress)
            if usb_image is None or abort.is_set():
                return view
            recipe = recipe_future.result()
            projection.record('oak_usb', view, recipe)
            progress.update('multiview_registration', 'Measuring the carton independently in oak_usb.')
            try:
                view['pose'] = str(register_current_carton(secondary, Progress(usb_out), recipe, usb_image, usb_metadata,
                                                           peer_accepted_flag=peer_flag))
                if peer_flag is not None:
                    peer_flag.write_text('oak_usb\n')
            except CartonFitRejected as error:
                view['fit_rejected'] = str(error)
            if not abort.is_set():
                projection.record('oak_usb', view, recipe)
            return view

        with ThreadPoolExecutor(max_workers=4) as pool, SpeculativeProjection(config, progress) as projection:
            n100_future = pool.submit(n100_task)
            recipe_future = pool.submit(recipe_task)
            oak4_future = pool.submit(oak4_task, recipe_future)
            usb_future = pool.submit(usb_task, recipe_future) if config.get("secondary_camera") else None
            target_workspace, status, checker_prefix, observations = n100_future.result()
            recipe = recipe_future.result()
            image, metadata, oak4_result = oak4_future.result()
            if usb_future is not None:
                views = dict(oak4=oak4_result, oak_usb=usb_future.result())
                pose = _finalize_multiview(config, progress, recipe, views, prechecked=projection.result(views))
            else:
                pose = oak4_result

        pose = select_near_carton_ends(pose, out / 'carton-near-ends.json')
        registration = load_json(pose)
        quality = registration.get("localization_quality")
        if quality:
            quality = dict(quality, camera=registration.get("multiview", {}).get("primary_camera", "oak4"))
        message = "Planning and checking both arm paths on ROSmini."
        if quality and quality["required_extended_limit"]:
            message += (f" Accepted corner residual {quality['max_corner_error_mm']:.1f} mm"
                        f" using the {quality['corner_limit_mm']} mm limit.")
        progress.update("offline_plan", message, localization_quality=quality)
        plan = out / "plan"
        command = offline_tool("run_carton_cycle.py", "--plan-only", "--recipe", recipe,
                               "--observations", observations, "--object-pose", pose,
                               "--speed-percent", status["settings"]["speed_percent"], "--output", plan,
                               *(['--weigh'] if config.get('weigh_after_grasp',False) else []),
                               checker_prefix=checker_prefix)
        with ThreadPoolExecutor(max_workers=1) as share_pool:
            desc_future = share_pool.submit(_query_n100_description_share, out)
            try:
                logged_command(command, out / "offline-plan.log", 240)
            except RuntimeError as error:
                report = plan / "workflow.json"
                if report.is_file() and (reason := load_json(report).get("error")):
                    raise ValueError(f"ROSmini planning failed. {reason}") from error
                raise
            description_resources = desc_future.result()
        if config.get('air_demo_after_grasp'):
            progress.update('offline_followup','Reusing the qualified drawing sequence and checking the new acquisition/return connectors before any approach.')
            logged_command(offline_tool('prepare_carton_air_followup.py','--plan',plan,
                '--output',out/'air-followup','--job','carton-air-followup-'+out.name[:12]),
                out/'air-followup.log',1500)
        progress.update("n100_approach", "Sending the checked trajectories to the N100 for motion review.")
        options = transfer_approach(remote, target_workspace, plan, image, metadata, config, out, checker_prefix,
                                    description_resources=description_resources)

        if config.get('air_demo_after_grasp'):
            options.extend(['--risk','high','--reason','New simulation-referenced grasp for the complete empty-tool carton trial; the whole followup has been qualified before this approach.'])
        cycle = f"{remote}/cycle"
        report = request_review(progress, cycle, "motion", "--prepared-approach", target_workspace / remote / "prepared",
                                "--expected-scene-session", status["session_id"],
                                "--expected-observations", f"{remote}/observed/observations.json",
                                "--image", f"{remote}/input/standard.png",
                                "--metadata", f"{remote}/input/metadata.json",
                                "--intrinsics", f"{remote}/input/intrinsics.json", *options)
        if report.get("phase") != "WAITING_VISUAL_REVIEW":
            raise ValueError("The N100 did not confirm the completed open entry for this run.")

        with ThreadPoolExecutor(max_workers=2) as entry_workers:
            if config.get('weigh_after_grasp', False) and report.get('entry_state_sha256'):
                def precapture_force_reference():
                    tag = ("import json,sys; p=sys.argv[1]; d=json.loads(open(p).read()); "
                           "d['entry_state_sha256']=sys.argv[2]; open(p,'w').write(json.dumps(d,indent=2)+'\\n')")
                    cmd = n100(
                        f"source {shlex.quote(str(CELL / 'scripts/control_env.bash'))}\n"
                        f"export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1\n"
                        f"/usr/bin/python3 {shlex.quote(str(CELL / 'tools/carton_weigh_phase.py'))} "
                        f"reference --output {shlex.quote(f'{cycle}/force-reference')} && "
                        f"/usr/bin/python3 -c {shlex.quote(tag)} "
                        f"{shlex.quote(f'{cycle}/force-reference/result.json')} "
                        f"{shlex.quote(report['entry_state_sha256'])}\n"
                    )
                    logged_command(cmd, out / "n100-force-reference.log", 20)

                # The contact runner collects the reference itself if this attempt fails.
                # Leaving the pool waits for the attempt before the contact runner starts.
                entry_workers.submit(precapture_force_reference)
            progress.update("oak_entry_capture", "Capturing the actual open entry for the operator's contact review.")
            image, metadata = capture_oak(out, "entry", camera)
            entry_upload = entry_workers.submit(upload_entry_for_review, progress, remote, image, metadata,
                                                config, pose, plan, report)
            camera_stop_started = True
            camera.stop()
            entry_upload.result()
    finally:
        if not camera_stop_started:
            camera.stop()
    progress.update("n100_contact", "Sending the current open-entry image to UWA Robot Power.")
    report = request_review(progress, cycle, "contact", "--close-after-review",
                            "--entry-image", f"{remote}/entry/standard.png",
                            "--entry-metadata", f"{remote}/entry/metadata.json")
    if report.get("phase") not in {"SUPPORTED_CONTACT_HELD","CARTON_LIFTED_AND_WEIGHED","CARTON_LIFTED_WEIGHING_UNAVAILABLE"} or report.get("success") is not True:
        raise ValueError("The N100 did not confirm the supported contact hold.")
    air_result=None
    if config.get('air_demo_after_grasp'):
        from run_carton_air_followup import execute_followup
        air_result=execute_followup(progress,out/'air-followup',plan,remote,target_workspace,status)
    if report['phase'].startswith('CARTON_LIFTED'):
        result=report.get('weighing')
        message=('Lift completed; weighing unavailable: '+str(report.get('measurement_error')) if not result else
            f"Lift completed. Estimated mass {result['mass_kg']:.2f} kg; {result['assessment']}. Sample scatter is not absolute accuracy."
            if result['mass_kg'] is not None else 'Lift completed; differential mass invalid. Check measurement settings.')
        progress.update('weighing_complete',message,weighing=result)
        return dict(remote_run=cycle,contact='Both grippers closed and joint20mm lift completed.',
                    weighing=result,measurement_available=report['measurement_available'],
                    measurement_error=report.get('measurement_error'),air_demo=air_result,
                    localization_quality=quality)
    return {
        "remote_run": cycle,
        "contact": "N100 confirmed supported contact hold after operator review.",
        "localization_quality": quality,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("demo", "drawing_demo", "drawing_plan", "live", "calibrate"), required=True)
    parser.add_argument("--program", choices=(PROGRAM, CAMERA_PROGRAM), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--live-config", type=Path)
    parser.add_argument("--trajectory-catalog", type=Path)
    parser.add_argument("--observations", type=Path)
    parser.add_argument("--object-pose", type=Path)
    parser.add_argument("--local-replay", action="store_true")
    args = parser.parse_args()
    if args.program == CAMERA_PROGRAM and args.mode != "calibrate":
        parser.error("The OAK4 camera calibration program uses --mode calibrate.")
    if args.mode == "drawing_plan" and not (args.observations and args.object_pose and args.trajectory_catalog):
        parser.error("Drawing planning requires saved observations, object pose and trajectory catalog.")
    if args.mode != "drawing_plan" and (args.observations or args.object_pose or args.local_replay):
        parser.error("Saved planning inputs and --local-replay require --mode drawing_plan.")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    marker = output / ".program-run"
    with marker.open("x"):
        pass
    progress = Progress(output)
    progress.update("setup", "Starting OAK4 camera calibration." if args.program == CAMERA_PROGRAM
                    else "Starting the selected carton program.")
    try:
        if args.mode == "demo":
            result = run_demo(args.program, progress, trajectory_catalog=args.trajectory_catalog)
            message = "Recorded carton pose, checked approach and wrist diagnostic completed."
        elif args.mode == "drawing_demo":
            result = run_drawing_demo(progress, args.trajectory_catalog)
            message = "Offline drawing sequence checked."
        elif args.mode == "drawing_plan":
            result = run_drawing_plan(progress, args)
            message = "Acquisition and complete drawing sequence checked offline."
        elif args.mode == "calibrate":
            result = calibrate_camera(progress, args.live_config)
            message = "Right table camera reference saved for 12 hours."
        else:
            result = run_live(args.program, progress, args.live_config)
            message = ("Carton air trial completed; no tool was picked up and the carton remains held."
                       if result.get('air_demo') else "Supported carton contact is held.")
    except (ValueError, KeyError, OSError, RuntimeError, TypeError, KeyboardInterrupt) as error:
        message = str(error) or "Program interrupted."
        progress.update("failed", message, error=message)
        return 1
    if args.trajectory_catalog and args.mode in {"demo", "drawing_demo", "live"}:
        try:
            from carton_library_reuse import record_completed, record_offline_followup

            completed_at = datetime.now(timezone.utc).isoformat()
            if args.mode == "drawing_demo":
                result["trajectory_catalog"] = record_offline_followup(args.trajectory_catalog, output, completed_at)
            else:
                result["trajectory_catalog"] = record_completed(
                    args.trajectory_catalog, output, completed_at=completed_at,
                    status="real_executed" if args.mode == "live" else "offline_qualified",
                    followup=bool(result.get("air_demo")))
        except (OSError, ValueError, KeyError, TypeError) as error:
            print(f"Trajectory catalog: {error}", file=sys.stderr)
            result["trajectory_catalog_error"] = str(error)
    progress.update("done", message, result=result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
