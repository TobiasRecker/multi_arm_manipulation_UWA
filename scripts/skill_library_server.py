#!/usr/bin/env python3
"""Serve the UWA program library on the workstation's loopback interface."""

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
from threading import Thread
from urllib.parse import parse_qs, unquote
from uuid import uuid4


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from carton_asset import FILES as CARTON_ASSET_FILES, FILE_URL as CARTON_ASSET_FILE_URL
from carton_camera_session import validate_session
from cell_registry import CellRegistry
from cell_registry_agent import CellRegistryAgentManager
from run_carton_corners import (
    PROGRAM as CORNER_PROGRAM, catalog as corner_catalog, validate_request as corner_request,
)
from run_probe import PROGRAM as PROBE_PROGRAM, catalog as probe_catalog, validate_request as probe_request
from run_carton_program import live_inputs, CAMERA_PROGRAM, DRAWING_REPLAY
from run_multi_camera_program import PROGRAM as MULTI_CAMERA_PROGRAM
from run_pen_program import PROGRAM as PEN_PROGRAM, availability as pen_availability
from run_carton_drawing_continuation import (
    PROGRAM as DRAWING_PROGRAM, catalog as drawing_catalog, validate_request as drawing_request,
)
from run_carton_sync_grasp import (
    MODES as SYNC_MODES, PROGRAM as SYNC_PROGRAM, catalog as sync_catalog, validate_pilot_request,
)
from run_return_home import PROGRAM as HOME_PROGRAM, catalog as home_catalog, validate_request as home_request
from object_scan_library import Scans, catalog as scan_catalog
from tool_operations_catalog import registered_properties_files
from published_motion import (DRAWING_PREVIEW, PREVIEWS as MODEL_PREVIEWS, WOOD_PLAN_URL, WOOD_PREVIEW,
                              WOOD_PROGRAM, checked_wood_plan, preferred_drawing_reference)

WORKSPACE = ROOT.parents[1]
PROGRAM_ID = "carton-supported-v1"
RUN_ID = re.compile(r"[a-f0-9]{32}")
RUN_ARTIFACTS = {
    "drawing_preview": (DRAWING_PROGRAM, "drawing/viewer.html", "text/html; charset=utf-8"),
    "drawing_proof": (DRAWING_PROGRAM, "drawing/hardware_0p1/proof.json", "application/json"),
    "corner_preview": (CORNER_PROGRAM, "corners/viewer.html", "text/html; charset=utf-8"),
    "corner_proof": (CORNER_PROGRAM, "corners/plan.json", "application/json"),
    "corner_benchmark": (CORNER_PROGRAM, "corners/benchmark.json", "application/json"),
    "corner_result": (CORNER_PROGRAM, "execution/result.json", "application/json"),
    "corner_trace": (CORNER_PROGRAM, "execution/contact-trace.jsonl", "text/plain; charset=utf-8"),
    "probe_preview": (PROBE_PROGRAM, "probe/viewer.html", "text/html; charset=utf-8"),
    "probe_proof": (PROBE_PROGRAM, "probe/plan.json", "application/json"),
    "probe_result": (PROBE_PROGRAM, "execution/result.json", "application/json"),
    "probe_trace": (PROBE_PROGRAM, "execution/force-trace.jsonl", "text/plain; charset=utf-8"),
    "sync_preview": (SYNC_PROGRAM, "sync/viewer.html", "text/html; charset=utf-8"),
    "sync_proof": (SYNC_PROGRAM, "sync/proof.json", "application/json"),
    "sync_mock": (SYNC_PROGRAM, "sync/mock-result.json", "application/json"),
    "sync_photo": (SYNC_PROGRAM, "pilot-photo.jpg", "image/jpeg"),
    "sync_review": (SYNC_PROGRAM, "pilot-review.json", "application/json"),
    "sync_execution": (SYNC_PROGRAM, "execution/result.json", "application/json"),
}
PREVIEWS = {"oak_preview", "right_front_preview", "right_rear_preview", "camera_preview",
            "usb_preview", "cross_view_preview", "pen_preview"}
STATIC = {
    "/": (ROOT / "scripts/skill_library/index.html", "text/html; charset=utf-8"),
    "/index.html": (ROOT / "scripts/skill_library/index.html", "text/html; charset=utf-8"),
    "/styles.css": (ROOT / "scripts/skill_library/styles.css", "text/css; charset=utf-8"),
    "/app.js": (ROOT / "scripts/skill_library/app.js", "text/javascript; charset=utf-8"),
    "/object-scan.js": (ROOT / "scripts/skill_library/object-scan.js", "text/javascript; charset=utf-8"),
    "/scan-textures.js": (ROOT / "scripts/skill_library/scan-textures.js", "text/javascript; charset=utf-8"),
    "/cell-registry.js": (ROOT / "scripts/skill_library/cell-registry.js", "text/javascript; charset=utf-8"),
    "/assets/carton.png": (ROOT / "output/images/carton_in_virtual_cell.png", "image/png"),
    "/assets/carton-grasp.mp4": (ROOT / "output/videos/carton_grasp_preview.mp4", "video/mp4"),
    "/assets/carton-grasp-poster.jpg": (ROOT / "output/images/carton_grasp_poster.jpg", "image/jpeg"),
    "/assets/carton-air-trial.mp4": (ROOT / "output/videos/carton_air_trial_preview.mp4", "video/mp4"),
    "/assets/carton-air-trial-poster.jpg": (ROOT / "output/images/carton_air_trial_poster.jpg", "image/jpeg"),
    "/assets/return-home.mp4": (ROOT / "output/videos/return_home_preview.mp4", "video/mp4"),
    "/assets/return-home-poster.jpg": (ROOT / "output/images/return_home_poster.jpg", "image/jpeg"),
    "/assets/pen-grasp.mp4": (ROOT / "output/videos/pen_grasp_preview.mp4", "video/mp4"),
    "/assets/pen-grasp-poster.jpg": (ROOT / "output/images/pen_grasp_poster.jpg", "image/jpeg"),
    "/assets/oak-calibration.mp4": (ROOT / "output/videos/oak_calibration_preview.mp4", "video/mp4"),
    "/assets/oak-calibration-poster.jpg": (ROOT / "output/images/oak_calibration_poster.jpg", "image/jpeg"),
    "/assets/multi-camera.mp4": (ROOT / "output/videos/multi_camera_preview.mp4", "video/mp4"),
    "/assets/multi-camera-poster.jpg": (ROOT / "output/images/multi_camera_poster.jpg", "image/jpeg"),
    "/assets/object-scan.mp4": (ROOT / "output/videos/object_scan_preview.mp4", "video/mp4"),
    "/assets/object-scan-poster.jpg": (ROOT / "output/images/object_scan_poster.jpg", "image/jpeg"),
    **{CARTON_ASSET_FILE_URL + name: entry for name, entry in CARTON_ASSET_FILES.items()},
    **registered_properties_files(),
}
STAGES = [
    {"id": "snapshot", "title": "Read the robot state", "description": "Read the joints and grippers on the N100 and check readiness on ROSmini."},
    {"id": "capture", "title": "Capture the scene", "description": "Acquire current native OAK4 and OAK Pro images when both references are available. Keep the carton still."},
    {"id": "registration", "title": "Locate the carton", "description": "Average agreeing accepted camera poses, or use one strict fit with a second-view presence/occlusion check."},
    {"id": "planning", "title": "Plan both arms", "description": "Check the high approach and open entry on ROSmini. The offline demo tries saved trajectory groups first."},
    {"id": "motion_review", "title": "Review the approach", "description": "Review the current paths in UWA Robot Power before real motion."},
    {"id": "wrist", "title": "Inspect the grasp alignment", "description": "Measure the visible carton rim in archived wrist-camera images. Real contact uses a fresh OAK4 entry photo."},
    {"id": "contact_review", "title": "Close and hold", "description": "Review the actual entry before closing both grippers on the supported carton."},
]
CAMERA_STAGES = [
    {"id": "oak_calibration", "title": "Find and capture the boards",
     "description": "Search focus and exposure, then capture native OAK4 board images. Keep the camera and boards still."},
    {"id": "camera_reference", "title": "Determine the camera pose",
     "description": "Use the right table board and matching focus intrinsics to determine the camera reference."},
    {"id": "camera_publish", "title": "Share the reference for 12 hours",
     "description": "Save the checked reference for other programs. Recalibrate after moving the camera or board."},
]


def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def read_json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}


def followup_reuse(report):
    if not report:
        return None
    reference = report.get("reference") or {}
    label = reference.get("run_id") or (f"drawing archive {reference['sha256'][:12]}" if "sha256" in reference else None)
    groups = [dict(phase=group["id"], duration_s=group["duration_s"],
                   kind="reused" if group["status"] == "reused_exact" else "new",
                   reference_run=label if group["status"] == "reused_exact" else None,
                   reference_status=group.get("proof_source"))
              for group in report["groups"]]
    rejected = [dict(reference_run=(item.get("reference") or {}).get("path"), reason=item["error"])
                for item in report.get("rejected_references", [])]
    return dict(phases={"followup": dict(groups=groups, rejected=rejected)},
                planned_duration_s=report["total_duration_s"], reused_duration_s=report["reused_duration_s"],
                planning_s=report["total_elapsed_s"])


def now():
    return datetime.now(timezone.utc).isoformat()


def process_stamp(pid):
    try:
        fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    except (OSError, IndexError):
        return None
    return fields[19] if len(fields) > 19 and fields[0] not in {"Z", "X"} else None


class Runs:
    def __init__(self, directory, live_config=None):
        self.directory = directory
        self.live_config = live_config
        self.directory.mkdir(parents=True, exist_ok=True)
        self.scans = Scans(self.directory / 'object-scans', self.directory)
        self.cell = CellRegistry(self.directory / 'cell-registry', self.directory,
                                 repo=ROOT, workspace=WORKSPACE, live_config=self.live_config)
        self.cell_agent = CellRegistryAgentManager(self.cell)
        self.cell.agent_manager = self.cell_agent

    def camera_status(self):
        try:
            config = live_inputs(self.live_config)
        except (OSError, ValueError, KeyError, TypeError) as error:
            return {"calibrate_available": False, "live_blocker": str(error)}
        path = config.get("camera_session")
        if path is None:
            return {"calibrate_available": False, "live_blocker": None}
        if not path.is_file():
            return {"calibrate_available": True, "live_blocker": "Calibrate the OAK4 before starting the carton program."}
        try:
            session = validate_session(read_json(path), config["intrinsics"])
        except (OSError, ValueError, KeyError, TypeError):
            return {"calibrate_available": True, "live_blocker": "Invalid OAK4 camera reference. Recalibrate the camera."}
        result = {"calibrate_available": True, "live_blocker": None,
                  "camera_valid_from": session["valid_from"], "camera_valid_until": session["valid_until"]}
        if secondary := config.get('secondary_camera'):
            try:
                usb = validate_session(read_json(secondary['camera_session']), secondary['intrinsics'])
                result['secondary_camera'] = dict(status='valid', valid_until=usb['valid_until'])
            except (OSError, ValueError, KeyError, TypeError):
                result['secondary_camera'] = dict(status='unavailable',
                    reason='OAK Pro reference required. Start camera calibration to measure both cameras; strict OAK4 fallback remains available.')
        return result

    def catalog(self):
        camera = self.camera_status()
        try:
            selected_config=read_json(self.live_config)
            weigh = selected_config.get('weigh_after_grasp') is True
            air=selected_config.get('air_demo_after_grasp')is True
        except (OSError, ValueError, TypeError, AttributeError):
            weigh = False
            air = False
        stages = [dict(s) for s in STAGES]
        if weigh:
            stages[3]['description'] = 'Check the complete high approach, open entry and joint20mm lift before any motion. The weighing variant grasps20mm higher.'
            stages[-1].update(title='Reference, grasp and lift',description='Review the actual entry, save unloaded wrist forces, close both grippers and execute the reviewed joint20mm lift.')
            stages.append(dict(id='weigh',title='Estimate mass and load sharing',description='Compare finite force measurements before closing and after lifting. Show both arm shares and measurement limits; hold the lifted carton.'))
        program = dict(id=PROGRAM_ID, title="Supported carton grasp",
                       description=('Both right arms grasp the carton20mm higher, lift it20mm together and estimate its mass from wrist forces.' if weigh else
                           "Both right arms grasp the known Avocado carton at its measured pose and hold it on the table."),
                       object="Avocado carton", arms=["Right front", "Right rear"], stages=stages,
                       preview=dict(video="/assets/carton-grasp.mp4", poster="/assets/carton-grasp-poster.jpg",
                                    caption="Simulation · Two-arm grasp & lift"),
                       demo_available=True, drawing_demo_available=(DRAWING_REPLAY / "reuse-manifest.json").is_file(),
                       live_available=camera["live_blocker"] is None, **camera)
        if air:
            program.update(title='Carton grasp and drawing air trial',
                description='Use the rehearsed grasp, weigh the empty carton, then carry out the house, circles and six virtual drilling cycles with an empty worker gripper.',
                arms=['Right front','Right rear','Left front','Left rear'],
                preview=dict(video='/assets/carton-air-trial.mp4', poster='/assets/carton-air-trial-poster.jpg',
                             caption='Simulation · Grasp, turn & draw'))
            stages[3]['description']='Check the complete new acquisition and air trial before any approach. Reuse unchanged qualified paths.'
            stages.append(dict(id='air_demo',title='Drawing trial without a tool',
                description='Review the complete carry and turning sequence. Left front follows the virtual tool reference with an empty gripper; left rear parks. No pen pickup or material processing.'))
        program['camera_program'] = CAMERA_PROGRAM
        calibration = dict(id=CAMERA_PROGRAM, kind="camera_calibration", title="OAK camera calibration",
            description="Measure separate OAK4 and configured OAK Pro references from the right table board. Each reference lasts 12 hours from its own capture.",
            object="Right table ChArUco board", arms=[], device="Ethernet OAK4 · N100 OAK Pro", stages=CAMERA_STAGES,
            preview=dict(video="/assets/oak-calibration.mp4", poster="/assets/oak-calibration-poster.jpg",
                         caption="Simulation · Board pose reference"),
            demo_available=False, live_available=False, **camera)
        recorded = sorted((path for path in self.directory.glob("*/run.json") if RUN_ID.fullmatch(path.parent.name)),
                          key=lambda path: path.stat().st_mtime, reverse=True)
        latest = self.get(recorded[0].parent.name) if recorded else None
        concurrent_live = None
        if latest and latest['program'] in (SYNC_PROGRAM, PROBE_PROGRAM) and latest['mode'] != 'live':
            for path in recorded[1:]:
                if (path.parent / 'exit.json').is_file() or read_json(path).get('mode') != 'live':
                    continue
                candidate = self.get(path.parent.name)
                if candidate and candidate['state'] == 'running':
                    concurrent_live = candidate
                    break
        multi_camera = dict(id=MULTI_CAMERA_PROGRAM, kind='multi_camera_capture', title='Multi-camera calibration capture',
            description='Prepare the four wrist-camera observation poses, then record the mobile ChArUco board with four wrists and both OAK cameras.',
            object='Mobile A4 ChArUco board', arms=['Left front', 'Left rear', 'Right front', 'Right rear'],
            device='Four wrists · Ethernet OAK4 · N100 USB OAK', setup_available=self.live_config is not None,
            gui_available=True, demo_available=False, live_available=False,
            preview=dict(video='/assets/multi-camera.mp4', poster='/assets/multi-camera-poster.jpg',
                         caption='Simulation · 4-arm observation & board'),
            stages=[dict(id='snapshot', title='Read the current start', description='Use fresh N100 joint states. Prepare unloaded arms and release the work area in UWA Robot Power first.'),
                dict(id='planning', title='Plan and check the approach', description='Plan new paths to the saved observation goals on ROSmini. Task command cap: 0.09 rad/s.'),
                dict(id='positioning', title='Position the four arms', description='Move left front, left rear, right front and right rear in sequence with the existing N100 protection.'),
                dict(id='capture_gui', title='Record six-camera board views', description='Open or reuse UWA Camera Capture. Hold the mobile board still for each CAPTURE ALL SIX; solve the calibration separately.')])
        pen = dict(id=PEN_PROGRAM, kind='pen_grasp', title='Pick pen from holder',
            description='Locate the two 30 mm markers with OAK Pro/OpenCV, use Gemini as a fallback, then plan the left rear arm to grasp and lift the pen.',
            object='COS pen and keyed holder', arms=['Left rear'], device='N100 OAK Pro',
            demo_available=False, camera_program=CAMERA_PROGRAM,
            preview=dict(video='/assets/pen-grasp.mp4', poster='/assets/pen-grasp-poster.jpg',
                         caption='Simulation · Left-rear pen pickup'),
            stages=[dict(id='snapshot', title='Read the current start', description='Use the current N100 four-arm model and released work area.'),
                dict(id='capture', title='Capture the pen', description='Acquire a fresh native OAK Pro image; keep the pen fully seated.'),
                dict(id='registration', title='Locate both markers', description='Measure ID 97 on top and ID 96 on the side. Gemini may suggest a crop; OpenCV determines the metric pose.'),
                dict(id='planning', title='Plan the complete pickup', description='Check approach, vertical entry and carried-pen lift against the full cell, CAD adapter and holder.'),
                dict(id='motion_review', title='Review and enter', description='Review the new left-rear motion in UWA Robot Power. Open the gripper at the pregrasp pose, then enter vertically.'),
                dict(id='contact_review', title='Inspect, grasp and lift', description='Review a fresh open-entry photo, then close the left-rear gripper, lift vertically and hold.')],
            **pen_availability(self.live_config is not None))
        home = dict(home_catalog(self.directory, self.live_config is not None),
                    preview=dict(video='/assets/return-home.mp4', poster='/assets/return-home-poster.jpg',
                                 caption='Simulation · Set down & return home'))
        scan = dict(scan_catalog(),
                    preview=dict(video='/assets/object-scan.mp4', poster='/assets/object-scan-poster.jpg',
                                 caption='Simulation · Multi-camera object scan'))
        drawing = dict(drawing_catalog(self.directory, self.live_config is not None),
                       preview=dict(video='/assets/carton-air-trial.mp4', poster='/assets/carton-air-trial-poster.jpg',
                                    caption='Earlier simulation · Carton turning and drawing'))
        corners = corner_catalog(self.directory, self.live_config is not None)
        probe = probe_catalog(self.directory, self.live_config is not None)
        if (published := preferred_drawing_reference()) and MODEL_PREVIEWS[DRAWING_PREVIEW].is_file():
            drawing['model_preview'] = DRAWING_PREVIEW
            drawing['model_duration_s'] = published[1]['total_duration_s']
        wood = checked_wood_plan()
        models = []
        if wood and MODEL_PREVIEWS[WOOD_PREVIEW].is_file():
            models.append(dict(id=WOOD_PROGRAM, kind='offline_model', title='Wood frame assembly',
                               description='Compare the fixed and adaptive IK paths for carrying the crossbar and driving the front upper screw.',
                               object='Crossbar and posts', arms=['Right front', 'Right rear', 'Left rear'],
                               stages=[], demo_available=False, live_available=False,
                               model_preview=WOOD_PREVIEW, model_plan=WOOD_PLAN_URL,
                               model_duration_s=wood[1]['duration_s']))
        sync = sync_catalog(self.directory, self.live_config is not None)
        return dict(programs=[calibration, multi_camera, program, drawing, corners, probe, sync, *models, pen, home, scan],
                    camera_reference=dict(status="valid" if camera.get('camera_valid_until') else "required",
                        valid_from=camera.get('camera_valid_from'), valid_until=camera.get('camera_valid_until'),
                        program=CAMERA_PROGRAM),
                    active_run=latest, concurrent_live_run=concurrent_live)

    def get(self, identifier):
        if RUN_ID.fullmatch(identifier) is None:
            return None
        output = self.directory / identifier
        metadata = read_json(output / "run.json")
        if not metadata:
            return None
        progress = read_json(output / "progress.json")
        exit_record = read_json(output / "exit.json")
        pid, stamp = metadata["pid"], metadata["stamp"]
        running = not exit_record and stamp is not None and process_stamp(pid) == stamp
        failure = progress.get("error")
        result = progress.get("result")
        if running:
            state = "running"
        elif exit_record.get("code") == 0 or (not exit_record and result is not None and not failure):
            state = "succeeded"
        else:
            state = "failed"
            failure = failure or "The program stopped before completing. Inspect run.log and the recorded phase."
        record = {key: metadata[key] for key in ("id", "program", "mode", "started_at")}
        record.update(state=state, phase=progress.get("phase", "starting"),
                      message=failure or progress.get("message", "Starting the program runner."),
                      events=progress.get("events", []))
        if exit_record:
            record["finished_at"] = exit_record["at"]
        if result is not None:
            record["result"] = result
        if metadata["program"] == PROGRAM_ID:
            approach = read_json(output / "plan/workflow.json").get("trajectory_reuse")
            followup = followup_reuse(read_json(output / "air-followup/qualified.json").get("trajectory_reuse"))
            if approach or followup:
                record["trajectory_reuse"] = dict(approach=approach, followup=followup)
        decision = read_json(output/'multiview/decision.json')
        if decision:
            record['perception'] = decision
            artifacts = record.setdefault('result', {}).setdefault('artifacts', {})
            for key, relative in (('usb_preview', 'oak-usb/initial-photo/native/preview.jpg'),
                                   ('cross_view_preview', 'multiview/verification-overlay.jpg')):
                if (output/relative).is_file():
                    artifacts[key] = relative
        return record

    def preview(self, identifier, key):
        run = self.get(identifier)
        if not run or key not in PREVIEWS:
            return None
        artifact = run.get("result", {}).get("artifacts", {}).get(key)
        if artifact:
            directory = (self.directory / identifier).resolve()
            path = (directory / artifact).resolve()
            if path.is_relative_to(directory) and path.suffix == ".jpg" and path.is_file():
                return path.read_bytes()
        return None

    @staticmethod
    def record_exit(process, directory):
        code = process.wait()
        write_json(directory / "exit.json", dict(code=code, at=now()))

    def start(self, program, mode, options=None):
        allowed = {PROGRAM_ID: {"demo", "drawing_demo", "live", "calibrate"}, CAMERA_PROGRAM: {"calibrate"},
                   MULTI_CAMERA_PROGRAM: {'setup', 'gui'}, PEN_PROGRAM: {'inspect', 'plan', 'live'},
                   HOME_PROGRAM: {'demo', 'plan', 'live'}, DRAWING_PROGRAM: {'demo', 'plan', 'live'},
                   CORNER_PROGRAM: {'demo', 'plan', 'live'}, PROBE_PROGRAM: {'demo', 'plan', 'live'},
                   SYNC_PROGRAM: SYNC_MODES}
        if not isinstance(program, str) or not isinstance(mode, str) or program not in allowed or mode not in allowed[program]:
            raise ValueError("Choose a program and execution mode from the library.")
        if program == HOME_PROGRAM and mode != 'demo':
            if self.live_config is None:
                raise ValueError("Open the N100-enabled UWA Robot Power Library.")
            options = home_request(options, mode=mode)
        elif program == DRAWING_PROGRAM and mode != 'demo':
            if self.live_config is None:
                raise ValueError("Open the N100-enabled UWA Robot Power Library.")
            drawing_request(options, mode=mode)
        elif program == CORNER_PROGRAM and mode != 'demo':
            if self.live_config is None:
                raise ValueError("Open the N100-enabled UWA Robot Power Library.")
            corner_request(options, mode)
        elif program == PROBE_PROGRAM:
            if mode != 'demo' and self.live_config is None:
                raise ValueError("Open the N100-enabled UWA Robot Power Library.")
            options = probe_request(options, mode)
        elif program == SYNC_PROGRAM and mode in {'plan', 'live'}:
            if self.live_config is None:
                raise ValueError("Open the N100-enabled UWA Robot Power Library.")
            validate_pilot_request(options, mode=mode)
        elif options is not None:
            raise ValueError("This program mode takes no scene options.")
        if program == SYNC_PROGRAM and (blocker := sync_catalog()["archive_blocker"]):
            raise ValueError(blocker)
        lock_ctx = (self.directory / ".run.lock").open("a") if mode == 'live' else nullcontext()
        with lock_ctx as lease:
            if lease is not None:
                try:
                    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError("Another library run is already active.") from error
            if program == MULTI_CAMERA_PROGRAM and mode == 'setup' and self.live_config is None:
                raise ValueError('Start the N100-enabled UWA Robot Power library to prepare the real arms.')
            if program == PEN_PROGRAM:
                status = pen_availability(self.live_config is not None)
                if not status[mode+'_available']:
                    raise ValueError(status['live_blocker'])
            runners_with_history = {
                HOME_PROGRAM: 'run_return_home.py',
                DRAWING_PROGRAM: 'run_carton_drawing_continuation.py',
                CORNER_PROGRAM: 'run_carton_corners.py',
                PROBE_PROGRAM: 'run_probe.py',
                SYNC_PROGRAM: 'run_carton_sync_grasp.py',
            }
            if mode in {'live', 'calibrate'} and program not in (PEN_PROGRAM, *runners_with_history):
                camera = self.camera_status()
                if mode == "live" and camera["live_blocker"]:
                    raise ValueError(camera["live_blocker"])
                if mode == "calibrate" and not camera["calibrate_available"]:
                    raise ValueError("The separate OAK4 calibration is not configured on this workstation.")
            identifier = uuid4().hex
            output = self.directory / identifier
            output.mkdir()
            if program in runners_with_history:
                command = [sys.executable, str(ROOT / 'tools' / runners_with_history[program]),
                           '--mode', mode, '--output', str(output), '--runs', str(self.directory)]
                if options is not None:
                    path = output / 'operator-request.json'
                    write_json(path, options)
                    command.extend(['--request', str(path)])
            elif program == PEN_PROGRAM:
                command = [sys.executable, str(ROOT / 'tools/run_pen_program.py'),
                           '--mode', mode, '--output', str(output)]
            elif program == MULTI_CAMERA_PROGRAM:
                command = [sys.executable, str(ROOT / 'tools/run_multi_camera_program.py'),
                           '--mode', mode, '--output', str(output)]
            else:
                command = [sys.executable, str(ROOT / "tools/run_carton_program.py"),
                           "--program", program, "--mode", mode, "--output", str(output)]
                if program == PROGRAM_ID and mode in {"demo", "drawing_demo", "live"}:
                    command.extend(["--trajectory-catalog", str(self.directory / "trajectory-catalog")])
            if (mode in {'live', 'calibrate'} and program not in {DRAWING_PROGRAM, CORNER_PROGRAM, PROBE_PROGRAM, SYNC_PROGRAM}
                    or program == PEN_PROGRAM and mode == 'plan'):
                command.extend(["--live-config", str(self.live_config)])
            started_at = now()
            with (output / "run.log").open("wb") as log:
                # The runner keeps the lease even if the browser or server closes.
                kwargs = {"pass_fds": (lease.fileno(),)} if lease is not None else {}
                process = subprocess.Popen(command, cwd=WORKSPACE, stdout=log, stderr=subprocess.STDOUT,
                                           start_new_session=True, **kwargs)
            write_json(output / "run.json", dict(id=identifier, mode=mode, program=program, started_at=started_at,
                                                 pid=process.pid, stamp=process_stamp(process.pid)))
            Thread(target=self.record_exit, args=(process, output), daemon=True).start()
        return self.get(identifier)


class Handler(BaseHTTPRequestHandler):
    server_version = "UWAProgramLibrary"

    def headers_for(self, code, length, media, extra_headers=None, *, sandbox_preview=False):
        self.send_response(code)
        self.send_header("Content-Type", media)
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        policy = ("sandbox allow-scripts; default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
                  "frame-ancestors 'none'; base-uri 'none'" if sandbox_preview or self.path in MODEL_PREVIEWS else
                  "default-src 'self'; object-src 'none'; base-uri 'none'; frame-ancestors 'none'")
        self.send_header("Content-Security-Policy", policy)
        if extra_headers:
            for name, value in extra_headers.items():
                self.send_header(name, value)
        self.end_headers()

    def response(self, code, body, media, extra_headers=None, *, sandbox_preview=False):
        self.headers_for(code, len(body), media, extra_headers=extra_headers, sandbox_preview=sandbox_preview)
        self.wfile.write(body)

    def serve_static(self, path, media, *, sandbox_preview=False):
        data = path.read_bytes()
        total = len(data)
        range_header = self.headers.get("Range")
        if range_header and range_header.startswith("bytes=") and "," not in range_header:
            spec = range_header.removeprefix("bytes=").strip()
            start_str, _, end_str = spec.partition("-")
            try:
                if start_str == "":
                    suffix = int(end_str)
                    if suffix <= 0:
                        raise ValueError
                    start = max(0, total - suffix)
                    end = total - 1
                else:
                    start = int(start_str)
                    end = int(end_str) if end_str else total - 1
                if start < 0 or start >= total or end < start:
                    raise ValueError
                end = min(end, total - 1)
            except ValueError:
                self.headers_for(416, 0, media, extra_headers={"Content-Range": f"bytes */{total}"},
                                 sandbox_preview=sandbox_preview)
                return
            chunk = data[start:end + 1]
            self.response(206, chunk, media, extra_headers={
                "Accept-Ranges": "bytes",
                "Content-Range": f"bytes {start}-{end}/{total}",
            }, sandbox_preview=sandbox_preview)
            return
        self.response(200, data, media, extra_headers={"Accept-Ranges": "bytes"}, sandbox_preview=sandbox_preview)

    def json(self, code, payload):
        self.response(code, json.dumps(payload, allow_nan=False).encode(), "application/json; charset=utf-8")

    @property
    def host(self):
        return f"127.0.0.1:{self.server.server_port}"

    def do_GET(self):
        if self.headers.get("Host") != self.host:
            self.json(403, {"error": "Open the assigned loopback address."})
        elif self.path == "/api/catalog":
            self.json(200, self.server.runs.catalog())
        elif self.path == '/api/assets':
            self.json(200, {'assets': self.server.runs.scans.assets()})
        elif self.path.partition('?')[0] == '/api/assets/tactile-probing':
            self.tactile_pair()
        elif self.path == '/api/scans':
            self.json(200, {'scans': self.server.runs.scans.list()})
        elif self.path == '/api/cell':
            self.json(200, self.server.runs.cell.overview())
        elif self.path.startswith('/api/cell/jobs/'):
            job_id = self.path.removeprefix('/api/cell/jobs/')
            try:
                self.json(200, self.server.runs.cell_agent.get_job(job_id))
            except FileNotFoundError:
                self.json(404, {"error": "Agent job not found."})
        elif self.path.startswith('/api/scans/'):
            self.scan_get()
        elif self.path in MODEL_PREVIEWS and MODEL_PREVIEWS[self.path].is_file():
            self.serve_static(MODEL_PREVIEWS[self.path], 'text/html; charset=utf-8')
        elif self.path == WOOD_PLAN_URL:
            wood = checked_wood_plan()
            if wood:
                self.response(200, wood[0], 'application/json',
                              extra_headers={'Content-Disposition': 'attachment; filename="wood-frame-plan.json"'})
            else:
                self.json(404, {'error': 'Checked wood frame plan not found.'})
        elif self.path.startswith("/api/runs/"):
            identifier, separator, key = self.path.removeprefix("/api/runs/").partition("/artifacts/")
            if separator and key in RUN_ARTIFACTS:
                run = self.server.runs.get(identifier)
                program, relative, media = RUN_ARTIFACTS[key]
                if (run and run['program'] == program
                        and (run.get('result') or {}).get('artifacts', {}).get(key) == relative):
                    directory = (self.server.runs.directory / identifier).resolve()
                    path = (directory / relative).resolve()
                    if path.is_relative_to(directory) and path.is_file():
                        if media.startswith("text/html"):
                            self.serve_static(path, media, sandbox_preview=True)
                        else:
                            self.serve_static(path, media)
                        return
                self.json(404, {"error": "Run artifact not found."})
            elif separator:
                body = self.server.runs.preview(identifier, key)
                if body is None:
                    self.json(404, {"error": "Preview not found."})
                else:
                    self.response(200, body, "image/jpeg")
            else:
                run = self.server.runs.get(identifier)
                if run:
                    self.json(200, run)
                else:
                    self.json(404, {"error": "Run not found."})
        elif self.path in STATIC and STATIC[self.path][0].is_file():
            path, media = STATIC[self.path]
            self.serve_static(path, media)
        else:
            self.json(404, {"error": "Page not found."})

    def tactile_pair(self):
        query = parse_qs(self.path.partition('?')[2], keep_blank_values=True)
        if set(query) != {'target', 'probe'} or any(len(values) != 1 or not values[0] for values in query.values()):
            self.json(400, {'error': 'Select one target asset and one probe asset.'})
            return
        try:
            pair = self.server.runs.scans.tactile_pair(query['target'][0], query['probe'][0])
        except FileNotFoundError as error:
            self.json(404, {'error': str(error)})
        else:
            self.json(200, pair)

    def scan_get(self):
        identifier, separator, key = self.path.removeprefix('/api/scans/').partition('/files/')
        scans = self.server.runs.scans
        try:
            if separator:
                path, media = scans.artifact(identifier, key)
                source = path.open('rb')
            else:
                self.json(200, scans.get(identifier))
                return
        except FileNotFoundError:
            self.json(404, {'error': 'Scan or scan file not found.'})
            return
        with source:
            self.headers_for(200, path.stat().st_size, media)
            shutil.copyfileobj(source, self.wfile, length=262144)

    def do_POST(self):
        if self.headers.get("Host") != self.host or self.headers.get("Origin") != f"http://{self.host}":
            self.json(403, {"error": "Start programs from the local library page."})
            return
        is_scan = self.path == '/api/scans' or self.path.startswith('/api/scans/')
        is_cell = self.path.startswith('/api/cell/')
        if self.path != "/api/runs" and not is_scan and not is_cell:
            self.json(404, {"error": "Page not found."})
            return
        try:
            max_bytes = 16384 if is_cell else 8192
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= max_bytes or self.headers.get_content_type() != "application/json":
                raise ValueError(f"Expected a JSON request of at most {max_bytes} bytes.")
            payload = json.loads(self.rfile.read(length))
            if is_cell:
                self.cell_post(payload)
                return
            if is_scan:
                self.scan_post(payload)
                return
            if (not isinstance(payload, dict) or set(payload) not in
                    ({"program", "mode"}, {"program", "mode", "options"})):
                raise ValueError("Expected a program and execution mode.")
            run = self.server.runs.start(payload["program"], payload["mode"], payload.get("options"))
        except ValueError as error:
            self.json(400, {"error": str(error)})
        except RuntimeError as error:
            self.json(409, {"error": str(error)})
        except OSError as error:
            self.json(500, {"error": f"Could not start the program runner. {error.strerror}"})
        else:
            self.json(202, run)

    def scan_post(self, payload):
        scans = self.server.runs.scans
        if self.path == '/api/scans':
            self.json(201, scans.create(payload))
            return
        identifier, separator, action = self.path.removeprefix('/api/scans/').partition('/')
        try:
            if not separator:
                raise FileNotFoundError
            asynchronous, scan = scans.action(identifier, action, payload)
        except FileNotFoundError:
            self.json(404, {'error': 'Scan or scan action not found.'})
        else:
            self.json(202 if asynchronous else 200, scan)

    def cell_post(self, payload):
        if not isinstance(payload, dict):
            raise ValueError("Expected a JSON object.")
        cell = self.server.runs.cell
        agent = self.server.runs.cell_agent
        try:
            if self.path == '/api/cell/n100/refresh':
                self.json(200, cell.refresh_n100_status())
                return
            collection, _, rest = self.path.removeprefix('/api/cell/').partition('/')
            if collection in ('assets', 'programs') and rest.endswith('/check'):
                target_id = unquote(rest.removesuffix('/check'))
                if not target_id or '/' in target_id:
                    raise FileNotFoundError
                job = agent.start_check(
                    target_id,
                    program=collection == 'programs',
                    instructions=str(payload.get('instructions') or ''),
                    start_escalated=bool(payload.get('start_escalated', False)),
                )
                self.json(202, job)
                return
            if self.path.startswith('/api/cell/jobs/'):
                rest = self.path.removeprefix('/api/cell/jobs/')
                job_id, sep, action = rest.partition('/')
                if not sep or not job_id:
                    raise FileNotFoundError
                if action == 'message':
                    self.json(202, agent.send_message(job_id, payload.get('message')))
                    return
                if action == 'escalate':
                    self.json(202, agent.escalate_job(job_id, payload.get('reason', '')))
                    return
                if action == 'revert':
                    self.json(200, agent.revert_job(job_id))
                    return
            raise FileNotFoundError
        except FileNotFoundError as error:
            self.json(404, {'error': str(error) or 'Cell Registry resource not found.'})

    def log_request(self, code="-", size="-"):
        if str(code) not in {"200", "201", "202", "206"}:
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8780, help="Loopback port. 0 selects a free port.")
    parser.add_argument("--runs", type=Path, default=WORKSPACE / "setup/tasks/uwa_program_library")
    parser.add_argument("--live-config", type=Path)
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.runs = Runs(args.runs.resolve(), args.live_config.resolve() if args.live_config else None)
        print(f"http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
