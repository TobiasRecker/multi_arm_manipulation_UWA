#!/usr/bin/env python3
"""Program Library workflow for planning and reviewed Return to Home execution."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

from return_home_request import ARMS, CARTON_ARMS, PLACEMENT_ROUTES, PROGRAM, ROUTES, RUN_ID, advice, recorded_carton, validate_request
from run_carton_program import (
    CELL, REPO, WORKSPACE, Progress, capture_oak, carton_camera, live_inputs, load_json,
    logged_command, n100, offline_tool, selected_runtime, upload,
)

PURPOSE = "return-to-home"
OBSERVE = """source "$1/scripts/control_env.bash"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -c '
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from uwa_cell_motion.common import config
from uwa_cell_tasks.minimal_snapshot import observe
from uwa_cell_tasks.motion_review import ReviewStore
binding = {}
exec(sys.argv[2], binding)
lightweight = {"__self_sha256__": hashlib.sha256(sys.argv[4].encode()).hexdigest()}
exec(sys.argv[4], lightweight)
repo = Path(sys.argv[1]).resolve()
task = sys.argv[5]
if task == "carton_sync_pilot":
    status = json.loads(subprocess.check_output(["bash", "./review.sh", "status", "--task", task], text=True))
else:
    status = ReviewStore().status(task)
if sys.argv[3] == "live":
    from uwa_cell_motion.minimal_execution import protection_call
    try:
        protection = protection_call("status")["detail"]
    except RuntimeError as error:
        if str(error) != "Protection service unavailable: status":
            raise
        print("Retrying read-only status lookup after ROS discovery timeout.", file=sys.stderr)
        protection = protection_call("status")["detail"]
    status["protection"] = {key: protection[key] for key in ("known_collisions", "unavailable_arms")}
with TemporaryDirectory(prefix="return-home-model-") as folder:
    model = lightweight["lightweight_hardware_problem"](
        Path(folder), config(repo / "uwa_cell_motion/config/hardware_carton_supported_trend.yaml"),
        repo / "config/hardware_inventory.yaml")
    try:
        snapshot = observe()
    except TimeoutError as error:
        if task != "carton_sync_pilot":
            raise
        try:
            from uwa_cell_motion.minimal_execution import protection_call
            missing = protection_call("status")["detail"].get("unavailable_arms", [])
        except (RuntimeError, OSError):
            missing = []
        if missing:
            names = ", ".join(arm.replace("_", " ").title() for arm in missing)
            raise TimeoutError(f"No current N100 RTDE positions for {names}. "
                               "Check Robot Power and Safety log, then retry.") from error
        raise
    if snapshot["model_signature"] != model.signature:
        raise ValueError("The active N100 collision model differs from its local planning model.")
    snapshot["model_identity"] = binding["model_identity"](model)
print(json.dumps(dict(snapshot=snapshot, status=status), allow_nan=False))
' "$1" "$2" "$3" "$4" "$5"
"""


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")
    temporary.replace(path)


def last_carton(runs):
    candidates = sorted((path for path in runs.glob("*/n100-contact-workflow.json")
                         if RUN_ID.fullmatch(path.parent.name)),
                        key=lambda path: path.stat().st_mtime, reverse=True)
    for path in candidates:
        try:
            result = recorded_carton(path.parent)
        except (OSError, ValueError, TypeError, KeyError):
            continue
        return dict(id=path.parent.name, date=result.get("updated_wall"), arms=list(CARTON_ARMS))
    return None


def use_current_carton(request, runs):
    # Open browser tabs may still send the run shown when the catalog loaded.
    # Only the commissioning command names a specific recorded lift.
    if not any(row["source"] == "carton" and not row.get("commissioning") for row in request["objects"]):
        return request
    latest = last_carton(runs)
    if latest is None:
        raise ValueError("No completed carton lift provides the current grip and carton pose.")
    return dict(request, objects=[
        dict(row, run_id=latest["id"]) if row["source"] == "carton" and not row.get("commissioning") else row
        for row in request["objects"]
    ])


def catalog(runs, live):
    carton = last_carton(runs)
    return dict(id=PROGRAM, kind="return_to_home", title="Return to Home",
                description="Plan checked Home paths and put down held objects with up to four arms.",
                object="Held objects or unloaded arms", arms=[arm.replace("_", " ").title() for arm in ARMS],
                plan_available=live, live_available=live, demo_available=carton is not None,
                recorded_carton=carton,
                live_blocker=None if live else "Open the N100-enabled UWA Robot Power Library for current plans.",
                stages=[
                    dict(id="snapshot", title="Read the current scene", description="Use a fresh four-arm snapshot and confirm which arms hold each object."),
                    dict(id="planning", title="Check the complete return", description="Hydrogen ranks routes. The local planner checks carried objects, open withdrawal and the Home paths."),
                    dict(id="pilot_review", title="Independent first review", description="The first loaded revision is checked independently before the operator reviews motion."),
                    dict(id="lower", title="Carry and lower", description="Each grip group follows a common object path to the planned support."),
                    dict(id="open", title="Release the object", description="Approve the actual placement image in Motion Review before the grippers open."),
                    dict(id="withdraw", title="Withdraw straight up", description="Inspect the settled object and the open jaws before withdrawing."),
                    dict(id="home", title="Return to Home", description="Follow the reviewed paths with available arms. Kept loads stay in place."),
                ])


def recorded_fixture(out, runs):
    carton = last_carton(runs)
    if carton is None:
        raise ValueError("No completed recorded carton lift is available for the offline demo.")
    source = runs / carton["id"]
    proof = load_json(source / "plan/weigh-plan/proof.json")
    review = load_json(source / "plan/weigh-plan/review.json")
    snapshot = load_json(source / "observations.json")
    snapshot["model_signature"] = review["model_signature"]
    for arm in ARMS:
        names = review["groups"][0]["trajectories"].get(arm, {}).get("joint_names")
        if names:
            snapshot["arms"][arm]["samples"][-1]["actual_q"] = [proof["end"][joint] for joint in names]
    request = dict(arms=list(CARTON_ARMS), scene_confirmed=True, objects=[
        dict(source="carton", run_id=carton["id"], arms=list(CARTON_ARMS), action="place", release="support")])
    return request, snapshot


def observe(out, *, live=False, task="return_to_home"):
    if selected_runtime() is None:
        raise ValueError("Open the Library from the active N100 minimal Robot Power instance.")
    module = (REPO / "tools/return_home_model.py").read_text()
    lightweight = (REPO / "tools/lightweight_hardware_model.py").read_text()
    raw = logged_command(n100(OBSERVE, CELL, module, "live" if live else "plan", lightweight, task),
                         out / "n100-observation.log", 30, separate_stdout=True)
    data = json.loads(raw)
    if data["snapshot"].get("protection_backend") != "minimal":
        raise ValueError("The configured N100 did not provide minimal protection state.")
    return data["snapshot"], data["status"]


def unloaded_strategy():
    return dict(
        home_routes=list(ROUTES),
        placement_routes=list(PLACEMENT_ROUTES),
        source="local_unloaded",
        reason="Unloaded Return to Home uses the deterministic local Home route order without an external Hydrogen call.",
        assumptions=[],
    )


def local_strategy(request):
    objects = request["objects"]
    if not objects:
        return unloaded_strategy()
    if all(row.get("source") == "carton" for row in objects):
        return dict(
            home_routes=["upright_then_base", "direct", "rrt_connect"],
            placement_routes=list(PLACEMENT_ROUTES),
            source="local_recorded_carton",
            reason="Recorded in-place carton return uses the deterministic local Home route order without an external Hydrogen call.",
            assumptions=[],
        )
    return None


def _start_oak4(out, live_config):
    cam = live_inputs(live_config)
    camera = carton_camera(out, cam["focus"])
    camera.start()
    return camera


def strategy(request, *, use_model=True):
    # The recurring bounded prompt contains no real arm IDs, names, images,
    # positions, machine settings, or raw robot evidence.
    summary = dict(number_selected=len(request["arms"]), home_routes=list(ROUTES), placement_routes=list(PLACEMENT_ROUTES),
                   held_groups=[dict(members=len(row["arms"]), handling=row["action"], release=row["release"])
                                for row in request["objects"]])
    return advice(summary, use_model=use_model)


def phase_list(plan):
    for item in plan["objects"]:
        if item["loaded"]:
            yield "lower", True
        if item.get("commissioning"):
            continue
        yield "open", True
        yield "withdraw", True
    if plan["home"]:
        yield "home", False


def summarize(plan, path):
    phases = [group for obj in plan["objects"] for group in obj["loaded"] + obj["retreat"]] + plan["home"]
    steps = []
    for obj in plan["objects"]:
        steps.extend(group["phase"] for group in obj["loaded"])
        if not obj.get("commissioning"):
            steps.append("Open grippers")
            steps.extend(group["phase"] for group in obj["retreat"])
    steps.extend(group["phase"] for group in plan["home"])
    text = " → ".join(steps) or "Selected arms already Home or keeping their held loads."
    return dict(plan=text, motion=" ".join(plan["live_blockers"]) or "Whole-cell geometry checked.",
                kept_arms=", ".join(plan["kept_arms"]), strategy=plan["advice"]["reason"],
                strategy_source=plan["advice"]["source"], duration_s=sum(group["duration_s"] for group in phases),
                plan_sha256=sha(path))


def remote_phase(remote, index, digest, status, out, phase, picture):
    files = []
    if picture:
        image, metadata = picture
        name = f"photo-{index}"
        logged_command(n100('mkdir -- "$1"', remote + "/" + name), out / f"remote-photo-{index}.log", 20)
        upload(remote + "/" + name + "/", image, out / f"upload-photo-{index}.log", metadata)
        files = [remote + "/" + name + "/standard.png", remote + "/" + name + "/metadata.json"]
    script = """folder=$1
cell=$2
revision=$3
session=$4
index=$5
area_at=$6
shift 6
source "$cell/scripts/control_env.bash"
if [[ $# -eq 2 ]]; then
    set -- --photo "$1" --metadata "$2"
fi
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -Bu "$folder/execute_return_home.py" \
  --plan "$folder/plan.json" --sha256 "$revision" --index "$index" --session "$session" --area-at "$area_at" "$@"
"""
    log = out / f"n100-{index}-{phase}.log"
    run = n100(script, remote, CELL, digest, status["session_id"], index, status.get("area_released_at") or 0., *files)
    result = None
    with log.open("w") as stream, subprocess.Popen(
            [str(arg) for arg in run], cwd=WORKSPACE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
        for line in child.stdout:
            stream.write(line)
            stream.flush()
            if line.startswith("PHASE_RESULT_JSON "):
                result = json.loads(line.split(" ", 1)[1])
            elif line.strip() == "WAITING_FOR_OPERATOR_RESUME":
                yield "resume", None
            elif line.startswith("WAITING_FOR_"):
                yield "waiting", line.strip().rsplit(" ", 1)[-1]
            elif line.startswith("REVIEW_ACCEPTED_"):
                yield "accepted", line.strip().rsplit(" ", 1)[-1]
        code = child.wait()
    if result is None:
        saved = logged_command(n100('cat -- "$1/phase-$2.json"', remote, index),
                               out / f"n100-{index}-result.log", 15, separate_stdout=True)
        result = json.loads(saved)
    write(out / f"phase-{index}.json", result)
    if code or not result["success"]:
        raise RuntimeError(result.get("error") or f"N100 phase {phase} did not complete. See Safety log.")
    yield "complete", result


def record_carton_continuation(out):
    path = out / "planning/plan.json"
    plan = load_json(path)
    report_file = out / "phase-0.json"
    report = load_json(report_file)
    request = load_json(out / "request.json")
    item, = plan["objects"]
    probe, = item["loaded"]
    segment, = report["segments"]
    delta = probe["object_delta_m"]
    if (plan.get("commissioning") is not True or report["success"] is not True
            or report["plan_sha256"] != sha(path) or report.get("finger_commands")
            or segment.get("executed") is not True or delta[:2] != [0., 0.] or abs(delta[2] + .003) > 1e-4):
        raise ValueError("Carton continuation needs a confirmed 3 mm commissioning phase.")
    path = WORKSPACE / "setup/skill_library/return-home-profiles/avocado-carton-continuation.json"
    write(path, dict(grasp_run=request["objects"][0]["run_id"], profile_sha256=item["qualification_sha256"],
                     expected_end=plan["end"], measured_gap_m=item["reported_gap_m"],
                     model_identity=plan["model_identity"], phase_sha256=sha(report_file),
                     source_phase=str(report_file.relative_to(WORKSPACE))))


@contextmanager
def remote_phase_worker(remote, digest, status, out):
    script = """folder=$1
cell=$2
revision=$3
session=$4
area_at=$5
source "$cell/scripts/control_env.bash"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -Bu "$folder/execute_return_home.py" \
  --serve-phases --plan "$folder/plan.json" --sha256 "$revision" --session "$session" --area-at "$area_at"
"""
    run = n100(script, remote, CELL, digest, status["session_id"], status.get("area_released_at") or 0.)
    child = subprocess.Popen(
        [str(arg) for arg in run],
        cwd=WORKSPACE,
        text=True,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    startup_log = out / "n100-worker-startup.log"
    try:
        with startup_log.open("w") as stream:
            for line in child.stdout:
                stream.write(line)
                stream.flush()
                if line.strip() == "WORKER_READY":
                    break
            else:
                code = child.wait()
                raise RuntimeError(f"N100 Return to Home worker did not start cleanly (exit {code}). See {startup_log.name}.")

        def run_phase(index, phase, picture):
            payload = dict(index=index)
            if picture:
                if len(picture) == 3:
                    image, metadata, display_jpg = picture
                    extras = (metadata, display_jpg)
                else:
                    image, metadata = picture
                    extras = (metadata,)
                name = f"photo-{index}"
                logged_command(n100('mkdir -- "$1"', remote + "/" + name), out / f"remote-photo-{index}.log", 20)
                upload(remote + "/" + name + "/", image, out / f"upload-photo-{index}.log", *extras)
                payload["photo"] = remote + "/" + name + "/standard.png"
                payload["metadata"] = remote + "/" + name + "/metadata.json"
            child.stdin.write(json.dumps(payload, allow_nan=False) + "\n")
            child.stdin.flush()
            result = None
            err_msg = None
            phase_code = None
            log = out / f"n100-{index}-{phase}.log"
            done_prefix = f"PHASE_DONE {index} "
            err_prefix = f"PHASE_ERROR {index} "
            with log.open("w") as stream:
                for line in child.stdout:
                    stream.write(line)
                    stream.flush()
                    if line.startswith("PHASE_RESULT_JSON "):
                        result = json.loads(line.split(" ", 1)[1])
                    elif line.startswith(err_prefix):
                        err_msg = line[len(err_prefix):].strip()
                    elif line.startswith(done_prefix):
                        phase_code = int(line[len(done_prefix):].strip())
                        break
                    elif line.strip() == "WAITING_FOR_OPERATOR_RESUME":
                        yield "resume", None
                    elif line.startswith("WAITING_FOR_"):
                        yield "waiting", line.strip().rsplit(" ", 1)[-1]
                    elif line.startswith("REVIEW_ACCEPTED_"):
                        yield "accepted", line.strip().rsplit(" ", 1)[-1]
            if phase_code is None:
                phase_code = child.wait() or 1
            if result is None:
                try:
                    saved = logged_command(n100('cat -- "$1/phase-$2.json"', remote, index),
                                           out / f"n100-{index}-result.log", 15, separate_stdout=True)
                    result = json.loads(saved)
                except Exception:
                    result = None
            if result is not None:
                write(out / f"phase-{index}.json", result)
            if phase_code or not (result and result.get("success")):
                raise RuntimeError((result or {}).get("error") or err_msg or f"N100 phase {phase} did not complete. See Safety log.")
            yield "complete", result

        yield run_phase
    finally:
        try:
            if child.stdin and not child.stdin.closed:
                child.stdin.write('{"action": "quit"}\n')
                child.stdin.flush()
                child.stdin.close()
        except OSError:
            pass
        try:
            child.wait(timeout=10)
        except subprocess.TimeoutExpired:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def _prepare_display_jpeg(image_path):
    """Pre-scale captured PNG to display JPEG on ROSmini to keep N100 fast."""
    from PIL import Image
    display_path = Path(image_path).with_name("display.jpg")
    with Image.open(image_path) as image:
        image.thumbnail((1920, 1440))
        image.convert("RGB").save(display_path, format="JPEG", quality=92)
    return display_path


def execute(plan, path, out, status, live_config, progress, result, *, camera=None):
    phases = list(phase_list(plan))
    if not phases:
        if camera is not None:
            camera.stop()
        return result
    remote = f"setup/tasks/{PURPOSE}/{out.name}"
    worker = REPO / "tools/execute_return_home.py"
    review = REPO / "uwa_cell_tasks/uwa_cell_tasks/motion_review.py"
    model = REPO / "tools/return_home_model.py"
    lightweight = REPO / "tools/lightweight_hardware_model.py"
    logged_command(n100('mkdir -p -- "$(dirname -- "$1")"; mkdir -- "$1"', remote),
                   out / "n100-handoff.log", 20)
    upload(remote + "/", path, out / "upload-execution.log", worker, model, lightweight)
    upload(remote + "/return_home_review_store.py", review, out / "upload-review-store.log")

    def capture_and_scale(index):
        image, metadata = capture_oak(out, f"phase-{index}", camera)
        display_jpg = _prepare_display_jpeg(image)
        return image, metadata, display_jpg

    try:
        if plan["objects"] and camera is None:
            cam = live_inputs(live_config)
            camera = carton_camera(out, cam["focus"])
            camera.start()
        files = []
        if plan["objects"]:
            picture = capture_and_scale(0)
            image, metadata, display_jpg = picture
            logged_command(n100('mkdir -- "$1"', remote + "/photo-0"), out / "remote-photo-0.log", 20)
            upload(remote + "/photo-0/", image, out / "upload-photo-0.log", metadata, display_jpg)
            files = [remote + "/photo-0/standard.png", remote + "/photo-0/metadata.json"]
        script = """folder=$1
cell=$2
revision=$3
session=$4
shift 4
source "$cell/scripts/control_env.bash"
if [[ $# -eq 2 ]]; then
    set -- --photo "$1" --metadata "$2"
fi
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -Bu "$folder/execute_return_home.py" \
  --all-phases --plan "$folder/plan.json" --sha256 "$revision" --session "$session" "$@"
"""
        cmd = n100(script, remote, CELL, sha(path), status["session_id"], *files)
        log = out / "n100-sequence.log"
        phase_reports = []
        with log.open("w") as stream, subprocess.Popen(
                [str(arg) for arg in cmd], cwd=WORKSPACE, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
            for line in child.stdout:
                stream.write(line)
                stream.flush()
                if line.startswith("PHASE_RESULT_JSON "):
                    report = json.loads(line.split(" ", 1)[1])
                    idx = len(phase_reports)
                    write(out / f"phase-{idx}.json", report)
                    phase_reports.append(report)
                elif line.startswith("SEQUENCE_PHASE "):
                    event = json.loads(line.removeprefix("SEQUENCE_PHASE "))
                    progress.update(event["phase"], f"Executing {event['phase']}.", result=result)
                elif line.strip() == "WAITING_FOR_OPERATOR_RESUME":
                    progress.update(phases[0][0], "Review approved. Waiting for explicit operator RESUME in UWA Robot Power.", result=result)
                elif line.startswith("WAITING_FOR_"):
                    ticket = line.strip().rsplit(" ", 1)[-1]
                    progress.update(phases[0][0], "Review Return to Home sequence in UWA Robot Power.", result=dict(result, review_id=ticket))
                elif line.startswith("REVIEW_ACCEPTED_"):
                    ticket = line.strip().rsplit(" ", 1)[-1]
                    progress.update(phases[0][0], "Review accepted. Executing Return to Home on N100.", result=dict(result, review_id=ticket))
            code = child.wait()
        if code or len(phase_reports) != len(phases) or not all(r.get("success") for r in phase_reports):
            raise RuntimeError("Return to Home sequence did not complete. See Safety log and n100-sequence.log.")
    finally:
        if camera is not None:
            camera.stop()
    if plan.get("commissioning"):
        record_carton_continuation(out)
        return dict(result, commissioning=True, remote_run=remote,
                    motion="Commissioning descent complete. Both grippers keep holding the carton.")
    return dict(result, remote_run=remote, motion="All selected and released arms have completed the checked sequence.")


def run(args, progress):
    out = progress.output
    progress.update("snapshot", "Reading the four-arm start and the selected held-object records.")
    camera = None
    camera_handed_off = False
    try:
        if args.mode == "demo":
            request, snapshot = recorded_fixture(out, args.runs)
            status = {"settings": {"speed_percent": 100 / 3}}
            write(out / "snapshot.json", snapshot)
            write(out / "request.json", request)
            fixed = None if args.advice else local_strategy(request)
            if args.advice:
                recommendation = load_json(args.advice)
            elif fixed is not None:
                recommendation = fixed
            else:
                progress.update("planning", "Requesting one bounded Hydrogen strategy, then checking every phase locally.")
                recommendation = strategy(request)
        else:
            request = use_current_carton(validate_request(load_json(args.request), mode=args.mode), args.runs)
            fixed = None if args.advice else local_strategy(request)
            need_hydrogen = not args.advice and fixed is None
            need_camera = args.mode == "live" and bool(request["objects"]) and args.live_config is not None
            with ThreadPoolExecutor(max_workers=3) as pool:
                obs_future = pool.submit(observe, out, live=(args.mode == "live"))
                adv_future = pool.submit(strategy, request) if need_hydrogen else None
                cam_future = pool.submit(_start_oak4, out, args.live_config) if need_camera else None
                try:
                    snapshot, status = obs_future.result()
                    write(out / "snapshot.json", snapshot)
                    write(out / "request.json", request)
                    if args.advice:
                        recommendation = load_json(args.advice)
                    elif adv_future is not None:
                        progress.update("planning", "Requesting one bounded Hydrogen strategy, then checking every phase locally.")
                        recommendation = adv_future.result()
                    else:
                        recommendation = fixed
                finally:
                    if cam_future is not None:
                        try:
                            camera = cam_future.result()
                        except Exception:
                            camera = None
        write(out / "advice.json", recommendation)
        planning = out / "planning"
        progress.update("planning", "Checking the loaded path, stationary release, withdrawal and Home from the frozen inputs.")
        logged_command(offline_tool("prepare_return_home.py", "--request", out / "request.json",
            "--snapshot", out / "snapshot.json", "--advice", out / "advice.json", "--runs", args.runs,
            "--output", planning, "--speed-percent", status["settings"]["speed_percent"]),
            out / "compile.log", 420)
        path = planning / "plan.json"
        plan = load_json(path)
        result = summarize(plan, path)
        if args.mode == "live":
            if plan["live_blockers"]:
                raise ValueError(" ".join(plan["live_blockers"]))
            if list(phase_list(plan)):
                camera_handed_off = True
                result = execute(plan, path, out, status, args.live_config, progress, result, camera=camera)
        return result
    finally:
        if camera is not None and not camera_handed_off:
            camera.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("demo", "plan", "live"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--request", type=Path)
    parser.add_argument("--advice", type=Path)
    parser.add_argument("--live-config", type=Path)
    parser.add_argument("--accept-first-review", metavar="PLAN_SHA256")
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.accept_first_review:
        path = args.output / "planning/plan.json"
        if sha(path) != args.accept_first_review or load_json(path)["live_blockers"]:
            parser.error("First-use review needs the exact qualified plan digest.")
        write(args.output / "pilot-review.json", dict(approved=True, plan_sha256=args.accept_first_review))
        return 0
    if args.mode is None or (args.mode != "demo" and args.request is None):
        parser.error("Select a program mode and supply the live request where required.")
    if args.advice and args.mode != "demo":
        parser.error("Replay advice is available only for the offline demo.")
    args.output.mkdir(parents=True, exist_ok=True)
    progress = Progress(args.output)
    try:
        result = run(args, progress)
    except Exception as error:
        path = args.output / "planning/plan.json"
        fields = {"result": summarize(load_json(path), path)} if path.is_file() else {}
        progress.update("failed", str(error), error=str(error), **fields)
        return 1
    if result.get("commissioning"):
        message = "Commissioning descent complete. Both grippers keep holding the carton."
    elif args.mode == "live":
        message = "Return to Home complete."
    else:
        message = "Offline Return to Home plan saved. No motion commands sent."
    progress.update("done", message, result=result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
