#!/usr/bin/env python3
"""Build and benchmark an offline hardware-format carton grasp trajectory database.

Plans and FCL-verifies 0.1 rad/s hardware-bound high+entry trajectories from the
standard UR-Home posture across a right-table position/orientation grid, admits
parallel qualified runs into a TrajectoryCatalog, and benchmarks 1:1 reuse on
unseen shifted poses. Purely offline: no hardware, camera, or N100 access.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

REPO = Path(__file__).resolve().parents[1]
WORKSPACE = REPO.parents[1]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "uwa_cell_motion"))
sys.path.insert(0, str(REPO / "uwa_cell_tasks"))

from carton_library_reuse import record_completed
from carton_trajectory_catalog import TrajectoryCatalog

INVENTORY = REPO / "config/hardware_inventory.yaml"
CONFIG = REPO / "uwa_cell_motion/config/hardware_carton_supported_trend.yaml"
ASSET_MANIFEST = REPO / "uwa_cell_description/assets/carton_avocado_v1/asset.json"
UR_HOME_Q = [0.0, -math.pi / 2.0, 0.0, -math.pi / 2.0, 0.0, 0.0]
ARMS = ("left_front", "left_rear", "right_front", "right_rear")
TABLE_Z_M = 0.900

DEFAULT_GRID = (
    # 3x3 grid at 90 deg (carton lengthwise between right_front and right_rear)
    (0.30, -0.12, 90.0),
    (0.30, 0.00, 90.0),
    (0.30, 0.12, 90.0),
    (0.42, -0.12, 90.0),
    (0.42, 0.00, 90.0),
    (0.42, 0.12, 90.0),
    (0.54, -0.12, 90.0),
    (0.54, 0.00, 90.0),
    (0.54, 0.12, 90.0),
    # 5-point cross at 60 deg
    (0.30, 0.00, 60.0),
    (0.42, -0.12, 60.0),
    (0.42, 0.00, 60.0),
    (0.42, 0.12, 60.0),
    (0.54, 0.00, 60.0),
    # 5-point cross at 120 deg
    (0.30, 0.00, 120.0),
    (0.42, -0.12, 120.0),
    (0.42, 0.00, 120.0),
    (0.42, 0.12, 120.0),
    (0.54, 0.00, 120.0),
    # Extended inner edge & wider yaw coverage (+/-45 deg from 90 deg)
    (0.22, 0.00, 90.0),
    (0.42, 0.00, 45.0),
    (0.42, 0.00, 135.0),
)

DEFAULT_BENCHMARK_POSES = (
    # Unseen shifted poses placed between grid nodes (shifted ~40-75 mm, ~8-15 deg)
    (0.36, -0.05, 82.0),
    (0.47, 0.06, 98.0),
    (0.34, 0.07, 108.0),
    (0.49, -0.07, 70.0),
    (0.41, 0.01, 52.0),
    (0.38, -0.09, 126.0),
)


def atomic_json(path: Path, data) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
    tmp.replace(path)


def pose_matrix(cx: float, cy: float, yaw_deg: float, dims_m) -> list[list[float]]:
    length, width, _ = dims_m
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    center_local = np.array([length / 2.0, width / 2.0, 0.0], dtype=float)
    origin = np.array([cx, cy, TABLE_Z_M], dtype=float) - rot @ center_local
    transform = np.eye(4, dtype=float)
    transform[:3, :3] = rot
    transform[:3, 3] = origin
    return transform.tolist()


def pose_tag(cx: float, cy: float, yaw_deg: float) -> str:
    sx = f"x{int(round(cx * 1000)):+04d}".replace("+", "p").replace("-", "m")
    sy = f"y{int(round(cy * 1000)):+04d}".replace("+", "p").replace("-", "m")
    sa = f"a{int(round(yaw_deg)):03d}"
    return f"{sx}_{sy}_{sa}"


def write_home_observations(path: Path, model_signature: str) -> None:
    arms = {
        arm: {
            "observed": True,
            "stationary_observed": True,
            "samples": [{
                "actual_q": list(UR_HOME_Q),
                "actual_qd": [0.0] * 6,
                "robot_mode": 7,
                "safety_mode": 1,
                "runtime_state": 1,
                "device_timestamp_s": 0.0,
                "received_monotonic_s": 0.0,
            }],
        }
        for arm in ARMS
    }
    atomic_json(path, {
        "protection_backend": "minimal",
        "commands_sent": False,
        "model_signature": model_signature,
        "start_description": "Standard UR-Home [0, -pi/2, 0, -pi/2, 0, 0] for all four arms",
        "arms": arms,
    })


def write_synthetic_pose(path: Path, cx: float, cy: float, yaw_deg: float, dims_m, anchor_T,
                         transform: list[list[float]] | None = None) -> None:
    T = transform if transform is not None else pose_matrix(cx, cy, yaw_deg, dims_m)
    atomic_json(path, {
        "binding_kind": "synthetic_table_grid",
        "executable": False,
        "center_world_m": [cx, cy, TABLE_Z_M],
        "yaw_deg": yaw_deg,
        "T_world_object_candidate": T,
        "world_object_by_arm": {"right_front": T, "right_rear": T},
        "T_world_anchor_current": anchor_T,
    })


def run_planner(program: str, observations: Path, object_pose: Path, catalog: Path,
                plan_out: Path, log_path: Path, path_budget_s: float | None = None,
                weigh: bool = False, extra_env: dict | None = None,
                timeout_s: int = 240) -> tuple[bool, float, dict | None, str | None]:
    env = dict(os.environ)
    if extra_env:
        env.update(extra_env)
    env["PYTHONPATH"] = f"{REPO / 'uwa_cell_description'}:{REPO / 'uwa_cell_gazebo'}:{REPO / 'uwa_cell_motion'}:{REPO / 'uwa_cell_tasks'}:{REPO / 'tools'}:{env.get('PYTHONPATH', '')}"
    env["ROS_DOMAIN_ID"] = "74"
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env["UWA_PROTECTION_BACKEND"] = "minimal"
    env["OPENBLAS_NUM_THREADS"] = "1"
    env["OMP_NUM_THREADS"] = "1"
    cmd = [
        sys.executable, str(REPO / "tools/run_carton_reuse_plan.py"),
        "--program", program,
        "--observations", str(observations),
        "--object-pose", str(object_pose),
        "--trajectory-catalog", str(catalog),
        "--output", str(plan_out),
    ]
    if weigh:
        cmd.append("--weigh")
    if path_budget_s is not None:
        cmd.extend(["--path-budget-s", str(path_budget_s)])
    t0 = time.monotonic()
    with log_path.open("w") as log:
        try:
            proc = subprocess.run(cmd, cwd=WORKSPACE, env=env, stdout=log, stderr=subprocess.STDOUT,
                                  text=True, timeout=timeout_s)
        except subprocess.TimeoutExpired:
            return False, time.monotonic() - t0, None, f"Timed out after {timeout_s}s"
    elapsed = time.monotonic() - t0
    workflow_path = plan_out / "workflow.json"
    workflow = json.loads(workflow_path.read_text()) if workflow_path.is_file() else None
    if proc.returncode != 0 or not workflow or workflow.get("success") is not True:
        err = (workflow or {}).get("error") or f"exit code {proc.returncode}"
        return False, elapsed, workflow, err
    return True, elapsed, workflow, None


def inspect_plan(plan_dir: Path) -> dict:
    high = json.loads((plan_dir / "review-high.json").read_text())
    entry = json.loads((plan_dir / "review-entry.json").read_text())
    high_groups = high["groups"]
    entry_groups = entry["groups"]
    parallel_high = bool(high_groups) and all(set(g["arms"]) == {"right_front", "right_rear"} for g in high_groups)
    parallel_entry = bool(entry_groups) and all(set(g["arms"]) == {"right_front", "right_rear"} for g in entry_groups)
    high_dur = sum(g["duration_s"] for g in high_groups)
    entry_dur = sum(g["duration_s"] for g in entry_groups)
    high_clear_mm = min(g["proof"]["min_clearance_m"] - g["proof"]["model_margin_m"] for g in high_groups) * 1000.0
    entry_clear_mm = min(g["proof"]["min_clearance_m"] - g["proof"]["model_margin_m"] for g in entry_groups) * 1000.0
    has_cert = all("reusable_high" in g.get("proof", {}) for g in high_groups) if parallel_high else False
    weigh_path = plan_dir / "weigh-plan/proof.json"
    weigh_verified = None
    if weigh_path.is_file():
        weigh_data = json.loads(weigh_path.read_text())
        weigh_verified = weigh_data.get("success", True) is not False
    return {
        "parallel_high": parallel_high,
        "parallel_entry": parallel_entry,
        "high_groups": len(high_groups),
        "entry_groups": len(entry_groups),
        "high_duration_s": round(high_dur, 3),
        "entry_duration_s": round(entry_dur, 3),
        "total_duration_s": round(high_dur + entry_dur, 3),
        "high_clearance_mm": round(high_clear_mm, 2),
        "entry_clearance_mm": round(entry_clear_mm, 2),
        "has_reusable_high_cert": has_cert,
        "weigh_verified": weigh_verified,
        "model_signature": high["model_signature"],
    }


def plan_grid_item(item, observations: Path, empty_catalog: Path, runs_root: Path,
                   dims_m, anchor_T, path_budget_s: float | None, weigh: bool = False,
                   extra_env: dict | None = None) -> dict:
    program, cx, cy, yaw_deg, meta = item
    suffix = meta.get("tag") or pose_tag(cx, cy, yaw_deg)
    run_id = f"{program}_{suffix}"
    run_dir = runs_root / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    if meta.get("pose_file"):
        pose_path = Path(meta["pose_file"]).resolve(strict=True)
    else:
        pose_path = run_dir / "object-pose.json"
        write_synthetic_pose(pose_path, cx, cy, yaw_deg, dims_m, anchor_T,
                             transform=meta.get("T_world_object"))
    plan_dir = run_dir / "plan"
    ok, elapsed, workflow, error = run_planner(
        program, observations, pose_path, empty_catalog, plan_dir, run_dir / "planner.log",
        path_budget_s=path_budget_s, weigh=weigh, extra_env=extra_env,
    )
    record = {
        "run_id": run_id,
        "run_dir": str(run_dir),
        "program": program,
        "center_world_m": [round(cx, 6), round(cy, 6), TABLE_Z_M],
        "yaw_deg": round(yaw_deg, 3),
        **({k: v for k, v in meta.items() if k not in {"tag", "T_world_object"}}),
        "success": ok,
        "planning_s": round(elapsed, 3),
        "error": error,
    }
    if ok:
        record.update(inspect_plan(plan_dir))
        tr = (workflow or {}).get("trajectory_reuse", {})
        high_rows = tr.get("phases", {}).get("high", {}).get("groups", [])
        record["seed_high_kinds"] = [g["kind"] for g in high_rows]
        record["seed_reference_runs"] = sorted({g["reference_run"] for g in high_rows if g.get("reference_run")})
    return record


def benchmark_pose(program: str, cx: float, cy: float, yaw_deg: float, observations: Path,
                   db_catalog: Path, empty_catalog: Path, bench_root: Path, dims_m, anchor_T,
                   weigh: bool = False, meta: dict | None = None, extra_env: dict | None = None) -> dict:
    meta = meta or {}
    tag = f"{program}_{meta.get('tag') or pose_tag(cx, cy, yaw_deg)}"
    case_dir = bench_root / tag
    case_dir.mkdir(parents=True, exist_ok=True)
    if meta.get("pose_file"):
        pose_path = Path(meta["pose_file"]).resolve(strict=True)
    else:
        pose_path = case_dir / "object-pose.json"
        write_synthetic_pose(pose_path, cx, cy, yaw_deg, dims_m, anchor_T,
                             transform=meta.get("T_world_object"))
    ok_db, t_db, wf_db, err_db = run_planner(
        program, observations, pose_path, db_catalog, case_dir / "with-db", case_dir / "with-db.log",
        weigh=weigh, extra_env=extra_env,
    )
    ok_fresh, t_fresh, wf_fresh, err_fresh = run_planner(
        program, observations, pose_path, empty_catalog, case_dir / "without-db", case_dir / "without-db.log",
        weigh=weigh, extra_env=extra_env,
    )
    row = {
        "case": tag,
        "program": program,
        "center_world_m": [cx, cy, TABLE_Z_M],
        "yaw_deg": yaw_deg,
        "with_db_success": ok_db,
        "without_db_success": ok_fresh,
        "with_db_wall_s": round(t_db, 3),
        "without_db_wall_s": round(t_fresh, 3),
        "with_db_error": err_db,
        "without_db_error": err_fresh,
    }
    if ok_db and wf_db:
        tr = wf_db.get("trajectory_reuse", {})
        high_rows = tr.get("phases", {}).get("high", {}).get("groups", [])
        entry_rows = tr.get("phases", {}).get("entry", {}).get("groups", [])
        planned_s = tr.get("planned_duration_s", 0.0) or 0.0
        reused_s = tr.get("reused_duration_s", 0.0) or 0.0
        proof_reused_s = tr.get("proof_reused_duration_s", 0.0) or 0.0
        ref_runs = sorted({g["reference_run"] for g in high_rows + entry_rows if g.get("reference_run")})
        row.update({
            "with_db_planning_s": round(tr.get("planning_s", t_db), 3),
            "planned_duration_s": round(planned_s, 3),
            "reused_duration_s": round(reused_s, 3),
            "proof_reused_duration_s": round(proof_reused_s, 3),
            "reused_fraction_pct": round(100.0 * reused_s / planned_s, 1) if planned_s > 0 else 0.0,
            "proof_reused_fraction_pct": round(100.0 * proof_reused_s / planned_s, 1) if planned_s > 0 else 0.0,
            "high_kinds": [g["kind"] for g in high_rows],
            "entry_kinds": [g["kind"] for g in entry_rows],
            "reference_runs": ref_runs,
        })
    if ok_fresh and wf_fresh:
        tr_f = wf_fresh.get("trajectory_reuse", {})
        row["without_db_planning_s"] = round(tr_f.get("planning_s", t_fresh), 3)
        if ok_db and row.get("with_db_planning_s", 0) > 0:
            row["speedup_ratio"] = round(row["without_db_planning_s"] / row["with_db_planning_s"], 2)
    return row


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--programs", nargs="+",
                        default=["carton-supported-simulation-v1", "carton-supported-weigh-v1"])
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--path-budget-s", type=float, default=None)
    parser.add_argument("--poses-json", type=Path, default=None,
                        help="Optional JSON file with 'grid' and optional 'benchmarks' pose lists")
    parser.add_argument("--observations", type=Path, default=None,
                        help="Optional recorded 4-arm observations JSON (defaults to UR-Home)")
    parser.add_argument("--start-label", default="UR_HOME")
    parser.add_argument("--weigh", action="store_true", help="Also verify the 20 mm weighing lift per pose")
    parser.add_argument("--pro-offline-layout", action="store_true",
                        help="Bind all phases to cell_layout_pro_offline.yaml via an isolated package prefix")
    parser.add_argument("--seed-catalog", type=Path, default=None,
                        help="Optional existing TrajectoryCatalog to re-verify 1:1 against the current model first")
    parser.add_argument("--quick", action="store_true", help="Run a 2-pose smoke test per program")
    parser.add_argument("--skip-benchmark", action="store_true")
    args = parser.parse_args()

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)

    extra_env = {}
    layout_label = "cell_layout_calibrated.yaml"
    if args.pro_offline_layout:
        from prepare_carton_pro_offline import PRO_LAYOUT, isolated_prefix
        prefix = out / "model-prefix"
        isolated_prefix(prefix)
        ament = os.pathsep.join((str(prefix), os.environ.get("AMENT_PREFIX_PATH", "")))
        os.environ["AMENT_PREFIX_PATH"] = ament
        extra_env["AMENT_PREFIX_PATH"] = ament
        sys.path.insert(0, str(REPO / "uwa_cell_description"))
        sys.path.insert(0, str(REPO / "uwa_cell_gazebo"))
        layout_label = str(PRO_LAYOUT.relative_to(REPO))

    # Load model anchor & dimensions once
    from uwa_cell_gazebo.charuco_views import Chain
    from uwa_cell_motion.common import config as load_motion_config
    from uwa_cell_motion.hardware_model import HardwareProblem
    from prepare_carton_recipe import DEFAULT_ASSET, cached_recipe, load_program

    dims_m = json.loads(ASSET_MANIFEST.read_text())["dimensions_m"]
    probe_model = HardwareProblem(out / "model-probe", load_motion_config(CONFIG), INVENTORY)
    anchor_T = Chain(probe_model.original_description, "world", "right_front_base_link").forward({}).tolist()

    # Pre-warm static carton recipes once before parallel planning
    recipe_cache = WORKSPACE / "setup/skill_library/carton-recipes"
    for program in args.programs:
        cached_recipe(DEFAULT_ASSET, CONFIG, INVENTORY, load_program(program), recipe_cache)

    if args.observations is not None:
        observations = args.observations.resolve(strict=True)
    else:
        observations = out / "home-observations.json"
        write_home_observations(observations, probe_model.signature)

    empty_catalog = out / "empty-catalog"
    empty_catalog.mkdir()
    seed_catalog = args.seed_catalog.resolve(strict=True) if args.seed_catalog else empty_catalog
    db_catalog = out / "trajectory-catalog"
    runs_root = out / "grid-runs"
    runs_root.mkdir()

    pose_spec = json.loads(args.poses_json.read_text()) if args.poses_json else None
    if pose_spec is not None:
        grid = [(float(row["x"]), float(row["y"]), float(row["yaw_deg"]),
                 {k: v for k, v in row.items() if k not in {"x", "y", "yaw_deg"}})
                for row in pose_spec["grid"]]
        bench_spec = [(float(row["x"]), float(row["y"]), float(row["yaw_deg"]),
                       {k: v for k, v in row.items() if k not in {"x", "y", "yaw_deg"}})
                      for row in pose_spec.get("benchmarks", ())]
    else:
        raw_grid = DEFAULT_GRID[:2] if args.quick else DEFAULT_GRID
        grid = [(cx, cy, yaw, {}) for cx, cy, yaw in raw_grid]
        raw_bench = DEFAULT_BENCHMARK_POSES[:2] if args.quick else DEFAULT_BENCHMARK_POSES
        bench_spec = [(cx, cy, yaw, {}) for cx, cy, yaw in raw_bench]

    items = [(program, cx, cy, yaw, meta) for program in args.programs for cx, cy, yaw, meta in grid]
    print(f"Planning {len(items)} grid poses across {len(args.programs)} program(s) with {args.workers} workers "
          f"(layout={layout_label}, model={probe_model.signature[:12]}, start={args.start_label}, weigh={args.weigh})...",
          flush=True)

    results = []
    t_start = time.monotonic()
    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        futures = {
            pool.submit(plan_grid_item, item, observations, seed_catalog, runs_root,
                        dims_m, anchor_T, args.path_budget_s, args.weigh, extra_env): item
            for item in items
        }
        for done_count, future in enumerate(as_completed(futures), start=1):
            rec = future.result()
            results.append(rec)
            status = "PASS" if rec["success"] else "FAIL"
            extra = (f"parallel={rec['parallel_high']}/{rec['parallel_entry']} weigh={rec.get('weigh_verified')} "
                     f"seed={rec.get('seed_high_kinds')} dur={rec['total_duration_s']}s "
                     f"clear={rec['high_clearance_mm']}/{rec['entry_clearance_mm']}mm"
                     if rec["success"] else f"err={rec['error']}")
            print(f"[{done_count:02d}/{len(items):02d}] {status} {rec['run_id']} ({rec['planning_s']}s) {extra}",
                  flush=True)

    # Sort deterministically and admit parallel-high qualified runs to the database catalog
    results.sort(key=lambda r: (r["program"], r["yaw_deg"], r["center_world_m"][0], r["center_world_m"][1]))
    admitted = []
    skipped_serial = []
    for rec in results:
        if not rec["success"]:
            continue
        if not rec.get("parallel_high"):
            skipped_serial.append(rec["run_id"])
            rec["catalogued"] = {"high": False, "entry": False, "reason": "serial_high_not_reusable"}
            continue
        stamp = datetime.now(timezone.utc).isoformat()
        pub = record_completed(db_catalog, Path(rec["run_dir"]), status="offline_qualified", completed_at=stamp)
        rec["catalogued"] = pub
        admitted.append(rec["run_id"])

    catalog = TrajectoryCatalog(db_catalog)
    catalog_counts = {
        program: {
            phase: len(catalog.candidates(program, phase))
            for phase in ("high", "entry")
        }
        for program in args.programs
    }

    benchmarks = []
    if not args.skip_benchmark and admitted and bench_spec:
        bench_root = out / "benchmark"
        bench_root.mkdir()
        bench_items = [(program, cx, cy, yaw, meta) for program in args.programs for cx, cy, yaw, meta in bench_spec]
        print(f"\nBenchmarking {len(bench_items)} unseen shifted poses (with DB vs fresh)...", flush=True)
        with ThreadPoolExecutor(max_workers=max(1, min(args.workers, 2))) as pool:
            futures = {
                pool.submit(benchmark_pose, program, cx, cy, yaw, observations,
                            db_catalog, empty_catalog, bench_root, dims_m, anchor_T,
                            args.weigh, meta, extra_env): (program, cx, cy, yaw)
                for program, cx, cy, yaw, meta in bench_items
            }
            for done_count, future in enumerate(as_completed(futures), start=1):
                brow = future.result()
                benchmarks.append(brow)
                print(f"[bench {done_count:02d}/{len(bench_items):02d}] {brow['case']} "
                      f"with_db={brow.get('with_db_planning_s')}s ({brow.get('reused_fraction_pct', 0)}% reused, "
                      f"kinds={brow.get('high_kinds')}) vs fresh={brow.get('without_db_planning_s')}s "
                      f"(speedup={brow.get('speedup_ratio')}x)", flush=True)
        benchmarks.sort(key=lambda r: r["case"])

    summary = {
        "created_at": datetime.now(timezone.utc).isoformat(),
        "layout": layout_label,
        "model_signature": probe_model.signature,
        "start_posture": args.start_label,
        "observations_path": str(observations),
        "weigh_enabled": args.weigh,
        "poses_json": str(args.poses_json.resolve()) if args.poses_json else None,
        "programs": args.programs,
        "catalog_path": str(db_catalog),
        "total_elapsed_s": round(time.monotonic() - t_start, 2),
        "grid_total": len(results),
        "grid_succeeded": sum(1 for r in results if r["success"]),
        "grid_parallel_admitted": len(admitted),
        "grid_serial_skipped": skipped_serial,
        "catalog_counts": catalog_counts,
        "grid_results": results,
        "benchmarks": benchmarks,
    }
    atomic_json(out / "summary.json", summary)
    print(f"\nDone in {summary['total_elapsed_s']}s. Admitted {len(admitted)}/{len(results)} parallel trajectories. "
          f"Summary: {out / 'summary.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
