#!/usr/bin/env python3
"""Read-only N100 state binding and Motion Review preparation for the 1:1 carton drawing demo.

Verifies the frozen hardware_0p1 package, collects a read-only N100 four-arm snapshot
and minimal-protection status (never sending robot or gripper commands), checks content-bound
model_identity across ROSmini and N100, builds an RViz preview bundle, and validates submission
against an isolated ReviewStore.
"""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

REPO = Path(__file__).resolve().parents[1]
WS = REPO.parents[1]
TOOLS = REPO / 'tools'
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from plan_carton_drawing_1to1 import attach_pen_geometry
from carton_drawing_limits import drawing_envelope, drawing_limits
from return_home_model import model_identity
from uwa_cell_calibration.model import CollisionModel
from uwa_cell_description.configuration import joint_names, load_layout
from uwa_cell_description.scene_assets import anchor_pose
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.common import ROBOT_IDS, config
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_tasks.motion_review import ReviewStore, START_PERCENT, TASK
from uwa_cell_tasks.reviewed_carton import START_TOLERANCE, check_boundaries
from uwa_cell_tasks.scene import append_obstacle_boxes, right_table_mount_obstacles

N100_RUNTIME = '/home/rosmatch/uwa-ur-runtime/minimal-candidates/ros-joint.t7QsG7Bj'
DEFAULT_PACKAGE = WS / 'setup/tasks/carton-drawing-1to1-20261201'
DEFAULT_HW_CONFIG = REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
DEFAULT_INVENTORY = REPO / 'config/hardware_inventory.yaml'
REQUIRED_ARMS = tuple(ROBOT_IDS)
START_CORRIDOR_RAD = START_TOLERANCE


def read_json(path):
    return json.loads(Path(path).read_bytes())


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def _wrap_angle_diff(a, b):
    """Shortest signed angular difference in [-pi, pi] for diagnostics only."""
    return float(np.arctan2(np.sin(a - b), np.cos(a - b)))


def verify_hardware_package(package_dir, problem):
    """Verify frozen hardware_0p1 proof, SHA-256 hashes, boundaries, and speed envelopes."""
    hw_dir = Path(package_dir) / 'hardware_0p1'
    proof_path = hw_dir / 'proof.json'
    proof = read_json(proof_path)
    if proof.get('success') is not True:
        raise ValueError('hardware_0p1/proof.json did not succeed')
    if proof.get('executable') is not False or proof.get('robot_commands_sent') is not False:
        raise ValueError('Qualification proof must remain non-executable')
    if proof.get('worker_arm') != 'left_rear':
        raise ValueError(f"Expected worker_arm left_rear, got {proof.get('worker_arm')!r}")
    if proof.get('pen_model') != 'pen_grasp_v1' or not np.isclose(proof.get('pen_length_m', 0.0), 0.2835, atol=1e-9):
        raise ValueError('Unexpected pen model or tip length in qualification proof')
    if float(proof.get('minimum_neighbor_gap_m', 0.0)) < 0.040:
        raise ValueError('Neighbor arm margin below 40 mm')
    if proof.get('model_signature') != problem.signature:
        raise ValueError(
            f"ROSmini model signature {problem.signature} differs from proof {proof.get('model_signature')}"
        )

    groups = []
    phase_sha256 = {}
    start_state = None
    end_state = None
    expected_hashes = proof.get('controller_files', {})
    for summary in proof['phases']:
        pid = summary['id']
        pfile = hw_dir / f'{pid}.json'
        digest = sha256_file(pfile)
        if expected_hashes.get(pid) != digest:
            raise ValueError(f'Controller file hash mismatch for phase {pid}')
        phase_sha256[pid] = digest
        phase = read_json(pfile)
        trajectories = phase['trajectories']
        for tr in trajectories.values():
            tr['duration_s'] = tr['points'][-1]['time']
        groups.append(dict(
            phase=pid,
            arms=sorted(trajectories),
            start=phase['start'],
            trajectories=trajectories,
            duration_s=phase['duration_s'],
        ))
        if start_state is None:
            start_state = dict(phase['start'])
        end_state = dict(phase['end'])

    selected = list(REQUIRED_ARMS)
    check_boundaries(dict(start=start_state, groups=groups), start_state, end_state, selected)
    speed = proof.get('speed_percent', START_PERCENT)
    limits = drawing_limits(speed)
    if any(not np.isclose(limits[key], proof['limits'][key], atol=1e-12, rtol=0) for key in limits):
        raise ValueError('Drawing limits differ from the qualified task speed.')
    envelope = drawing_envelope(problem, selected, speed)
    for group in groups:
        for arm, tr in group['trajectories'].items():
            envelope.check_trajectory(arm, tr['points'])

    return proof, groups, start_state, end_state, sha256_file(proof_path), phase_sha256


def read_n100_snapshot(ssh_config=None):
    """Collect a strictly read-only 4-arm snapshot, protection status, and ReviewStore status from N100."""
    cfg = Path(ssh_config or (WS / 'setup/n100/ssh_config'))
    model_id_src = (REPO / 'tools/return_home_model.py').read_text()
    lightweight_src = (REPO / 'tools/lightweight_hardware_model.py').read_text()
    remote_script = (
        f'cd {N100_RUNTIME} && source src/multi_arm_manipulation_UWA/scripts/control_env.bash && '
        'OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -c \''
        'import hashlib, json, sys\n'
        'from pathlib import Path\n'
        'from tempfile import TemporaryDirectory\n'
        'from uwa_cell_motion.common import config\n'
        'from uwa_cell_motion.minimal_execution import protection_call\n'
        'from uwa_cell_tasks.minimal_snapshot import observe\n'
        'from uwa_cell_tasks.motion_review import ReviewStore, TASK\n'
        'binding = {}\n'
        'exec(sys.argv[1], binding)\n'
        'lightweight = {"__self_sha256__": hashlib.sha256(sys.argv[2].encode()).hexdigest()}\n'
        'exec(sys.argv[2], lightweight)\n'
        'status = protection_call("status")["detail"]\n'
        'snapshot = observe()\n'
        'review_status = ReviewStore().status(TASK)\n'
        'with TemporaryDirectory(prefix="n100-id-") as tmp:\n'
        '    p = lightweight["lightweight_hardware_problem"](Path(tmp), config(Path("src/multi_arm_manipulation_UWA/uwa_cell_motion/config/hardware_carton_supported_trend.yaml")), Path("src/multi_arm_manipulation_UWA/config/hardware_inventory.yaml"))\n'
        '    snapshot["model_identity"] = binding["model_identity"](p)\n'
        'print(json.dumps(dict(snapshot=snapshot, protection_status=status, review_status=review_status), allow_nan=False))\n'
        '\' ' + subprocess.list2cmdline([model_id_src, lightweight_src])
    )
    proc = subprocess.run(
        ['ssh', '-F', str(cfg), '-o', 'ConnectTimeout=8', 'uwa-n100', remote_script],
        capture_output=True, text=True, check=False, timeout=45,
    )
    if proc.returncode != 0:
        raise RuntimeError(f'Read-only N100 snapshot failed ({proc.returncode}): {proc.stderr[-600:]}')
    return json.loads(proc.stdout)


def extract_live_positions(n100_payload):
    """Extract latest joint map per arm and total 24-DOF dict from N100 snapshot payload."""
    snap = n100_payload['snapshot']
    live_q = {}
    for arm in REQUIRED_ARMS:
        samples = snap['arms'][arm]['samples']
        if not samples:
            raise ValueError(f'Missing samples for arm {arm} in N100 snapshot')
        q_vec = samples[-1]['actual_q']
        names = joint_names(arm)
        if len(q_vec) != len(names) or not np.isfinite(q_vec).all():
            raise ValueError(f'Invalid live joint vector for arm {arm}')
        live_q.update(zip(names, map(float, q_vec), strict=True))
    return live_q


def build_preview_urdf(problem, package_dir, groups, proof=None):
    """Build RViz preview URDF with right_table_mount, pen_grasp_v1, and carried carton visual."""
    root = ET.fromstring(problem.original_description)
    obstacles = right_table_mount_obstacles(problem.original_description)
    urdf_with_obs = append_obstacle_boxes(ET.tostring(root, encoding='unicode'), obstacles, inertial=False)
    root = ET.fromstring(urdf_with_obs)
    attach_pen_geometry(root, 'left_rear', adapter_only=False)

    measured_scale = [0.44 / 0.4040377352558782, 0.3425 / 0.34232575250557695, 0.18 / 0.16331085642446724]
    bound = (proof or {}).get('bound_held_run')
    scene_json = Path(package_dir) / 'gazebo_scene/scene.json'
    if isinstance(bound, dict) and bound.get('T_world_held_corner'):
        obj_pose = np.asarray(bound['T_world_held_corner'], dtype=float)
        visual_scale = measured_scale
    elif scene_json.is_file():
        scene = read_json(scene_json)
        obj_pose = np.asarray(scene['T_world_object'], dtype=float)
        visual_scale = scene.get('visual_scale')
    else:
        layout = load_layout()
        import yaml
        task_cfg = yaml.safe_load((REPO / 'uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml').read_text())
        anchor = task_cfg['object_anchor']
        obj_pose = anchor_pose(layout, anchor['frame']) @ np.asarray(anchor['T_anchor_object'], dtype=float)
        visual_scale = measured_scale

    start_rf = groups[0]['start']
    rf_tool0 = Chain(problem.original_description, 'world', 'right_front_tool0').forward(start_rf)
    T_rf_obj = np.linalg.inv(rf_tool0) @ obj_pose
    carton_mesh = (REPO / 'uwa_cell_description/assets/carton_avocado_v1/carton.dae').resolve().as_uri()
    body = ET.SubElement(root, 'link', name='review_carried_carton')
    vis = ET.SubElement(body, 'visual')
    mesh_el = ET.SubElement(ET.SubElement(vis, 'geometry'), 'mesh', filename=carton_mesh)
    if visual_scale is not None:
        mesh_el.set('scale', ' '.join(map(str, visual_scale)))
    joint = ET.SubElement(root, 'joint', name='review_carton_grip', type='fixed')
    ET.SubElement(joint, 'parent', link='right_front_tool0')
    ET.SubElement(joint, 'child', link='review_carried_carton')
    ET.SubElement(joint, 'origin',
                  xyz=' '.join(map(str, T_rf_obj[:3, 3])),
                  rpy=' '.join(map(str, Rotation.from_matrix(T_rf_obj[:3, :3]).as_euler('xyz'))))
    return ET.tostring(root, encoding='unicode')


def prepare_review(package_dir, output_dir, *, snapshot_file=None, hw_config=DEFAULT_HW_CONFIG,
                   inventory=DEFAULT_INVENTORY, review_store_dir=None):
    """Bind proof, N100 snapshot, live deltas, FCL check, and isolated ReviewStore ticket."""
    package_dir = Path(package_dir).resolve()
    output_dir = Path(output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix='review-prep-') as tmp_str:
        tmp = Path(tmp_str)
        problem = HardwareProblem(tmp / 'rosmini-model', config(Path(hw_config)), Path(inventory))
        rosmini_identity = model_identity(problem)
        proof, groups, plan_start, plan_end, proof_sha, phase_sha = verify_hardware_package(package_dir, problem)

        n100_payload = read_json(snapshot_file) if snapshot_file else read_n100_snapshot()
        n100_snap = n100_payload['snapshot']
        prot = n100_payload['protection_status']

        n100_sig = n100_snap.get('model_signature')
        n100_id = n100_snap.get('model_identity')
        if n100_snap.get('protection_backend') != 'minimal':
            raise ValueError(f"Expected minimal N100 protection backend, got {n100_snap.get('protection_backend')!r}")
        if prot.get('known_collisions'):
            raise ValueError(f"Active N100 collisions reported: {prot['known_collisions']}")
        if prot.get('unavailable_arms'):
            raise ValueError(f"N100 unavailable arms: {prot['unavailable_arms']}")
        model_identity_match = (n100_id == rosmini_identity)

        live_q = extract_live_positions(n100_payload)
        obstacles = right_table_mount_obstacles(problem.original_description)
        env_urdf = append_obstacle_boxes(problem.description, obstacles, inertial=False)
        col = CollisionModel(env_urdf, tmp / 'env-fcl')
        for pair in ET.parse(problem.directory / 'moveit/robot.srdf').findall('disable_collisions'):
            col.scene.allowed_collision_matrix.set_entry(pair.get('link1'), pair.get('link2'), True)
        live_collision_free = bool(col.check(live_q)[0])

        arm_deltas = {}
        start_ready = True
        for arm in REQUIRED_ARMS:
            names = joint_names(arm)
            cur = np.array([live_q[j] for j in names], dtype=float)
            tgt = np.array([plan_start[j] for j in names], dtype=float)
            diff = cur - tgt
            wrapped = np.array([_wrap_angle_diff(c, t) for c, t in zip(cur, tgt)], dtype=float)
            max_abs = float(np.max(np.abs(diff)))
            if max_abs > START_CORRIDOR_RAD:
                start_ready = False
            arm_deltas[arm] = dict(
                max_abs_delta_rad=round(max_abs, 6),
                wrapped_max_abs_delta_rad=round(float(np.max(np.abs(wrapped))), 6),
                l2_delta_rad=round(float(np.linalg.norm(diff)), 6),
                within_start_tolerance=(max_abs <= START_CORRIDOR_RAD),
                live_q=[round(float(v), 6) for v in cur],
                plan_start_q=[round(float(v), 6) for v in tgt],
            )

        n100_review_status = n100_payload.get('review_status')
        if isinstance(n100_review_status, dict):
            live_store_status = n100_review_status
            review_store_source = 'n100'
        else:
            live_store_status = ReviewStore().status(TASK)
            review_store_source = 'rosmini_fallback'

        missing = []
        if not model_identity_match:
            missing.append('model_identity_mismatch')
        if not live_store_status.get('area_released'):
            missing.append('work_area_not_released')
        if not start_ready:
            moved = [a for a, info in arm_deltas.items() if not info['within_start_tolerance']]
            missing.append('arms_not_at_bound_grasp_start:' + ','.join(moved))
        missing.extend(['current_post_grasp_oak4_entry_photo', 'operator_motion_review_approve'])

        snap_path = output_dir / 'n100_snapshot.json'
        write_json(snap_path, n100_payload)
        snap_sha = sha256_file(snap_path)

        preview_urdf = build_preview_urdf(problem, package_dir, groups, proof=proof)
        (output_dir / 'preview.urdf').write_text(preview_urdf)

        nominal_jaws = {f'{a}_robotiq_85_left_knuckle_joint': 0.0 for a in REQUIRED_ARMS}
        preview_start = dict(plan_start, **nominal_jaws)
        preview = dict(
            start=preview_start,
            groups=groups,
            robot_description=preview_urdf,
            duration_s=proof['total_duration_s'],
        )
        review_speed = float(live_store_status['settings']['speed_percent']) if live_store_status.get('settings') else START_PERCENT
        component_hashes = [proof_sha] + [phase_sha[g['phase']] for g in groups] + [snap_sha]
        meta = dict(
            task=TASK,
            stage='motion',
            risk='high',
            summary='1:1 Carton 3-face drawing demo (left_rear UR7e; dry-run empty gripper then pen_grasp_v1)',
            reason=(
                'Qualified 30-phase 1:1 hardware sequence (0.1 rad/s, 83.33 mm/s TCP, 0.2 rad/s^2, '
                '>= 40 mm neighbor arm gap, right_table_mount enclosures, measured 440x342.5x180 mm carton). '
                'Staged in isolated ReviewStore pending work-area release, bound grasp start, and operator review.'
            ),
            arms=list(REQUIRED_ARMS),
            components=component_hashes,
            duration_s=proof['total_duration_s'],
            speed_percent=review_speed,
            requires_area=True,
            explicit_regular_start=True,
            executable=False,
        )

        iso_store_dir = Path(review_store_dir) if review_store_dir else (output_dir / 'isolated_review_store')
        iso_store = ReviewStore(iso_store_dir)
        ticket_id = iso_store.submit(f'carton-drawing-1to1/{proof_sha[:12]}', meta, preview)
        exported = iso_store.export(ticket_id)

        bundle = dict(
            schema_version=1,
            kind='carton_drawing_1to1_review_bundle',
            executable=False,
            robot_commands_sent=False,
            physical_tool_modes=['dry_run_empty_gripper', 'real_pen_grasp_v1'],
            model_identity_rosmini=rosmini_identity,
            model_signature_rosmini=problem.signature,
            model_identity_n100=n100_id,
            model_signature_n100=n100_sig,
            model_identity_match=model_identity_match,
            start_ready=start_ready,
            live_collision_free=live_collision_free,
            isolated_ticket_id=ticket_id,
            isolated_ticket_sha256=exported['sha256'],
            qualification_sha256=proof_sha,
            n100_snapshot_sha256=snap_sha,
            phase_sha256=phase_sha,
            bound_held_run=proof.get('bound_held_run'),
            meta=meta,
            preview=preview,
        )
        write_json(output_dir / 'review_bundle.json', bundle)

        pending_val = live_store_status.get('pending', 0)
        pending_count = len(pending_val) if isinstance(pending_val, (list, tuple)) else int(pending_val)
        n100_pending_count = None
        if isinstance(n100_review_status, dict):
            npv = n100_review_status.get('pending', 0)
            n100_pending_count = len(npv) if isinstance(npv, (list, tuple)) else int(npv)

        binding_report = dict(
            schema_version=1,
            executable=False,
            robot_commands_sent=False,
            dry_run_mode='empty_gripper_first_then_pen_grasp_v1',
            model_signature_rosmini=problem.signature,
            model_identity_rosmini=rosmini_identity,
            model_signature_n100=n100_sig,
            model_identity_n100=n100_id,
            model_identity_match=model_identity_match,
            n100_protection_backend=n100_snap.get('protection_backend'),
            n100_known_collisions=prot.get('known_collisions', []),
            n100_unavailable_arms=prot.get('unavailable_arms', []),
            live_collision_free=live_collision_free,
            start_tolerance_rad=START_CORRIDOR_RAD,
            start_ready=start_ready,
            arm_deltas=arm_deltas,
            review_store_source=review_store_source,
            n100_review_store_area_released=(
                bool(n100_review_status.get('area_released')) if isinstance(n100_review_status, dict) else None
            ),
            n100_review_store_session_id=(
                n100_review_status.get('session_id') if isinstance(n100_review_status, dict) else None
            ),
            n100_review_store_speed_percent=(
                float(n100_review_status['settings']['speed_percent'])
                if isinstance(n100_review_status, dict) and n100_review_status.get('settings')
                else None
            ),
            n100_review_store_pending=n100_pending_count,
            active_review_store_area_released=bool(live_store_status.get('area_released')),
            active_review_store_speed_percent=review_speed,
            active_review_store_pending=pending_count,
            bound_held_run=proof.get('bound_held_run'),
            missing_prerequisites=missing,
            isolated_review_store=str(iso_store_dir),
            isolated_ticket_id=ticket_id,
            isolated_ticket_sha256=exported['sha256'],
        )
        write_json(output_dir / 'binding_report.json', binding_report)
        return binding_report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, default=DEFAULT_PACKAGE)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--snapshot-file', type=Path, default=None)
    args = parser.parse_args()
    report = prepare_review(args.package, args.output, snapshot_file=args.snapshot_file)
    print(json.dumps({k: v for k, v in report.items() if k != 'arm_deltas'}, indent=2))


if __name__ == '__main__':
    main()
