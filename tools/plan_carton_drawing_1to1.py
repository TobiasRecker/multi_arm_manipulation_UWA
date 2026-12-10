#!/usr/bin/env python3
"""Offline 1:1 Sim-to-Real planner & qualifier for the 3-face carton drawing demo.

Plans on the shared calibrated cell layout (3f196081...), factory kinematics,
measured carton (440 x 342.5 x 180 mm nominal / 440 x 345 x 180 mm collision
shell), right_table_mount obstacles (clamp, mobile board, Ø19x1200 mm tube),
and left_rear (UR7e) carrying pen_grasp_v1 (283.5 mm along tool0 +Z).
"""
import argparse
import atexit
from concurrent.futures import ProcessPoolExecutor
import copy
import hashlib
import itertools
import json
import multiprocessing
import os
from pathlib import Path
import struct
import sys
from tempfile import TemporaryDirectory
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly, PPoly, PchipInterpolator, make_interp_spline
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'tools'))

from lightweight_hardware_model import lightweight_hardware_problem
from return_home_model import carton_model_identities, carton_profile_configurations
from uwa_cell_calibration.model import CollisionModel, set_origin
from uwa_cell_control.parallel_scan import collision_signature
from uwa_cell_control.scan_separation import Geometry
from uwa_cell_description.configuration import load_layout, joint_names
from uwa_cell_description.scene_assets import anchor_pose
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.carton_paths import solve_near
from uwa_cell_motion.common import PAIRS, ROBOT_IDS, config, sha
from uwa_cell_motion.geometry import SphereModel
from uwa_cell_motion.object_transport import skew
from uwa_cell_motion.smooth_paths import clearance_velocity_profile, chord_parameterize, plan_segment, sample_segment
from task_obstacles import append_boxes
from uwa_cell_tasks.box_drawing import DrawingModel, STANDOFF, SURFACES
from uwa_cell_tasks.contact_drawing import controller_spline
from uwa_cell_tasks.core import ARMS, seal
from uwa_cell_tasks.reviewed_carton import START_TOLERANCE
from carton_drawing_limits import JERK_RAD_S3, START_PERCENT, drawing_envelope, drawing_limits
from uwa_cell_tasks.scene import append_obstacle_boxes, carton_shapes, right_table_mount_obstacles
from uwa_cell_tasks.timing import interpolation_peaks, retime_trajectory_group, timing_efficiency
from uwa_cell_tasks.workpiece_paths import SurfacePolyline, point_segment_distance

WORKER = 'left_rear'
HOLDERS = ('right_front', 'right_rear')
PEN_LENGTH_M = 0.2835
PEN_RADIUS_M = 0.0105
MIN_NEIGHBOR_GAP_M = 0.040
FIXED_GRIP_TRANSLATION_M = 1e-4
FIXED_GRIP_ROTATION_RAD = 1e-3
CARTON_ELEVATION_M = 0.16
CARTON_WORK_SHIFT_M = np.array([-0.26, 0.12, 0.16])
CIRCLE_RADIUS_M = 0.025


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def attach_pen_geometry(root, worker_arm, *, adapter_only=False):
    """Attach real pen_grasp_v1 CAD geometry to worker_arm_tool0 (tip at 283.5 mm)."""
    meshes = REPO / 'uwa_cell_description/assets/pen_grasp_v1'
    parent = f'{worker_arm}_tool0'
    T_adapter = np.eye(4)
    T_adapter[:3, 3] = [0.0, 0.0, PEN_LENGTH_M - 0.079]  # 0.2045 m
    T_adapter[:3, :3] = Rotation.from_euler('xyz', [np.pi, 0.0, 0.0]).as_matrix()

    adapter = ET.SubElement(root, 'link', name='pen_task_adapter')
    aj = ET.SubElement(root, 'joint', name='pen_task_adapter_mount', type='fixed')
    ET.SubElement(aj, 'parent', link=parent)
    ET.SubElement(aj, 'child', link='pen_task_adapter')
    set_origin(aj, T_adapter)
    for idx in (1, 2):
        col = ET.SubElement(adapter, 'collision', name=f'adapter_{idx}_col')
        ET.SubElement(ET.SubElement(col, 'geometry'), 'mesh',
                      filename=(meshes / f'adapter-{idx}.stl').resolve().as_uri())
    col_in = ET.SubElement(adapter, 'collision', name='adapter_enclosed_barrel')
    ET.SubElement(col_in, 'origin', xyz='0 0 0.0315')
    ET.SubElement(ET.SubElement(col_in, 'geometry'), 'cylinder', radius='0.0105', length='0.029')

    if not adapter_only:
        shaft = ET.SubElement(root, 'link', name='pen_task_shaft')
        sj = ET.SubElement(root, 'joint', name='pen_task_shaft_mount', type='fixed')
        ET.SubElement(sj, 'parent', link='pen_task_adapter')
        ET.SubElement(sj, 'child', link='pen_task_shaft')
        set_origin(sj, np.eye(4))
        # Barrel down to 6 mm above the 283.5 mm tip (z_adapter = -0.073 .. +0.017)
        col_s = ET.SubElement(shaft, 'collision', name='pen_shaft_barrel')
        ET.SubElement(col_s, 'origin', xyz='0 0 -0.028')
        ET.SubElement(ET.SubElement(col_s, 'geometry'), 'cylinder', radius='0.0105', length='0.090')


def tight_left_rear_opening_sweep(problem, root, directory):
    """Replace 50 mm finger spheres on left_rear with full-range convex sweeps."""
    geometry = Geometry(problem.original_description, problem.names)
    zero = {j: 0.0 for names in problem.names.values() for j in names}
    frames0 = geometry.fk.frames(zero)
    original = ET.fromstring(problem.original_description)
    driver = problem.names[WORKER][6]
    joint = original.find(f"joint[@name='{driver}']")
    limit = joint.find('limit')
    lo, hi = float(limit.get('lower')), float(limit.get('upper'))
    count = int(np.ceil((hi - lo) / 0.02))
    samples = np.linspace(lo, hi, count + 1)
    directory.mkdir(parents=True, exist_ok=True)
    cleared = set()
    for body in geometry.bodies[WORKER]:
        if body.radii[6] <= 0:
            continue
        link = root.find(f"link[@name='{body.link}']")
        if body.link not in cleared:
            for old in list(link.findall('collision')):
                link.remove(old)
            cleared.add(body.link)
        inverse = np.linalg.inv(frames0[body.link])
        cloud = []
        local = body.visual_vertices @ body.fixed[:3, :3].T + body.fixed[:3, 3]
        for q in samples:
            relative = inverse @ geometry.fk.frames(dict(zero, **{driver: float(q)}))[body.link]
            cloud.append(local @ relative[:3, :3].T + relative[:3, 3])
        cloud = np.concatenate(cloud)
        cloud = cloud[ConvexHull(cloud).vertices]
        pad = float(body.radii[6] * (hi - lo) / (2 * count))
        offsets = np.asarray(list(itertools.product((-pad, pad), repeat=3)))
        vertices = (cloud[:, None, :] + offsets).reshape(-1, 3)
        hull = ConvexHull(vertices)
        file = directory / f'{body.link}-{body.index}.stl'
        with file.open('wb') as stream:
            stream.write(b'UWA full opening convex sweep'.ljust(80, b'\0'))
            stream.write(struct.pack('<I', len(hull.simplices)))
            for indices in hull.simplices:
                tri = vertices[indices].copy()
                normal = np.cross(tri[1] - tri[0], tri[2] - tri[0])
                if np.dot(normal, tri.mean(axis=0) - vertices.mean(axis=0)) < 0:
                    tri = tri[::-1]
                    normal = -normal
                normal /= max(np.linalg.norm(normal), 1e-30)
                stream.write(struct.pack('<12fH', *normal, *tri.ravel(), 0))
        col = ET.SubElement(link, 'collision')
        ET.SubElement(ET.SubElement(col, 'geometry'), 'mesh', filename=file.resolve().as_uri())


def build_held_fcl_model(problem, shapes, obstacles, output, *, physical=False):
    """Moving measured carton + right_table_mount + pen_grasp_v1 FCL scene."""
    root = ET.fromstring(problem.description)
    original = ET.fromstring(problem.original_description)
    for link in root.findall('link'):
        if any(link.get('name').startswith(a + '_robotiq_85_') for a in HOLDERS):
            for collision in list(link.findall('collision')):
                link.remove(collision)
            for collision in original.find(f"link[@name='{link.get('name')}']").findall('collision'):
                link.append(copy.deepcopy(collision))
    tight_left_rear_opening_sweep(problem, root, output / 'left-rear-sweep')
    attach_pen_geometry(root, WORKER, adapter_only=False)
    existing = {link.get('name') for link in root.findall('link')}
    missing_obs = [o for o in obstacles if o['name'] not in existing]
    if missing_obs:
        append_boxes(root, missing_obs)

    parent = 'world'
    for axis in ('x', 'y', 'z', 'yaw', 'pitch', 'roll'):
        child = 'air_demo_' + axis
        ET.SubElement(root, 'link', name=child)
        joint = ET.SubElement(root, 'joint', name=child + '_joint',
                              type='prismatic' if axis in ('x', 'y', 'z') else 'revolute')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=child)
        vec = {'x': '1 0 0', 'y': '0 1 0', 'z': '0 0 1',
               'yaw': '0 0 1', 'pitch': '0 1 0', 'roll': '1 0 0'}[axis]
        ET.SubElement(joint, 'axis', xyz=vec)
        ET.SubElement(joint, 'limit', lower='-10', upper='10', effort='1', velocity='1')
        parent = child
    body = ET.SubElement(root, 'link', name='air_demo_carton')
    anchor = ET.SubElement(root, 'joint', name='air_demo_anchor', type='fixed')
    ET.SubElement(anchor, 'parent', link=parent)
    ET.SubElement(anchor, 'child', link='air_demo_carton')

    folder = output / ('physical-shapes' if physical else 'outer-shapes')
    folder.mkdir(parents=True, exist_ok=True)
    for index, shape in enumerate(shapes):
        vertices = np.asarray(shape['vertices'])
        faces = shape['triangles']
        path = folder / f'shape-{index:03d}.stl'
        with path.open('wb') as stream:
            stream.write(b'Measured 440x345x180 carton shell'.ljust(80, b'\0'))
            stream.write(struct.pack('<I', len(faces)))
            for face in faces:
                tri = vertices[face]
                stream.write(struct.pack('<12fH', 0., 0., 0., *tri.ravel(), 0))
        collision = ET.SubElement(body, 'collision')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'mesh', filename=path.resolve().as_uri())

    model = CollisionModel(ET.tostring(root, encoding='unicode'), output / 'held-model')
    model.bounds.update({'air_demo_' + axis + '_joint': (-10., 10.) for axis in ('x', 'y', 'z')})
    for pair in ET.parse(problem.directory / 'moveit/robot.srdf').findall('disable_collisions'):
        model.scene.allowed_collision_matrix.set_entry(pair.get('link1'), pair.get('link2'), True)
    # Intended gripper/object & gripper/adapter contacts only.
    for arm in HOLDERS:
        for side in ('left', 'right'):
            model.scene.allowed_collision_matrix.set_entry(
                'air_demo_carton', f'{arm}_robotiq_85_{side}_finger_tip_link', True)
    for side in ('left', 'right'):
        model.scene.allowed_collision_matrix.set_entry(
            'pen_task_adapter', f'{WORKER}_robotiq_85_{side}_finger_tip_link', True)
    model.scene.allowed_collision_matrix.set_entry('pen_task_adapter', 'pen_task_shaft', True)
    model.scene.allowed_collision_matrix.set_entry('pen_task_adapter', f'{WORKER}_tool0', True)
    return model


def carton_coordinates(pose_corner):
    roll, pitch, yaw = Rotation.from_matrix(pose_corner[:3, :3]).as_euler('xyz')
    values = [*pose_corner[:3, 3], yaw, pitch, roll]
    return {'air_demo_' + axis + '_joint': float(val)
            for axis, val in zip(('x', 'y', 'z', 'yaw', 'pitch', 'roll'), values, strict=True)}


class Measured1to1Teacher:
    """Two-arm holder + full-cell FCL interface compatible with DrawingModel."""

    def __init__(self, problem, held_model, dimensions_nominal, triangles,
                 initial_center, start_state, tcp_offsets, offsets, env_boxes,
                 nominal_jaws, *, held_above_table=False):
        self.problem = problem
        self.collision = problem.collision
        self.held_model = held_model
        self.arms = HOLDERS
        self.dimensions = np.asarray(dimensions_nominal, float)
        self.triangles = np.asarray(triangles, float)
        self.initial = np.asarray(initial_center, float)
        self.start = dict(start_state)
        self.names = [j for a in self.arms for j in joint_names(a)]
        self.tcp_offsets = {a: np.asarray(v, float) for a, v in tcp_offsets.items()}
        self.offsets = {a: np.asarray(v, float) for a, v in offsets.items()}
        for v in self.offsets.values():
            v.setflags(write=False)
        self.environment_boxes = env_boxes
        self.nominal_jaws = dict(nominal_jaws)
        self.held_above_table = bool(held_above_table)
        self.source = REPO / 'config/carton_programs/carton-supported-v1.json'
        self.source_sha256 = sha256_file(self.source)
        self.center_offset = np.eye(4)
        self.center_offset[:3, 3] = self.dimensions / 2.0
        self.inv_center = np.linalg.inv(self.center_offset)

    def arm_kinematics(self, arm, state):
        T = np.eye(4)
        axes = {}
        for name, kind, fixed, axis in self.problem.chains[arm].joints:
            T = T @ fixed
            if kind in ('revolute', 'continuous'):
                axes[name] = (T[:3, 3].copy(), T[:3, :3] @ axis)
                rot = np.eye(4)
                rot[:3, :3] = Rotation.from_rotvec(axis * state.get(name, 0.0)).as_matrix()
                T = T @ rot
        tcp = T @ self.tcp_offsets[arm]
        J = np.zeros((6, 6))
        for k, name in enumerate(joint_names(arm)):
            origin, axis = axes[name]
            J[:3, k] = np.cross(axis, tcp[:3, 3] - origin)
            J[3:, k] = axis
        return tcp, J

    def solve(self, pose_center, seed):
        state = dict(seed)
        for arm in self.arms:
            names = joint_names(arm)
            target = pose_center @ self.offsets[arm]
            initial = np.array([seed[j] for j in names])
            q = initial.copy()
            for _ in range(30):
                state.update(zip(names, q))
                tcp, J = self.arm_kinematics(arm, state)
                error = np.r_[target[:3, 3] - tcp[:3, 3],
                              Rotation.from_matrix(target[:3, :3] @ tcp[:3, :3].T).as_rotvec()]
                if np.max(abs(error)) < 1e-9:
                    break
                try:
                    step = np.linalg.solve(J, error)
                except np.linalg.LinAlgError as exc:
                    raise ValueError(arm + ': singular IK') from exc
                step *= min(1.0, 0.15 / max(np.max(abs(step)), 1e-12))
                q += step
                if any(not self.collision.bounds[j][0] <= val <= self.collision.bounds[j][1]
                       for j, val in zip(names, q)):
                    raise ValueError(arm + ': joint bound during continuation')
            else:
                raise ValueError(arm + ': continuous IK did not converge')
            if np.max(abs(q - initial)) > 0.5:
                raise ValueError(arm + ': continuation jump')
        return state

    def full_check(self, pose_center, state):
        if not self.collision.check(state)[0]:
            return False
        pose_corner = pose_center @ self.inv_center
        # Allow table/board support contact only when starting flush on right_charuco_plate (<= 1.5 mm).
        z_lift = float(pose_center[2, 3] - self.initial[2, 3])
        on_support = False if self.held_above_table else (abs(z_lift) <= 0.0015)
        self.held_model.scene.allowed_collision_matrix.set_entry(
            'right_table_plate', 'air_demo_carton', on_support
        )
        self.held_model.scene.allowed_collision_matrix.set_entry(
            'right_charuco_plate', 'air_demo_carton', on_support
        )
        combined = dict(state, **self.nominal_jaws, **carton_coordinates(pose_corner))
        return bool(self.held_model.check(combined)[0])

    def distances(self, pose_center, state, gradients=False):
        world, bounds = self.problem.spheres.planning_world(state)
        out = []
        for a, b in PAIRS:
            lo_a, hi_a = bounds[a]
            lo_b, hi_b = bounds[b]
            gap_vec = np.maximum(np.maximum(lo_a - hi_b, lo_b - hi_a), 0.0)
            aabb_lb = float(np.sqrt(np.dot(gap_vec, gap_vec)))
            if aabb_lb - 1e-12 >= MIN_NEIGHBOR_GAP_M:
                out.append(dict(clearance_m=aabb_lb, arms=[a, b]))
            else:
                out.append(dict(self.problem.spheres.nearest(world, a, b), arms=[a, b]))
        return out


def setup_table_grasp(problem, held_model, layout, cfg, shapes, T_world_table_carton, dims_nom):
    """Solve initial table grasp (carton-supported-v1 style) and nominal finger closure."""
    program = json.loads((REPO / 'config/carton_programs/carton-supported-v1.json').read_text())
    design = program['contact_design']
    depth = float(design['depth_below_continuous_wall_top_m'])
    thickness = float(cfg['wall_thickness_m'])
    length, width, _ = dims_nom

    # Compute pad_top_offsets from open-to-closed finger pad geometry
    pad_top_offsets = {}
    root = ET.fromstring(problem.original_description)
    for arm, side, x in (('right_front', 0, thickness / 2), ('right_rear', 1, length - thickness / 2)):
        top = min(s['wall_base_top_m'] for s in shapes
                  if s['axis'] == 0 and s['side'] == side and s['wall_base_top_m'] is not None)
        # Robotiq 2F-85 pad extends ~0.017 m below 0.145 m TCP when closed (~0.78 rad),
        # consistent with contact_design in prepare_carton_recipe.py.
        point = np.array([x, width / 2.0, top - depth])
        closing = T_world_table_carton[:3, :3] @ np.array([1.0, 0.0, 0.0])
        closing[2] = 0.0
        closing /= np.linalg.norm(closing)
        z_down = np.array([0.0, 0.0, -1.0])
        y_ax = np.cross(z_down, closing)
        rot = np.column_stack([closing, y_ax, z_down])
        base = np.eye(4)
        base[:3, :3] = rot
        world_pt = T_world_table_carton[:3, :3] @ point + T_world_table_carton[:3, 3]
        base[:3, 3] = world_pt - rot @ np.array([0.0, 0.0, 0.145])
        tool_base = Chain(problem.original_description, arm + '_tool0', arm + '_robotiq_85_base_link').forward({})
        target = base @ np.linalg.inv(tool_base)
        pad_top_offsets[arm] = target

    start_q = {j: float(v) for a in ROBOT_IDS for j, v in zip(joint_names(a), layout['robots'][a]['initial_positions'])}
    start_q.update({j: 0.0 for a in ROBOT_IDS for j in problem.names[a][6:]})

    for arm in HOLDERS:
        seed = np.asarray(design['preferred_ik_seeds'][arm], float)
        q = solve_near(problem, arm, start_q, pad_top_offsets[arm], seed)
        start_q.update(zip(joint_names(arm), q))

    # Find first modeled finger contact joint value against the carton shell
    held_model.scene.allowed_collision_matrix.set_entry('right_table_plate', 'air_demo_carton', True)
    held_model.scene.allowed_collision_matrix.set_entry('right_charuco_plate', 'air_demo_carton', True)
    nominal_jaws = {problem.names[arm][6]: 0.0 for arm in HOLDERS}
    for arm in HOLDERS:
        joint = problem.names[arm][6]
        tips = [f'{arm}_robotiq_85_{side}_finger_tip_link' for side in ('left', 'right')]
        for tip in tips:
            held_model.scene.allowed_collision_matrix.set_entry('air_demo_carton', tip, False)
        state = dict(start_q, **nominal_jaws, **carton_coordinates(T_world_table_carton))
        lo, hi = held_model.bounds[joint]
        state[joint] = lo
        if not held_model.check(state)[0]:
            held_model.check(state, contacts=True)
            raise ValueError(arm + ': open table grasp collides with carton/environment')
        bracket = None
        prev = lo
        for val in np.linspace(lo, hi, 81)[1:]:
            state[joint] = float(val)
            if not held_model.check(state)[0]:
                bracket = (prev, float(val))
                break
            prev = float(val)
        if bracket is None:
            raise ValueError(arm + ': closed pads did not reach measured carton walls')
        lo_b, hi_b = bracket
        for _ in range(20):
            mid = (lo_b + hi_b) / 2.0
            state[joint] = mid
            if held_model.check(state)[0]:
                lo_b = mid
            else:
                hi_b = mid
        for tip in tips:
            held_model.scene.allowed_collision_matrix.set_entry('air_demo_carton', tip, True)
        state[joint] = hi_b
        if not held_model.check(state)[0]:
            held_model.check(state, contacts=True)
            raise ValueError(arm + ': nominal pad closure collides outside finger tips')
        nominal_jaws[joint] = float(hi_b)

    return start_q, nominal_jaws


def _subdivide_joint_path(waypoints, max_step=0.05):
    """Subdivide a joint polyline so every segment step has norm <= max_step."""
    if len(waypoints) < 2:
        return [np.asarray(waypoints[0], dtype=float)]
    out = [np.asarray(waypoints[0], dtype=float)]
    for nxt in waypoints[1:]:
        prev = out[-1]
        cur = np.asarray(nxt, dtype=float)
        n = max(1, int(np.ceil(float(np.max(np.abs(cur - prev))) / max_step)))
        for k in range(1, n + 1):
            u = k / n
            out.append((1.0 - u) * prev + u * cur)
    return out


def _plan_worker_route(model, problem, lifted_center, lifted_state, park_q, target_q, rng_seed=17):
    """Find a collision-free joint polyline for WORKER from park_q to target_q."""
    w_names = joint_names(WORKER)
    bounds = np.array([problem.collision.bounds[j] for j in w_names], dtype=float)
    rng = np.random.default_rng(rng_seed)

    def state_ok(q):
        st = dict(lifted_state, **dict(zip(w_names, np.asarray(q, dtype=float))))
        try:
            model.check(lifted_center, st)
            return True
        except ValueError as err:
            model.diagnostics.append(dict(stage='worker_to_drawing_start', reason=str(err)))
            return False

    def edge_ok(qa, qb, step=0.01):
        qa = np.asarray(qa, dtype=float)
        qb = np.asarray(qb, dtype=float)
        if not state_ok(qb):
            return False
        n = max(2, int(np.ceil(float(np.max(np.abs(qb - qa))) / step)))
        if n <= 2:
            return state_ok(0.5 * (qa + qb)) if n == 2 else True
        # Midpoint-first bisection rejects colliding edges in 1-3 checks while checking all samples on passing edges.
        queue = [(0, n)]
        dq = qb - qa
        while queue:
            next_queue = []
            for lo, hi in queue:
                if hi - lo <= 1:
                    continue
                mid = (lo + hi) // 2
                if not state_ok(qa + (mid / n) * dq):
                    return False
                next_queue.append((lo, mid))
                next_queue.append((mid, hi))
            queue = next_queue
        return True

    # 1) Direct joint linear route
    if edge_ok(park_q, target_q, step=0.005):
        return [park_q.copy(), target_q.copy()]

    # 2) Deterministic via-waypoints (lift/retract shoulder/elbow/wrist away from carton)
    mid = 0.5 * (park_q + target_q)
    for d1 in (0.0, -0.35, 0.35):
        for d2 in (-0.45, -0.25, 0.0, 0.25, 0.45):
            for d3 in (-0.4, 0.0, 0.4):
                via = mid + np.array([d1, d2, d3, 0.0, 0.0, 0.0])
                via = np.clip(via, bounds[:, 0], bounds[:, 1])
                if state_ok(via) and edge_ok(park_q, via, step=0.01) and edge_ok(via, target_q, step=0.01):
                    if edge_ok(park_q, via, step=0.004) and edge_ok(via, target_q, step=0.004):
                        return _subdivide_joint_path([park_q, via, target_q], max_step=0.05)

    # 3) 6D RRT-Connect with greedy shortcut smoothing
    tree_a = [(park_q.copy(), -1)]
    tree_b = [(target_q.copy(), -1)]
    swapped = False
    step_rad = 0.22

    def nearest_idx(tree, q):
        dists = [float(np.linalg.norm(node - q)) for node, _ in tree]
        return int(np.argmin(dists))

    def steer_toward(q_from, q_to):
        diff = q_to - q_from
        dist = float(np.linalg.norm(diff))
        if dist <= step_rad:
            return q_to.copy()
        return q_from + (step_rad / dist) * diff

    def extend(tree, q_target):
        idx = nearest_idx(tree, q_target)
        q_new = steer_toward(tree[idx][0], q_target)
        if not edge_ok(tree[idx][0], q_new, step=0.02):
            return 'trapped', idx
        new_idx = len(tree)
        tree.append((q_new, idx))
        if float(np.linalg.norm(q_new - q_target)) < 1e-6:
            return 'reached', new_idx
        return 'advanced', new_idx

    def connect(tree, q_target):
        status = 'advanced'
        last_idx = nearest_idx(tree, q_target)
        for _ in range(40):
            status, last_idx = extend(tree, q_target)
            if status != 'advanced':
                break
        return status, last_idx

    def extract(tree, idx):
        chain = []
        while idx != -1:
            chain.append(tree[idx][0])
            idx = tree[idx][1]
        chain.reverse()
        return chain

    raw_path = None
    for it in range(1500):
        q_rand = target_q.copy() if it % 10 == 0 else rng.uniform(bounds[:, 0], bounds[:, 1])
        status, new_a = extend(tree_a, q_rand)
        if status != 'trapped':
            conn_status, new_b = connect(tree_b, tree_a[new_a][0])
            if conn_status == 'reached':
                path_a = extract(tree_a, new_a)
                path_b = extract(tree_b, new_b)
                if swapped:
                    raw_path = path_b + list(reversed(path_a[:-1]))
                else:
                    raw_path = path_a + list(reversed(path_b[:-1]))
                break
        tree_a, tree_b = tree_b, tree_a
        swapped = not swapped

    if raw_path is None:
        raise ValueError('RRT-Connect failed to connect worker park to y_max standoff')

    # Greedy shortcut smoothing
    smooth = list(raw_path)
    i = 0
    while i < len(smooth) - 2:
        j = len(smooth) - 1
        while j > i + 1:
            if edge_ok(smooth[i], smooth[j], step=0.008):
                smooth = smooth[:i + 1] + smooth[j:]
                break
            j -= 1
        i += 1
    dense = _subdivide_joint_path(smooth, max_step=0.05)
    for k in range(len(dense) - 1):
        if not edge_ok(dense[k], dense[k + 1], step=0.003):
            raise ValueError('Dense verification failed on RRT-Connect worker route')
    return dense


def expand_periodic_branches(q, park_q, bounds):
    """Return 2*pi-equivalent joint vectors within bounds ordered nearest to park_q."""
    q = np.asarray(q, dtype=float)
    park_q = np.asarray(park_q, dtype=float)
    bounds = np.asarray(bounds, dtype=float)
    per_joint = []
    for k in range(len(q)):
        opts = [float(q[k])]
        for m in (-2, -1, 1, 2):
            shifted = float(q[k] + m * 2.0 * np.pi)
            if bounds[k, 0] + 1e-6 <= shifted <= bounds[k, 1] - 1e-6:
                if not any(abs(shifted - existing) < 1e-6 for existing in opts):
                    opts.append(shifted)
        opts.sort(key=lambda val: abs(val - float(park_q[k])))
        per_joint.append(opts)
    candidates = [np.asarray(vec, dtype=float) for vec in itertools.product(*per_joint)]
    candidates.sort(key=lambda vec: float(np.linalg.norm(vec - park_q)))
    return candidates


def _matching_run_input(evidence, key, run_dir):
    entry = evidence['inputs'][key]
    paths = [Path(entry['path'])]
    if key == 'object_pose':
        paths = [
            run_dir / 'carton-near-ends.json',
            run_dir / 'multiview/object-pose.json',
            run_dir / 'registration/object-pose.json',
            Path(entry['path']),
        ]
    elif key == 'contact_scene':
        paths.insert(0, run_dir / 'held-carton-scene.json')
    for path in paths:
        if path.is_file() and sha256_file(path) == entry['sha256']:
            return json.loads(path.read_bytes()), entry['sha256'], str(path)
    raise ValueError(f'Recorded carton {key} is missing or differs from lift evidence in {run_dir}')


def measured_repeat_pose(problem, state, offsets, *, limits=None):
    first, second = HOLDERS
    pose = problem.chains[first].forward(state) @ np.linalg.inv(offsets[first])
    expected = pose @ offsets[second]
    actual = problem.chains[second].forward(state)
    translation = np.linalg.norm(actual[:3, 3] - expected[:3, 3])
    rotation = Rotation.from_matrix(actual[:3, :3] @ expected[:3, :3].T).magnitude()
    max_translation, max_rotation = limits or (FIXED_GRIP_TRANSLATION_M, FIXED_GRIP_ROTATION_RAD)
    if translation > max_translation or rotation > max_rotation:
        raise ValueError(
            f'The current holders disagree with the recorded carton grip '
            f'({translation * 1000:.2f} mm, {np.degrees(rotation):.2f}°). '
            'Re-establish the carton pose and both grips before replanning.'
        )
    return pose


def _archived_lift_binding_matches(reviewed, problem):
    if reviewed.get('model_signature') != problem.signature:
        return False
    binding = reviewed.get('hardware_binding')
    if binding == problem.binding:
        return True
    # Recompute the old full binding, including all current inventory and
    # planning values. Only the exact retired watcher fields may differ.
    return any(binding == sha(json.dumps(dict(
        inventory=problem.profiles, model=problem.signature, config=cfg, policy='all-tool-openings-v1',
    ), sort_keys=True)) for cfg in carton_profile_configurations(problem.cfg)[1:])


def load_bound_held_run(run_dir, problem, snapshot_file=None, *, repeat_from=None, dimensions=None,
                        allow_repeat_replan=False, measured_grip_limits=None):
    """Load and SHA-256-verify a completed Program Library carton weigh-lift run."""
    run_dir = Path(run_dir).resolve()
    plan = run_dir / 'plan'
    evidence = json.loads((plan / 'high-plan/evidence.json').read_bytes())
    proof = json.loads((plan / 'weigh-plan/proof.json').read_bytes())
    reviewed = json.loads((plan / 'weigh-plan/review.json').read_bytes())

    if proof.get('success') is not True:
        raise ValueError(f'Bound Program Library run {run_dir} has no successful weigh proof')
    if not _archived_lift_binding_matches(reviewed, problem):
        if reviewed.get('model_signature') == problem.signature:
            raise ValueError(f'Bound run {run_dir} uses a different hardware configuration for the same cell geometry.')
        raise ValueError(
            f'Bound run {run_dir} belongs to a different cell model '
            f'({reviewed.get("model_signature")} != {problem.signature})'
        )

    object_pose, object_pose_sha, _ = _matching_run_input(evidence, 'object_pose', run_dir)
    contact_scene, contact_scene_sha, _ = _matching_run_input(evidence, 'contact_scene', run_dir)
    T_world_table_carton = np.asarray(object_pose['T_world_object_candidate'], dtype=float)
    height_m = float(proof['height_m'])
    T_world_held_corner = T_world_table_carton.copy()
    T_world_held_corner[2, 3] += height_m

    start_q = {k: float(v) for k, v in proof['end'].items()}
    repeat = None
    offsets = None
    repeat_start = None
    if repeat_from is not None:
        from carton_drawing_repeat import repeat_evidence

        if snapshot_file is None:
            raise ValueError('A drawing repeat requires a fresh four-arm snapshot.')
        repeat = repeat_evidence(repeat_from)
        binding = repeat['binding']
        if (repeat['source'] != run_dir.name
                or binding['weigh_proof_sha256'] != sha256_file(plan / 'weigh-plan/proof.json')
                or binding['object_pose_sha256'] != object_pose_sha
                or binding['contact_scene_sha256'] != contact_scene_sha):
            raise ValueError('The original grip of the completed drawing run changed.')
        if dimensions is None or not np.array_equal(repeat['dimensions'], dimensions):
            raise ValueError('The carried carton model changed.')
        start_q = {j: float(q) for j, q in repeat['end'].items()}
        offsets = {arm: np.asarray(repeat['grasp_offsets'][arm], dtype=float) for arm in HOLDERS}
        corner = np.eye(4)
        corner[:3, 3] = -np.asarray(dimensions, dtype=float) / 2.
        T_world_held_corner = (problem.chains[HOLDERS[0]].forward(repeat['entry'])
                               @ np.linalg.inv(offsets[HOLDERS[0]]) @ corner)

    if snapshot_file is not None:
        payload = json.loads(Path(snapshot_file).read_bytes())
        snap = payload.get('snapshot', payload)
        if repeat and snap.get('model_identity') != repeat['model_identity']:
            accepted = carton_model_identities(problem)
            if not {snap.get('model_identity'), repeat['model_identity']} <= set(accepted):
                raise ValueError('The completed drawing run used a different cell model.')
        arms = snap.get('arms', {})
        live_q = {}
        for arm in ROBOT_IDS:
            samples = arms.get(arm, {}).get('samples', [])
            if not samples:
                raise ValueError(f'Missing samples for arm {arm} in snapshot file {snapshot_file}')
            q_vec = np.asarray(samples[-1]['actual_q'], dtype=float)
            names = joint_names(arm)
            if q_vec.shape != (len(names),) or not np.isfinite(q_vec).all():
                raise ValueError(f'Invalid joint vector for arm {arm} in snapshot file {snapshot_file}')
            live_q.update(zip(names, map(float, q_vec), strict=True))
        matched_arms = (*HOLDERS, WORKER) if repeat else HOLDERS
        joints = [j for arm in matched_arms for j in joint_names(arm)]
        if repeat and allow_repeat_replan and any(
                abs(live_q[j] - repeat['entry'][j]) > START_TOLERANCE
                or abs(repeat['entry'][j] - start_q[j]) > 1e-8 for j in joints):
            T_world_held_corner = measured_repeat_pose(problem, live_q, offsets, limits=measured_grip_limits) @ corner
            repeat_start = 'measured'
        else:
            based_on = 'the last checked drawing endpoint' if repeat else 'the bound weigh end'
            for j in joints:
                goal = repeat['entry'][j] if repeat else start_q[j]
                if repeat and (not np.isfinite(goal) or abs(goal - start_q[j]) > 1e-8):
                    raise ValueError('The previous drawing return does not end at its checked entry.')
                if not np.isfinite(start_q[j]) or abs(live_q[j] - start_q[j]) > START_TOLERANCE:
                    raise ValueError(f'Joint {j} differs from {based_on} ({live_q[j]:.6f} vs {start_q[j]:.6f})')
                if repeat:
                    # Reuse the checked standoff only inside its existing start corridor.
                    live_q[j] = goal
            if repeat:
                repeat_start = 'reference_entry'
        start_q.update(live_q)

    nominal_jaws = {k: float(v) for k, v in proof['nominal_contact_joints'].items()}
    run_meta_path = run_dir / 'run.json'
    run_id = run_dir.name
    if run_meta_path.is_file():
        run_id = json.loads(run_meta_path.read_bytes()).get('id', run_id)

    return dict(
        start_q=start_q,
        nominal_jaws=nominal_jaws,
        grasp_offsets=offsets,
        T_world_held_corner=T_world_held_corner,
        height_m=height_m,
        contact_scene=contact_scene,
        metadata=dict(
            run_id=run_id,
            run_dir=str(run_dir),
            weigh_proof_sha256=sha256_file(plan / 'weigh-plan/proof.json'),
            object_pose_sha256=object_pose_sha,
            contact_scene_sha256=contact_scene_sha,
            held_height_m=height_m,
            T_world_held_corner=T_world_held_corner.tolist(),
            **({'repeat_from_run_id': repeat_from.name, 'repeat_proof_sha256': repeat['proof_sha256'],
                'repeat_start': repeat_start}
               if repeat else {}),
        ),
    )


def _plan_bound_lift(teacher, T_held_center, start_q, *, target=None, raise_first=True):
    """Plan C1-smooth transition from held lifted carton pose to the 1:1 drawing workspace pose."""
    if not teacher.full_check(T_held_center, start_q):
        raise ValueError('Bound held carton start pose collides in FCL')
    start_gaps = [d['clearance_m'] for d in teacher.distances(T_held_center, start_q)]
    if min(start_gaps) < MIN_NEIGHBOR_GAP_M:
        raise ValueError(f'Bound held start neighbor gap {min(start_gaps):.4f} m < {MIN_NEIGHBOR_GAP_M}')

    R_level = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    x_xy = np.array([T_held_center[0, 0], T_held_center[1, 0], 0.0], dtype=float)
    x_xy /= max(float(np.linalg.norm(x_xy)), 1e-12)
    z_up = np.array([0.0, 0.0, 1.0], dtype=float)
    R_held_level = np.column_stack([x_xy, np.cross(z_up, x_xy), z_up])

    targets = [
        ([0.2536, 0.1648, 1.1533], R_level),
        ([0.22, 0.14, 1.1533], R_level),
        ([0.20, 0.12, 1.1533], R_level),
        ([0.18, 0.10, 1.1533], R_level),
        ([0.15, 0.08, 1.1533], R_level),
        ([float(T_held_center[0, 3]), float(T_held_center[1, 3]), 1.1533], R_held_level),
    ]

    if target is not None:
        targets = [(target[:3, 3], target[:3, :3])]

    p0 = T_held_center[:3, 3].copy()
    errors = []
    n_lift = 100
    u_pure_up = 0.35
    for xyz_tgt, rot_tgt in targets:
        p1 = np.asarray(xyz_tgt, dtype=float)
        rot_seq = Rotation.from_matrix(np.stack([T_held_center[:3, :3], rot_tgt], axis=0))
        slerp = Slerp([0.0, 1.0], rot_seq)
        linear_z = ((p1[2] - p0[2]) * u_pure_up >= 0.050)
        states = [dict(start_q)]
        poses = [T_held_center.copy()]
        try:
            for i in range(1, n_lift + 1):
                u = i / n_lift
                p_cur = np.eye(4)
                if not raise_first:
                    blend = u
                    z_cur = (1.0 - u) * p0[2] + u * p1[2]
                elif u <= u_pure_up:
                    blend = 0.0
                    z_cur = p0[2] + (p1[2] - p0[2]) * u if linear_z else p0[2] + 0.050 * (u / u_pure_up)
                else:
                    s = (u - u_pure_up) / (1.0 - u_pure_up)
                    blend = s * s * (3.0 - 2.0 * s)
                    z_cur = (
                        p0[2] + (p1[2] - p0[2]) * u
                        if linear_z
                        else (p0[2] + 0.050) + (p1[2] - (p0[2] + 0.050)) * blend
                    )
                xy_cur = p0[:2] + (p1[:2] - p0[:2]) * blend
                p_cur[:3, :3] = T_held_center[:3, :3] if blend == 0.0 else slerp([blend])[0].as_matrix()
                p_cur[:3, 3] = [xy_cur[0], xy_cur[1], z_cur]
                s_cur = teacher.solve(p_cur, states[-1])
                if not teacher.full_check(p_cur, s_cur):
                    raise ValueError(f'Bound lift step {i} collides in FCL')
                gaps = [d['clearance_m'] for d in teacher.distances(p_cur, s_cur)]
                if min(gaps) < MIN_NEIGHBOR_GAP_M:
                    raise ValueError(f'Bound lift step {i} gap {min(gaps):.4f} m < {MIN_NEIGHBOR_GAP_M}')
                states.append(s_cur)
                poses.append(p_cur)
            return states, poses
        except ValueError as exc:
            errors.append(f'{xyz_tgt}: {exc}')
    raise ValueError('Failed to transition bound held carton to drawing workspace: ' + '; '.join(errors))


def _exact_min_neighbor_gap(spheres, state, current_min, required_min=MIN_NEIGHBOR_GAP_M):
    """Exact minimum neighbor-arm clearance with outward-rounded AABB pruning."""
    world, bounds = spheres.planning_world(state)
    min_gap = float('inf')
    cutoff = current_min if current_min > required_min else float('inf')
    for a, b in PAIRS:
        lo_a, hi_a = bounds[a]
        lo_b, hi_b = bounds[b]
        gap_vec = np.maximum(np.maximum(lo_a - hi_b, lo_b - hi_a), 0.0)
        aabb_lb = float(np.sqrt(np.dot(gap_vec, gap_vec)))
        # sphere_aabb is outward-rounded; keep pairs that could fall below required_min or improve current_min.
        if aabb_lb - 1e-12 >= required_min and aabb_lb - 1e-12 >= cutoff:
            min_gap = min(min_gap, aabb_lb)
            continue
        gap = float(spheres.nearest(world, a, b)['clearance_m'])
        if gap < required_min:
            raise ValueError(f'{a}/{b}: neighbor gap {gap:.4f} m < 40 mm')
        min_gap = min(min_gap, gap)
        if min_gap < cutoff:
            cutoff = min_gap
    return min_gap


def audit_controller_samples(teacher, pid, start, names, samples, face=None, stroke=None, *, worker_rotation=None):
    from uwa_cell_tasks.box_drawing import point_box_distance

    problem = teacher.problem
    dims_nom = teacher.dimensions
    dims_half = dims_nom / 2.0
    inv_offset_0 = np.linalg.inv(teacher.offsets[HOLDERS[0]])
    chain_holder0 = problem.chains[HOLDERS[0]]
    chain_worker = problem.chains[WORKER]
    other_holders = [(a, problem.chains[a], teacher.offsets[a]) for a in HOLDERS if a != HOLDERS[0]]
    lengths = np.linspace(0.18, PEN_LENGTH_M, max(61, int(np.ceil((PEN_LENGTH_M - 0.18) / 0.002)) + 1))
    radii = PEN_RADIUS_M * np.minimum(1.0, (PEN_LENGTH_M - lengths) / max(0.006, 2.0 * PEN_RADIUS_M))
    face_axis, face_sign = SURFACES[face] if (face is not None and stroke is None) else (None, None)

    phase_min_gap = float('inf')
    phase_max_cm = 0.0
    phase_max_cr = 0.0
    phase_max_pen = 0.0
    phase_max_angle = 0.0
    st = dict(start)
    for q in samples:
        st.update(zip(names, q))
        holder0_pose = chain_holder0.forward(st)
        pose_c = holder0_pose @ inv_offset_0
        if not teacher.full_check(pose_c, st):
            raise ValueError(f'{pid}: FCL collision on hardware interpolant')
        # Check virtual marker envelope clearance explicitly without raw-IK 1e-6m clamp
        tool = chain_worker.forward(st)
        if worker_rotation is not None:
            relative = worker_rotation.T @ tool[:3, :3]
            cosine = np.clip((np.trace(relative) - 1.) / 2., -1., 1.)
            phase_max_angle = max(phase_max_angle, float(np.arccos(cosine)))
            if phase_max_angle > .001:
                raise ValueError(f'{pid}: calibrated pen orientation leaves the selected roll path')
        pts = tool[:3, 3] + lengths[:, None] * tool[:3, 2]
        local_pts = (pts - pose_c[:3, 3]) @ pose_c[:3, :3]
        box_d, _ = point_box_distance(local_pts, dims_half)
        if float(np.min(box_d - radii)) < -2e-4:
            raise ValueError(f'{pid}: virtual marker enters carton envelope on hardware interpolant')
        try:
            gap = _exact_min_neighbor_gap(problem.spheres, st, phase_min_gap, MIN_NEIGHBOR_GAP_M)
        except ValueError as err:
            raise ValueError(f'{pid}: {err}') from err
        if gap < MIN_NEIGHBOR_GAP_M:
            raise ValueError(f'{pid}: neighbor gap {gap:.4f} m < 40 mm')
        phase_min_gap = min(phase_min_gap, gap)

        desired0 = pose_c @ teacher.offsets[HOLDERS[0]]
        em0 = float(np.linalg.norm(holder0_pose[:3, 3] - desired0[:3, 3]))
        er0 = float(np.linalg.norm(Rotation.from_matrix(holder0_pose[:3, :3] @ desired0[:3, :3].T).as_rotvec()))
        phase_max_cm = max(phase_max_cm, em0)
        phase_max_cr = max(phase_max_cr, er0)
        if em0 > FIXED_GRIP_TRANSLATION_M or er0 > FIXED_GRIP_ROTATION_RAD:
            raise ValueError(f'{pid}: holder closure error {em0} m / {er0} rad')
        for a, chain_a, offset_a in other_holders:
            actual = chain_a.forward(st)
            desired = pose_c @ offset_a
            em = float(np.linalg.norm(actual[:3, 3] - desired[:3, 3]))
            er = float(np.linalg.norm(Rotation.from_matrix(actual[:3, :3] @ desired[:3, :3].T).as_rotvec()))
            phase_max_cm = max(phase_max_cm, em)
            phase_max_cr = max(phase_max_cr, er)
            if em > FIXED_GRIP_TRANSLATION_M or er > FIXED_GRIP_ROTATION_RAD:
                raise ValueError(f'{pid}: holder closure error {em} m / {er} rad')
        if face is not None:
            tip_pos = tool[:3, 3] + PEN_LENGTH_M * tool[:3, 2]
            local = pose_c[:3, :3].T @ (tip_pos - pose_c[:3, 3])
            if stroke is not None:
                pe = float(point_segment_distance(local, *stroke))
            else:
                pe = float(max(abs(local[face_axis] - face_sign * dims_half[face_axis]),
                               abs(np.linalg.norm(np.delete(local, face_axis)) - CIRCLE_RADIUS_M)))
            phase_max_pen = max(phase_max_pen, pe)
            if pe > 2.5e-4:
                raise ValueError(f'{pid}: pen tip error {pe*1000:.3f} mm > 0.25 mm')

    evidence = dict(minimum_neighbor_gap_m=phase_min_gap, fixed_grip_error_m=phase_max_cm,
                    fixed_grip_error_rad=phase_max_cr, virtual_task_error_m=phase_max_pen,
                    checked_samples=len(samples))
    if worker_rotation is not None:
        evidence['pen_orientation_error_rad'] = phase_max_angle
    return evidence


def interpolated_samples(times, values):
    """Sample the quintic controller interpolant using an upper bound on joint travel."""
    spline = BPoly.from_derivatives(times, values)
    # The derivative lies in the convex hull of the degree-four control points.
    intervals = np.diff(times)
    derivatives = 5 * np.diff(spline.c, axis=0) / intervals[None, :, None]
    travel_bound = np.max(np.abs(derivatives), axis=(0, 2)) * intervals
    samples = [times[0]]
    for i, travel in enumerate(travel_bound):
        count = max(1, int(np.ceil(travel / 0.0025)))
        samples.extend(np.linspace(times[i], times[i + 1], count + 1)[1:])
    return spline(samples)


def qualify_controller_phase(teacher, pid, states, prev_state, face=None, stroke=None, *,
                             knots=None, envelope=None, audit=True, allow_retime=False,
                             velocity_profile=None, held_box_fn=None, held_arms=()):
    all_names_24 = [j for a in ROBOT_IDS for j in joint_names(a)]
    limits = drawing_limits(teacher.speed_percent)
    envelope_hw = envelope or drawing_envelope(teacher.problem, list(ROBOT_IDS), teacher.speed_percent)
    hw_limits = (limits['joint_rad_s'], limits['acceleration_rad_s2'], JERK_RAD_S3)
    rows = [[st[j] for j in all_names_24] for st in states]
    # Snap exact phase junction within floating point
    if max(abs(np.array(rows[0]) - np.array([prev_state[j] for j in all_names_24]))) > 1e-6:
        raise ValueError(f'{pid}: phase junction discontinuity')
    rows[0] = [prev_state[j] for j in all_names_24]
    if knots is None:
        if len(rows) > 2:
            rows_arr, knots = chord_parameterize(rows, min_step=1e-6, min_points=min(6, len(rows)))
            rows = rows_arr.tolist()
        else:
            knots = np.linspace(0.0, 1.0, len(rows))
    state_rows = [dict(prev_state, **dict(zip(all_names_24, row))) for row in rows]
    moving_arms = [a for a in ROBOT_IDS
                   if any(np.ptp([st[j] for st in state_rows]) > 1e-6 for j in joint_names(a))]
    if (velocity_profile is None and stroke is None and moving_arms
            and hasattr(teacher, 'problem') and hasattr(teacher.problem, 'spheres')):
        velocity_profile = clearance_velocity_profile(
            teacher.problem.spheres, state_rows, moving_arms, limits['joint_rad_s'],
            held_box_fn=held_box_fn, held_arms=held_arms)
    if velocity_profile is not None and len(velocity_profile) != len(rows):
        source = np.linspace(0.0, 1.0, len(velocity_profile))
        velocity_profile = np.interp(knots, source, np.asarray(velocity_profile, dtype=float))
    times, values, _, _ = controller_spline(rows, knots, hw_limits, pid, allow_retime=allow_retime,
                                            velocity_profile=velocity_profile)
    # A fixed joint stays exactly fixed in the dispatched spline, even if
    # interpolation of a short connector gives it numerical derivatives.
    fixed = np.all(np.asarray(rows) == rows[0], axis=0)
    values[:, 0, fixed] = np.asarray(rows[0])[fixed]
    values[:, 1:, fixed] = 0.
    # Ensure TCP & joint envelopes on hardware speed_envelope
    trajs = {}
    for arm in ROBOT_IDS:
        jns = joint_names(arm)
        cols = [all_names_24.index(j) for j in jns]
        arm_pts = [
            dict(time=float(t), positions=val[0, cols].tolist(),
                 velocities=val[1, cols].tolist(), accelerations=val[2, cols].tolist())
            for t, val in zip(times, values)
        ]
        # Verify against speed_envelope (retime factor if TCP slightly > 1/12)
        trajs[arm] = dict(joint_names=jns, points=arm_pts, duration_s=float(times[-1]))

    # Check TCP cap across moving arms via speed_envelope; scale uniformly if > 1.0
    tcp_scale = 1.0
    for arm, tr in trajs.items():
        try:
            envelope_hw.check_trajectory(arm, tr['points'])
        except ValueError:
            # Binary search uniform scale factor for TCP <= limit
            lo_s, hi_s = 1.0, 4.0
            for _ in range(18):
                mid_s = 0.5 * (lo_s + hi_s)
                scaled_pts = [
                    dict(time=round(p['time'] * mid_s * 1e9) / 1e9, positions=p['positions'],
                         velocities=(np.array(p['velocities']) / mid_s).tolist(),
                         accelerations=(np.array(p['accelerations']) / mid_s**2).tolist())
                    for p in tr['points']
                ]
                try:
                    envelope_hw.check_trajectory(arm, scaled_pts)
                    hi_s = mid_s
                except ValueError:
                    lo_s = mid_s
            tcp_scale = max(tcp_scale, hi_s)
    if tcp_scale > 1.0:
        times = np.round(times * tcp_scale * 1e9) / 1e9
        values[:, 1] /= tcp_scale
        values[:, 2] /= tcp_scale**2
        for arm in ROBOT_IDS:
            jns = joint_names(arm)
            cols = [all_names_24.index(j) for j in jns]
            trajs[arm] = dict(
                joint_names=jns, duration_s=float(times[-1]),
                points=[dict(time=float(t), positions=val[0, cols].tolist(),
                             velocities=val[1, cols].tolist(), accelerations=val[2, cols].tolist())
                        for t, val in zip(times, values)]
            )
    for arm in ROBOT_IDS:
        envelope_hw.check_trajectory(arm, trajs[arm]['points'])

    end_state = dict(prev_state, **dict(zip(all_names_24, values[-1, 0, :])))
    samples = interpolated_samples(times, values)
    record = dict(id=pid, duration_s=float(times[-1]), start=prev_state, end=end_state, trajectories=trajs)
    if not audit:
        return record, samples
    record.update(audit_controller_samples(teacher, pid, prev_state, all_names_24, samples, face, stroke))
    return record


def _phase_holders_stationary(source, tol=1e-9):
    """Return True if neither right-side holder moves or carries nonzero derivatives."""
    for arm in HOLDERS:
        names = joint_names(arm)
        ref0 = [source['start'][j] for j in names]
        tr = source['trajectories'].get(arm)
        if tr is None:
            continue
        for point in tr['points']:
            if (any(abs(q - q0) > tol for q, q0 in zip(point['positions'], ref0, strict=True))
                    or any(abs(v) > tol for v in point['velocities'])
                    or any(abs(a) > tol for a in point['accelerations'])):
                return False
    return True


def _spline_derivative_peaks(spline, times):
    """Exact Bernstein upper bounds on velocity, acceleration, and jerk of a quintic BPoly."""
    widths = np.diff(times)
    peaks = {}
    for k in (1, 2, 3):
        poly = PPoly.from_bernstein_basis(spline.derivative(k))
        power = np.arange(len(poly.c) - 1, -1, -1)
        scaled = poly.c * widths[None, :, None] ** power[:, None, None]
        unit = PPoly(scaled, np.arange(len(times), dtype=float))
        peak = float(np.max(np.abs(BPoly.from_power_basis(unit).c)))
        if k == 3:
            quadratic, linear, constant = scaled
            vertex = np.divide(-linear, 2 * quadratic, out=np.zeros_like(linear), where=quadratic != 0)
            vertex = np.clip(vertex, 0.0, 1.0)
            peak = float(np.max(np.abs([
                constant, quadratic + linear + constant,
                (quadratic * vertex + linear) * vertex + constant,
            ])))
        peaks[k] = peak
    return peaks


ARCHIVED_TRANSFER_PHASES = frozenset({'lift', 'set_down', 'worker_to_drawing_start',
    'reverse_worker_to_drawing_start', 'to_drawing_pose', 'join_drawing_standoff'})


def retime_archived_plan(phase, names, prev_state, limits, envelope, *,
                         target_step=0.015, max_knots=200):
    """Re-time an archived non-drawing transfer phase with chord-resampled TOPP."""
    trajectories = {arm: dict(tr) for arm, tr in phase['trajectories'].items()}
    new_trajs, _, retimed = retime_trajectory_group(
        trajectories,
        (float(limits['joint_rad_s']), float(limits['acceleration_rad_s2']), float(JERK_RAD_S3)),
        envelope=envelope, target_step=target_step, max_knots=max_knots,
    )
    if not retimed:
        return phase, None
    for tr in new_trajs.values():
        for point in tr['points']:
            point['time'] = round(float(point['time']) * 1e9) / 1e9
    duration = max(float(tr['points'][-1]['time']) for tr in new_trajs.values())
    for tr in new_trajs.values():
        tr['duration_s'] = duration
    end = dict(prev_state)
    for tr in new_trajs.values():
        end.update(dict(zip(tr['joint_names'], tr['points'][-1]['positions'])))
    result = dict(phase, duration_s=duration, start=dict(prev_state), end=end, trajectories=new_trajs)
    times, values = phase_controller_arrays(result, names)
    return result, interpolated_samples(times, values)


def _retime_controller_phase_uniform(source, names, prev_state, limits, envelope, *,
                                     retime=False, holder_override=False):
    """Preserve or uniformly rescale an existing quintic controller phase without double-easing."""
    pid = source['id']
    parked = joint_names('left_front')
    w_names = joint_names(WORKER)
    check_names = w_names if holder_override else [j for a in (*HOLDERS, WORKER) for j in joint_names(a)]
    if any(abs(source['start'][j] - prev_state[j]) > 1e-9 for j in check_names):
        raise ValueError(f'{pid}: discontinuous reference')

    end_updates = {j: source['end'][j] for j in check_names}
    start = dict(prev_state)
    end = dict(prev_state, **end_updates)
    trajectories = dict(source['trajectories'])
    fixed_arms = ('left_front', *HOLDERS) if holder_override else ('left_front',)
    for arm in fixed_arms:
        old = trajectories.get(arm)
        if old:
            arm_names = joint_names(arm)
            hold_pos = [prev_state[j] for j in arm_names]
            zeros = [0.0] * len(arm_names)
            trajectories[arm] = dict(
                old,
                points=[dict(time=p['time'], positions=list(hold_pos),
                             velocities=list(zeros), accelerations=list(zeros))
                        for p in old['points']],
            )

    phase = dict(source, start=start, end=end, trajectories=trajectories)
    times, values = phase_controller_arrays(phase, names)
    v_lim = float(limits['joint_rad_s'])
    a_lim = float(limits['acceleration_rad_s2'])
    j_lim = float(JERK_RAD_S3)

    if not retime:
        valid = True
        for arm, trajectory in trajectories.items():
            try:
                envelope.check_trajectory(arm, trajectory['points'])
                if max(interpolation_peaks(trajectory, 2)) > a_lim + 1e-8:
                    valid = False
                    break
            except ValueError:
                valid = False
                break
        if valid:
            # A reused (not yet uniformly rescaled) non-drawing transfer may
            # still be unnecessarily slow at the current cell limits.
            if pid in ARCHIVED_TRANSFER_PHASES:
                phase_topp, samples_topp = retime_archived_plan(phase, names, start, limits, envelope)
                if samples_topp is not None:
                    return phase_topp, samples_topp
            return phase, interpolated_samples(times, values)

    if pid in ARCHIVED_TRANSFER_PHASES:
        phase_topp, samples_topp = retime_archived_plan(phase, names, start, limits, envelope)
        if samples_topp is not None:
            return phase_topp, samples_topp

    spline = BPoly.from_derivatives(times, values)
    peaks = _spline_derivative_peaks(spline, times)
    s_candidates = [
        v_lim / max(peaks[1], 1e-12),
        float(np.sqrt(a_lim / max(peaks[2], 1e-12))),
        float((j_lim / max(peaks[3], 1e-12)) ** (1.0 / 3.0)),
    ]
    s_max = max(1e-4, 0.999 * min(s_candidates))
    period = min(0.04, 0.004 / v_lim)

    def _build_scaled(scale):
        new_dur = float(times[-1]) / scale
        n_pts = max(3, int(np.ceil(new_dur / period)) + 1)
        new_times = np.round(np.linspace(0.0, new_dur, n_pts) * 1e9) / 1e9
        t_orig = np.clip(new_times * scale, times[0], times[-1])
        vals = np.stack([spline(t_orig), scale * spline(t_orig, 1), (scale ** 2) * spline(t_orig, 2)], axis=1)
        vals[0, 0] = [start[j] for j in names]
        vals[-1, 0] = [end[j] for j in names]
        vals[0, 1:] = 0.0
        vals[-1, 1:] = 0.0
        scaled_trajs = {}
        for arm in ROBOT_IDS:
            jns = joint_names(arm)
            cols = [names.index(j) for j in jns]
            scaled_trajs[arm] = dict(
                joint_names=jns,
                duration_s=float(new_times[-1]),
                points=[dict(time=float(t), positions=val[0, cols].tolist(),
                             velocities=val[1, cols].tolist(), accelerations=val[2, cols].tolist())
                        for t, val in zip(new_times, vals)],
            )
        return new_times, vals, scaled_trajs

    def _passes(scaled_trajs):
        for arm, tr in scaled_trajs.items():
            try:
                envelope.check_trajectory(arm, tr['points'])
                if max(interpolation_peaks(tr, 2)) > a_lim + 1e-8:
                    return False
                if max(interpolation_peaks(tr, 3)) > j_lim + 1e-6:
                    return False
            except ValueError:
                return False
        return True

    new_times, new_values, scaled_trajs = _build_scaled(s_max)
    if not _passes(scaled_trajs):
        lo_s, hi_s = min(0.05, 0.25 * s_max), s_max
        while lo_s > 1e-4:
            _, _, check_lo = _build_scaled(lo_s)
            if _passes(check_lo):
                break
            hi_s = lo_s
            lo_s *= 0.5
        best = lo_s
        for _ in range(18):
            mid = 0.5 * (lo_s + hi_s)
            _, _, check_mid = _build_scaled(mid)
            if _passes(check_mid):
                best = mid
                lo_s = mid
            else:
                hi_s = mid
        new_times, new_values, scaled_trajs = _build_scaled(best)
    for arm, tr in scaled_trajs.items():
        envelope.check_trajectory(arm, tr['points'])
        if max(interpolation_peaks(tr, 2)) > a_lim + 1e-8:
            raise ValueError(f'{pid}: retimed acceleration exceeds {a_lim} rad/s²')

    retimed_phase = dict(
        id=pid, duration_s=float(new_times[-1]), start=start, end=end, trajectories=scaled_trajs,
    )
    return retimed_phase, interpolated_samples(new_times, new_values)


def _arc_length_resample(times, values, *, target_step=0.015, max_knots=200):
    """Resample a timed BPoly trajectory uniformly by smooth joint arc length."""
    spline = BPoly.from_derivatives(times, values)
    n_dense = max(len(times) * 4, 1600)
    t_dense = np.linspace(times[0], times[-1], n_dense)
    speed = np.linalg.norm(spline.derivative(1)(t_dense), axis=1)
    dt = np.diff(t_dense)
    ds = 0.5 * (speed[:-1] + speed[1:]) * dt
    s = np.concatenate([[0.0], np.cumsum(ds)])
    total_s = float(s[-1])
    if total_s < 1e-12:
        return values[[0, -1], 0, :], np.array([0.0, 1.0])
    n_pts = max(12, min(max_knots, int(np.ceil(total_s / target_step)) + 1))
    keep = np.concatenate([[True], ds > 1e-14])
    t_grid = PchipInterpolator(s[keep], t_dense[keep])(np.linspace(0.0, total_s, n_pts))
    t_grid[0], t_grid[-1] = times[0], times[-1]
    q_grid = spline(t_grid)
    q_grid[0] = values[0, 0, :]
    q_grid[-1] = values[-1, 0, :]
    return q_grid, np.linspace(0.0, 1.0, len(q_grid))


_AUDIT_WORKER_CTX = {}

def _init_audit_worker(worker_cfg):
    """Initialize per-process MoveIt/SphereModel/Chain context once per worker."""
    tmp = TemporaryDirectory(prefix='drawing-audit-')
    atexit.register(tmp.cleanup)
    tmp_path = Path(tmp.name)

    env_urdf = Path(worker_cfg['env_urdf_path']).read_text()
    orig_env_urdf = Path(worker_cfg['orig_env_urdf_path']).read_text()
    held_urdf = Path(worker_cfg['held_urdf_path']).read_text()
    srdf_pairs = [
        (pair.get('link1'), pair.get('link2'))
        for pair in ET.parse(worker_cfg['base_srdf_path']).findall('disable_collisions')
    ]

    col_env = CollisionModel(env_urdf, tmp_path / 'env-moveit')
    for l1, l2 in srdf_pairs:
        col_env.scene.allowed_collision_matrix.set_entry(l1, l2, True)

    held_model = CollisionModel(held_urdf, tmp_path / 'held-model')
    held_model.bounds.update({'air_demo_' + axis + '_joint': (-10.0, 10.0) for axis in ('x', 'y', 'z')})
    for l1, l2 in srdf_pairs:
        held_model.scene.allowed_collision_matrix.set_entry(l1, l2, True)
    for arm in HOLDERS:
        for side in ('left', 'right'):
            held_model.scene.allowed_collision_matrix.set_entry(
                'air_demo_carton', f'{arm}_robotiq_85_{side}_finger_tip_link', True)
    for side in ('left', 'right'):
        held_model.scene.allowed_collision_matrix.set_entry(
            'pen_task_adapter', f'{WORKER}_robotiq_85_{side}_finger_tip_link', True)
    held_model.scene.allowed_collision_matrix.set_entry('pen_task_adapter', 'pen_task_shaft', True)
    held_model.scene.allowed_collision_matrix.set_entry('pen_task_adapter', f'{WORKER}_tool0', True)

    spheres = SphereModel(env_urdf, worker_cfg['names_map'], worker_cfg['sphere_spacing_m'])
    chains = {a: Chain(orig_env_urdf, 'world', a + '_tool0') for a in ROBOT_IDS}

    from types import SimpleNamespace
    w_problem = SimpleNamespace(
        collision=col_env,
        spheres=spheres,
        chains=chains,
        names=worker_cfg['names_map'],
    )
    w_teacher = Measured1to1Teacher(
        w_problem,
        held_model,
        worker_cfg['dimensions'],
        np.zeros((0, 3, 3), dtype=float),
        worker_cfg['initial'],
        {},
        worker_cfg['tcp_offsets'],
        worker_cfg['offsets'],
        [],
        worker_cfg['nominal_jaws'],
        held_above_table=worker_cfg['held_above_table'],
    )
    _AUDIT_WORKER_CTX['tmp'] = tmp
    _AUDIT_WORKER_CTX['teacher'] = w_teacher


def _audit_phase_result(teacher, task, keep_failures):
    pid, start, names, samples, face, stroke = task
    try:
        return pid, audit_controller_samples(teacher, pid, start, names, samples, face, stroke)
    except ValueError as error:
        if keep_failures:
            return pid, error
        raise


def _audit_phase_worker(task, keep_failures=False):
    return _audit_phase_result(_AUDIT_WORKER_CTX['teacher'], task, keep_failures)


def _audit_phase_records(teacher, records_with_tasks, *, workers=None, failures=None):
    """Audit all prepared phase records inline or across a MoveIt/FCL worker pool."""
    if not records_with_tasks:
        return
    by_id = {task[0]: record for record, task in records_with_tasks}
    keep_failures = failures is not None

    def apply_result(pid, result):
        if isinstance(result, ValueError):
            failures[pid] = result
        else:
            by_id[pid].update(result)

    worker_cfg = getattr(teacher, 'audit_worker_cfg', None)
    if workers is None:
        workers = getattr(teacher, 'audit_workers', 0)
    if workers <= 1 or worker_cfg is None or len(records_with_tasks) <= 1:
        for _, task in records_with_tasks:
            apply_result(*_audit_phase_result(teacher, task, keep_failures))
        return

    # Longest processing time first (LPT): start largest sample phases first across cores.
    ordered_tasks = sorted((task for _, task in records_with_tasks), key=lambda t: len(t[3]), reverse=True)
    ctx = multiprocessing.get_context('spawn')
    max_workers = min(workers, len(ordered_tasks))
    with ProcessPoolExecutor(max_workers=max_workers, mp_context=ctx,
                             initializer=_init_audit_worker, initargs=(worker_cfg,)) as pool:
        for pid, result in pool.map(_audit_phase_worker, ordered_tasks, itertools.repeat(keep_failures)):
            apply_result(pid, result)


def phase_controller_arrays(phase, names):
    """Unpack synchronized controller points without retiming or changing derivatives."""
    time_grid = None
    values = {}
    for arm, trajectory in phase['trajectories'].items():
        points = trajectory['points']
        times = [p['time'] for p in points]
        if (trajectory['joint_names'] != joint_names(arm) or len(times) < 2
                or times[0] != 0 or times[-1] != phase['duration_s']
                or (time_grid is not None and times != time_grid)):
            raise ValueError(f"{phase['id']}: incompatible reference controller grid")
        time_grid = times
        data = np.asarray([[p[key] for key in ('positions', 'velocities', 'accelerations')]
                           for p in points])
        if (data.shape != (len(times), 3, 6) or not np.isfinite(data).all()
                or not np.allclose(data[[0, -1], 1:, :], 0, atol=1e-12, rtol=0)):
            raise ValueError(f"{phase['id']}: reference boundaries must be at rest")
        values.update(zip(trajectory['joint_names'], data.transpose(2, 0, 1), strict=True))
    if time_grid is None or not np.isfinite(time_grid).all() or np.any(np.diff(time_grid) <= 0):
        raise ValueError(f"{phase['id']}: invalid reference controller times")
    return np.asarray(time_grid), np.stack(
        [values[j] if j in values else np.tile([phase['start'][j], 0., 0.], (len(time_grid), 1))
         for j in names], axis=2)


def drawing_mark(pid, dimensions):
    if pid.startswith('draw_z_min_edge_'):
        points = json.loads((REPO / 'docs/examples/nikolaus_surface_path.json').read_bytes())
        uv = points['surfaces']['z_min']['points_uv_m']
        edge = int(pid.rsplit('_', 1)[1])
        return 'z_min', [np.array([point[0], -point[1], -dimensions[2] / 2.]) for point in uv[edge - 1:edge + 1]]
    face = {'draw_y_max': 'y_max', 'draw_bottom_circle': 'z_min', 'draw_y_min': 'y_min'}.get(pid)
    return face, None


def checked_reference(reference, teacher, *, allow_workpiece_transfer=False):
    hw = reference / 'hardware_0p1'
    path = hw / 'proof.json'
    proof = json.loads(path.read_bytes())
    if (proof['success'] is not True or proof['executable'] is not False
            or proof['robot_commands_sent'] is not False or proof['model_signature'] != teacher.problem.signature
            or proof['worker_arm'] != WORKER or proof['pen_length_m'] != PEN_LENGTH_M
            or (not allow_workpiece_transfer
                and not np.array_equal(proof['measured_carton']['dimensions_nominal_m'], teacher.dimensions))):
        raise ValueError('Reference has incompatible model, tool or carton dimensions')
    ids = [row['id'] for row in proof['phases']]
    first = ids.index('approach_y_max')
    stop = ids.index('return_box') + 1
    suffix = ids[first:stop]
    expected_marks = {'draw_y_max', 'draw_bottom_circle', 'draw_y_min',
                      *(f'draw_z_min_edge_{i}' for i in range(1, 9))}
    if len(suffix) != 26 or set(pid for pid in suffix if pid.startswith('draw_')) != expected_marks:
        raise ValueError('Reference is missing part of the three-face sequence')
    phases = []
    for pid in suffix:
        phase_file = hw / f'{pid}.json'
        digest = sha256_file(phase_file)
        if digest != proof['controller_files'][pid]:
            raise ValueError(f'{pid}: reference controller file changed')
        phase = json.loads(phase_file.read_bytes())
        if phase['id'] != pid:
            raise ValueError(f'{pid}: wrong reference phase')
        phases.append((phase, digest))
    return path, phases


def _adapt_holder_moving_phase(source, pid, prev, face, stroke, names, teacher, problem, grasp_inverse, envelope):
    """Retarget a holder-moving reference phase via arc-length resampling (no double-easing)."""
    w_names = joint_names(WORKER)
    times, values = phase_controller_arrays(source, names)
    last_error = None
    for max_knots in (200, 400):
        q_grid, knots = _arc_length_resample(times, values, target_step=0.015, max_knots=max_knots)
        states = [prev]
        try:
            for q in q_grid[1:]:
                ref_state = dict(zip(names, q))
                ref_pose = problem.chains[HOLDERS[0]].forward(ref_state) @ grasp_inverse
                moved = teacher.solve(ref_pose, states[-1])
                moved.update({j: ref_state[j] for j in w_names})
                states.append(moved)
            return qualify_controller_phase(
                teacher, pid, states, prev, face, stroke, knots=knots, envelope=envelope, audit=False,
            )
        except ValueError as error:
            last_error = error
    raise last_error


def try_drawing_reference(reference, teacher, model, *, adapt_grip=False, repeat_start=None):
    problem, start, pose = teacher.problem, teacher.start, teacher.initial
    names = model.names
    ref_hw = reference / 'hardware_0p1'
    ref_proof_path = ref_hw / 'proof.json'
    reference_proof = json.loads(ref_proof_path.read_bytes())
    if (reference_proof['success'] is not True or reference_proof['executable'] is not False
            or reference_proof['robot_commands_sent'] is not False
            or reference_proof['model_signature'] != problem.signature
            or reference_proof['worker_arm'] != WORKER
            or reference_proof['pen_length_m'] != PEN_LENGTH_M
            or not np.array_equal(reference_proof['measured_carton']['dimensions_nominal_m'], teacher.dimensions)):
        raise ValueError('Reference has incompatible model, tool or carton dimensions')

    limits = drawing_limits(teacher.speed_percent)
    retime = reference_proof.get('speed_percent', START_PERCENT) != teacher.speed_percent
    envelope = drawing_envelope(problem, list(ROBOT_IDS), teacher.speed_percent)

    inv_offset = np.linalg.inv(teacher.offsets[HOLDERS[0]])
    grasp_inverse = inv_offset
    if not adapt_grip:
        # Reject mismatched right-arm grip on phase 0 before hashing all 26 reference files.
        first_phase = json.loads((ref_hw / 'approach_y_max.json').read_bytes())
        entry_check = dict(start)
        for arm in (*HOLDERS, WORKER):
            entry_check.update({j: first_phase['start'][j] for j in joint_names(arm)})
        target_check = problem.chains[HOLDERS[0]].forward(entry_check) @ grasp_inverse
        actual = problem.chains[HOLDERS[1]].forward(entry_check)
        desired = target_check @ teacher.offsets[HOLDERS[1]]
        if (np.linalg.norm(actual[:3, 3] - desired[:3, 3]) > FIXED_GRIP_TRANSLATION_M
                or Rotation.from_matrix(actual[:3, :3] @ desired[:3, :3].T).magnitude()
                > FIXED_GRIP_ROTATION_RAD):
            raise ValueError('The recorded right-arm grip cannot join this reference within closure tolerance')

    path, phases = checked_reference(reference, teacher)
    entry = dict(start)
    for arm in (*HOLDERS, WORKER):
        entry.update({j: phases[0][0]['start'][j] for j in joint_names(arm)})
    if adapt_grip:
        offsets = reference_proof.get('grasp_offsets')
        if offsets is None:
            recipe = json.loads((reference / 'gazebo_1p0/drawing_recipe.json').read_bytes())
            from uwa_cell_tasks.core import verify

            verify(recipe)
            offsets = recipe['drawing']['grasp_offsets']
        grasp_inverse = np.linalg.inv(np.asarray(offsets[HOLDERS[0]]))
    target = problem.chains[HOLDERS[0]].forward(entry) @ grasp_inverse
    if not adapt_grip:
        mark = next(phase for phase, _ in phases if phase['id'] == 'draw_y_max')
        left_front = joint_names('left_front')
        audit_controller_samples(teacher, mark['id'], entry, names,
                                 [[entry[j] if j in left_front else mark['start'][j] for j in names]], 'y_max')

    if repeat_start == 'reference_entry':
        if any(entry[j] != start[j] for j in names):
            raise ValueError('The repeated drawing no longer starts at the checked entry.')
        records, audit_jobs = [], []
    else:
        holder_states, _ = _plan_bound_lift(
            teacher, pose, start, target=target, raise_first=(repeat_start != 'measured'),
        )
        at_work = dict(holder_states[-1])
        if not adapt_grip:
            if max(abs(at_work[j] - entry[j]) for j in teacher.names) > START_TOLERANCE:
                raise ValueError('The connector arrives on a different joint branch')
            at_work.update({j: entry[j] for j in teacher.names})
            holder_states[-1] = at_work
        model.pose = target
        w_names = joint_names(WORKER)
        records, audit_jobs = [], []
        if any(at_work[j] != start[j] for j in teacher.names):
            rec, samples = qualify_controller_phase(
                teacher, 'to_drawing_pose', holder_states, start, envelope=envelope, audit=False,
            )
            records.append(rec)
            audit_jobs.append((rec, ('to_drawing_pose', start, names, samples, None, None)))
        if any(at_work[j] != entry[j] for j in w_names):
            worker_q = _plan_worker_route(model, problem, target, at_work,
                                         np.array([at_work[j] for j in w_names]),
                                         np.array([entry[j] for j in w_names]))
            worker_states = [dict(at_work, **dict(zip(w_names, row))) for row in worker_q]
            rec, samples = qualify_controller_phase(
                teacher, 'join_drawing_standoff', worker_states, at_work, envelope=envelope, audit=False,
            )
            records.append(rec)
            audit_jobs.append((rec, ('join_drawing_standoff', at_work, names, samples, None, None)))

    parked = joint_names('left_front')
    for source, digest in phases:
        pid = source['id']
        print(f'Checking saved drawing phase: {pid}', flush=True)
        old = source['trajectories'].get('left_front')
        if old and any(any(abs(q - source['start'][j]) > 1e-10 for j, q in zip(parked, p['positions']))
                       or any(abs(x) > 1e-10 for x in p['velocities'] + p['accelerations'])
                       for p in old['points']):
            raise ValueError('The reference requires motion of the parked left-front arm')
        face, stroke = drawing_mark(pid, teacher.dimensions)
        prev = records[-1]['end'] if records else start
        if adapt_grip:
            if _phase_holders_stationary(source):
                phase, samples = _retime_controller_phase_uniform(
                    source, names, prev, limits, envelope, retime=retime, holder_override=True,
                )
            else:
                phase, samples = _adapt_holder_moving_phase(
                    source, pid, prev, face, stroke, names, teacher, problem, grasp_inverse, envelope,
                )
        else:
            phase, samples = _retime_controller_phase_uniform(
                source, names, prev, limits, envelope, retime=retime, holder_override=False,
            )
        rec = dict(phase, reference_sha256=digest)
        records.append(rec)
        audit_jobs.append((rec, (pid, phase['start'], names, samples, face, stroke)))

    _audit_phase_records(teacher, audit_jobs)
    kind = 'adapted' if adapt_grip else 'retimed' if retime else 'reused'
    return records, dict(kind=kind, join=phases[0][0]['id'],
                         reference=str(reference), reference_proof_sha256=sha256_file(path),
                         reused_phases=len(phases) if kind == 'reused' else 0)


def continuation_proof(out, records, proof):
    hw_dir = out / 'hardware_0p1'
    report = []
    hashes = {}
    for record in records:
        path = hw_dir / (record['id'] + '.json')
        write_json(path, record)
        hashes[record['id']] = sha256_file(path)
        report.append({key: value for key, value in record.items() if key not in ('start', 'end', 'trajectories')})
    proof.update(phases=report, controller_files=hashes,
                 total_duration_s=sum(row['duration_s'] for row in records),
                 minimum_neighbor_gap_m=min(row['minimum_neighbor_gap_m'] for row in records),
                 max_fixed_grip_error_m=max(row['fixed_grip_error_m'] for row in records),
                 max_fixed_grip_error_rad=max(row['fixed_grip_error_rad'] for row in records),
                 max_pen_tip_error_m=max(row['virtual_task_error_m'] for row in records))
    write_json(hw_dir / 'proof.json', proof)


def write_continuation_viewer(out, teacher, proof, model, *, records=None):
    frames = []
    elapsed = 0.
    inverse_offset = np.linalg.inv(teacher.offsets[HOLDERS[0]])
    phases_iter = records if records is not None else (
        json.loads((out / 'hardware_0p1' / f"{summary['id']}.json").read_bytes()) for summary in proof['phases']
    )
    for phase in phases_iter:
        pid = phase['id']
        times, values = phase_controller_arrays(phase, model.names)
        spline = BPoly.from_derivatives(times, values)
        face, _ = drawing_mark(pid, teacher.dimensions)
        for t in np.linspace(0., times[-1], max(2, min(75, int(times[-1] * 5) + 1))):
            state = dict(phase['start'], **dict(zip(model.names, spline(t))))
            pose = teacher.problem.chains[HOLDERS[0]].forward(state) @ inverse_offset
            tip = model.actual_tip(state)
            frames.append(dict(
                time_s=float(elapsed + t), phase=pid, drawing=face is not None, face=face,
                pose=pose.tolist(), tip=tip[:3, 3].tolist(),
                marker_base=(tip[:3, 3] - .12 * tip[:3, 2]).tolist(),
                world={arm: pts.round(5).tolist() for arm, pts in teacher.problem.spheres.planning_world(state)[0].items()},
            ))
        elapsed += times[-1]
    model.write_viewer(
        out / 'viewer.html', frames=frames, duration_s=elapsed,
        summary=dict(status='MODEL_SEQUENCE_COMPLETE', processing_wall_s=proof['wall_s'],
                     phases=[dict(kind='phase_start', phase=p['id'], model_time_s=0.) for p in proof['phases']],
                     detected_events=dict(agent_intervention=None), feedback=[]),
        program=dict(surfaces=['y_max', 'z_min', 'y_min'], scope='Turn and draw the currently held carton'),
        policy='Join at the drawing standoff; draw three faces; return to the upright working pose and hold.',
    )


def plan_and_qualify(args, *, workpiece=None, model_hold=None, retarget_reference=None):
    if (workpiece is None) != (model_hold is None):
        raise ValueError('An offline workpiece and its modeled lift are required together')
    if workpiece is not None:
        from carton_workpiece_drawing import minimum_pattern_edge

        pattern_edge = minimum_pattern_edge(workpiece)
    begun = time.monotonic()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)

    cfg_path = REPO / 'uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml'
    import yaml
    task_cfg = yaml.safe_load(cfg_path.read_text())
    hw_cfg = config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml')
    layout = load_layout()

    # Build lightweight base metadata (skip redundant un-augmented MoveIt/SphereModel build)
    problem = lightweight_hardware_problem(out / 'model', hw_cfg, REPO / 'config/hardware_inventory.yaml')
    hw_signature = problem.signature
    if getattr(args, 'keep_holding', False) and getattr(args, 'snapshot_file', None):
        from return_home_model import model_identity

        snapshot = json.loads(args.snapshot_file.read_bytes())
        if snapshot.get('model_identity') != model_identity(problem):
            raise ValueError('The N100 and ROSmini collision models differ.')
    obstacles = right_table_mount_obstacles(problem.original_description)
    env_urdf = append_obstacle_boxes(problem.description, obstacles, inertial=False)
    orig_env_urdf = append_obstacle_boxes(problem.original_description, obstacles, inertial=False)

    problem.description = env_urdf
    problem.original_description = orig_env_urdf
    problem.spheres = SphereModel(env_urdf, problem.names, problem.cfg['sphere_spacing_m'])
    problem.chains = {a: Chain(orig_env_urdf, 'world', a + '_tool0') for a in ROBOT_IDS}

    col = CollisionModel(env_urdf, out / 'model/env-moveit')
    for pair in ET.parse(problem.directory / 'moveit/robot.srdf').findall('disable_collisions'):
        col.scene.allowed_collision_matrix.set_entry(pair.get('link1'), pair.get('link2'), True)
    problem.collision = col
    orig_env_urdf_path = out / 'model/env-moveit/orig_robot.urdf'
    orig_env_urdf_path.write_text(orig_env_urdf)

    if workpiece is None:
        # Preserve the stock measured avocado model used in the deployed planner.
        dims_path = REPO / 'uwa_cell_description/assets/carton_avocado_v1/physical_dimensions.json'
        asset_dir = dims_path.parent
        manifest = json.loads((asset_dir / 'asset.json').read_text())
        measurement = json.loads(dims_path.read_bytes())
        length = float(measurement['length_m'])
        width_nom = float(sum(measurement['width_range_m']) / 2.0)
        height_max = float(max(measurement['rim_height_range_m']))
        dims_nom = np.array([length, width_nom, height_max], float)
        outer = [length, float(max(measurement['width_range_m'])), height_max]
        origin_offset = (0.0, (width_nom - outer[1]) / 2.0, 0.0)
        shapes = carton_shapes(dict(mesh_file=asset_dir / manifest['visual_mesh'], manifest=manifest),
                               out / 'carton-shapes', float(task_cfg['wall_thickness_m']),
                               dimensions_m=outer, origin_offset_m=origin_offset)
    else:
        dims_nom = np.asarray(workpiece.dimensions_m, dtype=float)
        outer = list(workpiece.collision_dimensions_m)
        shapes = workpiece.shapes(out / 'carton-shapes')

    # Extract triangles from scaled collision shapes for viewer
    triangles = np.vstack([
        np.array(s['vertices'])[np.array(s['triangles'])] for s in shapes
    ])

    held_model = build_held_fcl_model(problem, shapes, obstacles, out / 'held-fcl', physical=True)

    center_offset = np.eye(4)
    center_offset[:3, 3] = dims_nom / 2.0
    tcp_offsets = {a: np.eye(4) for a in HOLDERS}

    bound = None
    repeat_from = getattr(args, 'repeat_from', None)
    if repeat_from is not None and not (getattr(args, 'keep_holding', False) and args.bind_held_run):
        raise ValueError('A repeat requires the original lift and a held-carton continuation.')
    if model_hold is not None:
        from carton_workpiece_drawing import bound_model_start

        start_table_q, nominal_jaws, T_table_center, offsets_table = bound_model_start(workpiece, model_hold, problem)
        bound = dict(metadata=dict(kind='offline_grasp_lift', workpiece=workpiece.to_record(), grip=model_hold['grip']))
    elif getattr(args, 'bind_held_run', None):
        bound = load_bound_held_run(
            args.bind_held_run, problem, snapshot_file=getattr(args, 'snapshot_file', None),
            repeat_from=repeat_from, dimensions=dims_nom, allow_repeat_replan=True,
        )
        start_table_q = dict(bound['start_q'])
        nominal_jaws = dict(bound['nominal_jaws'])
        T_table_center = bound['T_world_held_corner'] @ center_offset
    else:
        # Carton pose on tilted right_table_top
        anchor = task_cfg['object_anchor']
        T_world_table_carton = anchor_pose(layout, anchor['frame']) @ np.asarray(anchor['T_anchor_object'], float)

        start_table_q, nominal_jaws = setup_table_grasp(
            problem, held_model, layout, task_cfg, shapes, T_world_table_carton, dims_nom
        )
        T_table_center = T_world_table_carton @ center_offset

    if model_hold is None:
        offsets_table = (bound['grasp_offsets'] if repeat_from else
                         {a: np.linalg.inv(T_table_center) @ problem.chains[a].forward(start_table_q) for a in HOLDERS})

    env_boxes = []
    frames0 = problem.spheres.geometry.fk.frames(start_table_q)
    for body in problem.spheres.environment:
        lo = body.visual_vertices.min(axis=0)
        hi = body.visual_vertices.max(axis=0)
        T = (frames0[body.link] @ body.fixed).copy()
        T[:3, 3] += T[:3, :3] @ ((lo + hi) / 2.0)
        env_boxes.append((body.link, T, (hi - lo) / 2.0))

    teacher = Measured1to1Teacher(
        problem, held_model, dims_nom, triangles,
        T_table_center, start_table_q, tcp_offsets, offsets_table, env_boxes, nominal_jaws,
        held_above_table=(bound is not None),
    )
    default_workers = min(8, max(1, (os.cpu_count() or 1) // 2))
    audit_workers = getattr(args, 'audit_workers', None)
    teacher.audit_workers = default_workers if audit_workers is None else int(audit_workers)
    teacher.audit_worker_cfg = dict(
        env_urdf_path=str(out / 'model/env-moveit/robot.urdf'),
        orig_env_urdf_path=str(orig_env_urdf_path),
        held_urdf_path=str(out / 'held-fcl/held-model/robot.urdf'),
        base_srdf_path=str(problem.directory / 'moveit/robot.srdf'),
        sphere_spacing_m=float(problem.cfg['sphere_spacing_m']),
        names_map={k: list(v) for k, v in problem.names.items()},
        dimensions=dims_nom.copy(),
        initial=T_table_center.copy(),
        tcp_offsets={a: v.copy() for a, v in tcp_offsets.items()},
        offsets={a: v.copy() for a, v in offsets_table.items()},
        nominal_jaws=dict(nominal_jaws),
        held_above_table=(bound is not None),
    )

    keep_holding = getattr(args, 'keep_holding', False)
    speed_percent = getattr(args, 'speed_percent', START_PERCENT)
    if speed_percent != START_PERCENT and not keep_holding:
        raise ValueError('A custom drawing speed requires a held-carton continuation.')
    limits = drawing_limits(speed_percent)
    teacher.speed_percent = speed_percent
    if keep_holding and bound is None:
        raise ValueError('The drawing continuation needs a recorded held carton')
    if keep_holding:
        lift_states, lift_poses = [start_table_q], [T_table_center]
    elif bound is not None:
        lift_states, lift_poses = _plan_bound_lift(teacher, T_table_center, start_table_q)
    else:
        # Plan C1-smooth lift from table -> working pose (pure vertical first >= 56 mm, then smoothstep XY shift)
        lift_states, lift_poses = [dict(start_table_q)], [T_table_center.copy()]
        n_lift = 100
        u_pure_up = 0.35
        for i in range(1, n_lift + 1):
            u = i / n_lift
            p_cur = T_table_center.copy()
            p_cur[2, 3] += float(CARTON_WORK_SHIFT_M[2]) * u
            if u > u_pure_up:
                s = (u - u_pure_up) / (1.0 - u_pure_up)
                blend = s * s * (3.0 - 2.0 * s)
                p_cur[0, 3] += float(CARTON_WORK_SHIFT_M[0]) * blend
                p_cur[1, 3] += float(CARTON_WORK_SHIFT_M[1]) * blend
            s_cur = teacher.solve(p_cur, lift_states[-1])
            if not teacher.full_check(p_cur, s_cur):
                raise ValueError(f'Lift at step {i} collides')
            gaps = [d['clearance_m'] for d in teacher.distances(p_cur, s_cur)]
            if min(gaps) < MIN_NEIGHBOR_GAP_M:
                raise ValueError(f'Lift at step {i} neighbor gap {min(gaps):.4f} < {MIN_NEIGHBOR_GAP_M}')
            lift_states.append(s_cur)
            lift_poses.append(p_cur)
    lifted_center = lift_poses[-1].copy()
    lifted_state = dict(lift_states[-1])

    # Set up DrawingModel at lifted pose
    nikolaus_spec = json.loads((REPO / 'docs/examples/nikolaus_surface_path.json').read_text())
    nikolaus_uv = nikolaus_spec['surfaces']['z_min']['points_uv_m']

    model = DrawingModel.__new__(DrawingModel)
    model.worker = WORKER
    model.pen_length = PEN_LENGTH_M
    model.pen_radius = PEN_RADIUS_M
    model.min_arm_gap_m = MIN_NEIGHBOR_GAP_M
    model.holding = teacher
    model.p = problem
    model.pose = lifted_center.copy()
    model.state = dict(lifted_state)
    model.names = [j for a in ROBOT_IDS for j in joint_names(a)]
    model.phases = []
    model.diagnostics = []
    model.drawn = []
    model.min_gap = float('inf')
    model.max_tool_error = 0.0
    model.max_closure_error = 0.0
    model.radius_m = CIRCLE_RADIUS_M
    model.surface_paths = {'z_min': SurfacePolyline(nikolaus_uv)}
    model.replan_return = False
    model.presentation_budget = 40
    model.max_transfer_s = None
    model.presentations = []
    model.prepared_drawing = None
    model.search_path = out / 'presentation-search.json'
    model.elapsed = 0.0
    model.current_phase = 'initial_fixture'
    model.coordinated_outbound = []

    class _DummyEpisode:
        def append(self, *a, **kw): pass
        def summary(self): return {'status': 'MODEL_SEQUENCE_COMPLETE', 'phases': [], 'detected_events': {}, 'feedback': []}
    model.episode = _DummyEpisode()

    rejected_references = []
    if keep_holding and model_hold is not None and retarget_reference is not None:
        from carton_workpiece_drawing import retarget_reference as transfer

        try:
            records, continuation = transfer(workpiece, teacher, model, retarget_reference)
        except (ValueError, KeyError, OSError) as error:
            rejected_references.append(dict(reference=str(retarget_reference), reason=str(error)))
            print(f'Workpiece transfer rejected: {error}', flush=True)
        else:
            proof = dict(schema_version=1, success=True, executable=False, robot_commands_sent=False,
                         phase='FINITE_CONTROLLER_INTERPOLATION_AUDIT_PASSED',
                         model_signature=hw_signature, worker_arm=WORKER, pen_model='pen_grasp_v1',
                         pen_length_m=PEN_LENGTH_M, physical_tool_modes=['dry_run_empty_gripper'],
                         measured_carton=dict(dimensions_nominal_m=dims_nom.tolist(), collision_outer_m=outer),
                         task_obstacles=obstacles, bound_held_run=bound['metadata'],
                         grasp_offsets=model_hold['grip']['grasp_offsets'], speed_percent=speed_percent, limits=limits,
                         geometry_check_step_rad=.0025, wall_s=time.monotonic() - begun, continuation=continuation,
                         checked_samples=sum(p['checked_samples'] for p in records), minimum_pattern_edge_m=pattern_edge)
            continuation_proof(out, records, proof)
            write_continuation_viewer(out, teacher, proof, model, records=records)
            return
    if keep_holding and model_hold is None:
        from carton_drawing_operation_route import choose_drawing_operation_route
        from published_motion import DRAWING_PROOF_SHA256, preferred_drawing_reference

        reference_only = getattr(args, 'reference_only', False)
        operation_seed = getattr(args, 'operation_seed_reference', None)
        references = getattr(args, 'reuse_from', ())
        published = preferred_drawing_reference()
        preferred = published[0] if published else None
        incumbent = repeat_from / 'drawing' if repeat_from else None
        repeat_start = bound['metadata'].get('repeat_start')
        repeats_published = False
        if incumbent:
            original = json.loads((incumbent / 'hardware_0p1/proof.json').read_bytes())
            origin = original.get('continuation', {})
            repeats_published = (published is not None and origin.get('kind') in ('reused', 'retimed')
                                 and origin.get('published_reference_sha256') == DRAWING_PROOF_SHA256)
            can_improve = published is not None and (
                original.get('speed_percent') != published[1]['speed_percent']
                or published[1]['total_duration_s'] < original['total_duration_s']
            )
            candidates = [(False, preferred), (False, incumbent)] if can_improve else [(False, incumbent)]
            if repeat_start == 'measured':
                candidates.extend((True, reference) for _, reference in tuple(candidates))
        else:
            candidates = itertools.product((False, True), references)
        for adapt_grip, reference in candidates:
            method = 'geometry with the current grip' if adapt_grip else 'unchanged controller paths'
            print(f'Checking {method} in {reference}', flush=True)
            try:
                records, continuation = try_drawing_reference(
                    reference, teacher, model, adapt_grip=adapt_grip, repeat_start=repeat_start,
                )
                if repeat_start == 'reference_entry' and reference == preferred and any(
                        abs(records[-1]['end'][joint] - teacher.start[joint]) > 1e-8 for joint in model.names):
                    raise ValueError('The preferred route does not return to the checked entry.')
            except (ValueError, KeyError, OSError) as error:
                if repeat_start == 'reference_entry' and reference == incumbent:
                    raise ValueError(f'The held endpoint could not be requalified: {error}') from error
                rejected_references.append(dict(reference=str(reference), reason=str(error)))
                print(f'Reference rejected: {error}', flush=True)
                continue
            reference_records = records
            reuse_published = not adapt_grip and (reference == preferred or repeats_published)
            records, operation = choose_drawing_operation_route(
                teacher, records, seed_reference=operation_seed,
                reference_only=reference_only or reuse_published,
            )
            if reuse_published:
                continuation = dict(continuation, published_reference_sha256=DRAWING_PROOF_SHA256)
            if operation['selection'] == 'qualified_alternative':
                retained = sum(old is new and 'reference_sha256' in old
                               for old, new in zip(reference_records, records, strict=True))
                continuation = dict(continuation, reference_kind=continuation['kind'],
                                    kind='optimized', reused_phases=retained)
            proof = dict(schema_version=1, success=True, executable=False, robot_commands_sent=False,
                         phase='FINITE_CONTROLLER_INTERPOLATION_AUDIT_PASSED',
                         model_signature=hw_signature, worker_arm=WORKER, pen_model='pen_grasp_v1',
                         pen_length_m=PEN_LENGTH_M, physical_tool_modes=['dry_run_empty_gripper'],
                         measured_carton=dict(dimensions_nominal_m=dims_nom.tolist(), collision_outer_m=outer),
                         task_obstacles=obstacles, bound_held_run=bound['metadata'],
                         grasp_offsets={a: v.tolist() for a, v in teacher.offsets.items()},
                         speed_percent=speed_percent, limits=limits,
                         geometry_check_step_rad=.0025, wall_s=time.monotonic() - begun,
                         operation_planning=operation,
                         continuation=dict(continuation, rejected_references=rejected_references))
            continuation_proof(out, records, proof)
            write_continuation_viewer(out, teacher, proof, model, records=records)
            return
    if keep_holding:
        print('Planning the full drawing sequence for the current grip', flush=True)
        lift_states, lift_poses = _plan_bound_lift(teacher, T_table_center, start_table_q)
        lifted_center, lifted_state = lift_poses[-1].copy(), dict(lift_states[-1])
        model.pose, model.state = lifted_center.copy(), dict(lifted_state)

    # Solve y_max standoff pose for left_rear from parked state (with 2*pi branch expansion)
    standoff_tip = model.tip_target(model.pose, 'y_max', 0.0, standoff=STANDOFF)
    standoff_tool0 = model.tool0_target(standoff_tip)
    w_names = joint_names(WORKER)
    w_bounds = np.array([problem.collision.bounds[j] for j in w_names], dtype=float)
    park_q = np.array([lifted_state[j] for j in w_names])
    guesses = [park_q] + list(np.random.default_rng(17).uniform(-3.0, 3.0, (40, 6)))
    candidates_q = []
    for guess in guesses:
        try:
            q_raw = solve_near(problem, WORKER, lifted_state, standoff_tool0, guess)
            for q in expand_periodic_branches(q_raw, park_q, w_bounds):
                if not any(np.linalg.norm(q - c) < 1e-4 for c in candidates_q):
                    candidates_q.append(q)
        except ValueError:
            continue
    valid_q = []
    contact_tip = model.tip_target(lifted_center, 'y_max', 0.0, standoff=0.0)
    for q in candidates_q:
        cand_st = dict(lifted_state, **dict(zip(w_names, q)))
        try:
            model.check(lifted_center, cand_st)
            model._check_face_branch(lifted_center, cand_st, 'y_max')
            app = model.line_states(cand_st, standoff_tip, contact_tip, count=17)
            app_q = np.array([[s[j] for j in w_names] for s in app], float)
            app_travel = float(np.sum(np.max(np.abs(np.diff(app_q, axis=0)), axis=1)))
            min_w2 = float(np.min(np.abs(app_q[:, 4])))
            score = (0 if min_w2 >= 0.25 else 1, app_travel + 0.25 * float(np.linalg.norm(q - park_q)))
            valid_q.append((score, q))
        except ValueError as err:
            model.diagnostics.append(dict(stage='worker_to_drawing_start_goal', reason=str(err)))
    valid_q = [q for _, q in sorted(valid_q, key=lambda item: item[0])]
    worker_route_q = None
    standoff_state = None
    for q in valid_q:
        try:
            worker_route_q = _plan_worker_route(model, problem, lifted_center, lifted_state, park_q, q, rng_seed=17)
            standoff_state = dict(lifted_state, **dict(zip(w_names, q)))
            break
        except ValueError as err:
            model.diagnostics.append(dict(stage='worker_to_drawing_start', reason=str(err)))
    if standoff_state is None or worker_route_q is None:
        raise ValueError(
            f'left_rear cannot reach y_max standoff cleanly (IK={len(candidates_q)}, valid={len(valid_q)}, diag={model.diagnostics[:4]})'
        )
    worker_path_states = [
        dict(lifted_state, **dict(zip(joint_names(WORKER), wq))) for wq in worker_route_q
    ]
    worker_path_states[0] = dict(lifted_state)
    worker_path_states[-1] = dict(standoff_state)
    print(f'Planned worker_to_drawing_start via {len(worker_path_states)} states', flush=True)

    model.state = dict(standoff_state)
    model.initial_state = dict(standoff_state)
    model.presentation_base = model.pose.copy()
    model.worker_park_state = dict(standoff_state)

    # 1) y_max circle
    print('Planning y_max circle...', flush=True)
    model.draw_face('y_max')

    # 2) z_min: present -> Haus vom Nikolaus -> bottom circle -> return to z_min standoff
    print('Planning z_min presentation + Haus vom Nikolaus...', flush=True)
    model.present_surface('z_min')
    model.draw_face('z_min')

    print('Planning z_min bottom circle...', flush=True)
    z_pose = model.pose.copy()
    z_nik_standoff = dict(model.state)
    z_frame = model.surface_frame('z_min')
    nik_start_tip = z_pose @ z_frame.tool_pose(nikolaus_uv[0], STANDOFF)
    circle_start_tip = model.tip_target(z_pose, 'z_min', 0.0, standoff=STANDOFF)
    to_circle = model.line_states(z_nik_standoff, nik_start_tip, circle_start_tip, count=33)
    model.phase('to_bottom_circle', to_circle, [z_pose] * len(to_circle), face='z_min')
    model.surface_paths.pop('z_min')
    model.draw_face('z_min')  # generates approach_z_min, draw_z_min, retract_z_min -> rename cleanly
    for p_idx in (-3, -2, -1):
        old_id = model.phases[p_idx]['id']
        model.phases[p_idx]['id'] = old_id.replace('_z_min', '_bottom_circle')
    from_circle = model.line_states(model.state, circle_start_tip, nik_start_tip, count=33)
    # Snap exact end to z_nik_standoff if within solver tol
    if max(abs(from_circle[-1][j] - z_nik_standoff[j]) for j in model.names) < 1e-4:
        from_circle[-1] = dict(z_nik_standoff)
    model.phase('from_bottom_circle', from_circle, [z_pose] * len(from_circle), face='z_min')

    # 3) y_min: present -> circle
    print('Planning y_min presentation + circle...', flush=True)
    model.present_surface('y_min')
    model.draw_face('y_min')

    # 4) Return together back to y_max standoff & lifted upright pose
    print('Planning coordinated return_together...', flush=True)
    model.return_together()

    # Build full phase state lists including connectors
    all_raw_phases = []
    all_raw_phases.append(('lift', lift_states, lift_poses, None, False, None))
    all_raw_phases.append(('worker_to_drawing_start', worker_path_states,
                           [lifted_center] * len(worker_path_states), None, False, None))
    for ph in model.phases:
        pts = [dict(standoff_state, **dict(zip(model.names, s['q']))) for s in ph['samples']]
        poses = [np.asarray(s['pose']) for s in ph['samples']]
        # Preserve exact segment waypoint density for spline retiming
        seg_q = ph['segment']['positions']
        seg_states = [dict(standoff_state, **dict(zip(model.names, q))) for q in seg_q]
        seg_poses = [
            problem.chains[HOLDERS[0]].forward(st) @ np.linalg.inv(teacher.offsets[HOLDERS[0]])
            for st in seg_states
        ]
        stroke = None
        if 'stroke' in ph:
            stroke = (np.asarray(ph['stroke']['start_local_m']), np.asarray(ph['stroke']['end_local_m']))
        all_raw_phases.append((ph['id'], seg_states, seg_poses, ph['face'], ph['drawing'], stroke))
    if not keep_holding:
        all_raw_phases.append(('reverse_worker_to_drawing_start', list(reversed(worker_path_states)),
                           [lifted_center] * len(worker_path_states), None, False, None))
        all_raw_phases.append(('set_down', list(reversed(lift_states)), list(reversed(lift_poses)), None, False, None))

    # --- Export A: Hardware qualification ---
    hw_dir = out / 'hardware_0p1'
    hw_dir.mkdir(parents=True, exist_ok=True)
    hw_phases_report = []
    hw_controller_files = {}
    hw_total_s = 0.0
    prev_state = dict(start_table_q)
    envelope_hw = drawing_envelope(problem, list(ROBOT_IDS), teacher.speed_percent)
    all_names_24 = [j for a in ROBOT_IDS for j in joint_names(a)]
    hw_records = []
    replan_audit_jobs = []

    for pid, states, poses, face, is_draw, stroke in all_raw_phases:
        print(f"Qualifying phase {pid} at up to {limits['joint_rad_s']:.4g} rad/s", flush=True)
        rec, samples = qualify_controller_phase(
            teacher, pid, states, prev_state, face if is_draw else None, stroke,
            envelope=envelope_hw, audit=False,
        )
        hw_records.append(rec)
        replan_audit_jobs.append((rec, (pid, prev_state, all_names_24, samples, face if is_draw else None, stroke)))
        prev_state = rec["end"]

    _audit_phase_records(teacher, replan_audit_jobs)
    operation = None
    if keep_holding and model_hold is None:
        hw_records, operation = choose_drawing_operation_route(
            teacher, hw_records, reference_only=reference_only, seed_reference=operation_seed,
        )

    max_closure_m = 0.0
    max_closure_rad = 0.0
    max_pen_err_m = 0.0
    min_nb_gap_m = float('inf')
    for rec in hw_records:
        pid = rec['id']
        max_closure_m = max(max_closure_m, rec['fixed_grip_error_m'])
        max_closure_rad = max(max_closure_rad, rec['fixed_grip_error_rad'])
        max_pen_err_m = max(max_pen_err_m, rec['virtual_task_error_m'])
        min_nb_gap_m = min(min_nb_gap_m, rec['minimum_neighbor_gap_m'])
        pfile = hw_dir / f'{pid}.json'
        write_json(pfile, rec)
        hw_controller_files[pid] = sha256_file(pfile)
        hw_phases_report.append({k: v for k, v in rec.items() if k not in ('trajectories', 'start', 'end')})
        hw_total_s += rec["duration_s"]

    hw_proof = dict(
        schema_version=1,
        success=True,
        executable=False,
        robot_commands_sent=False,
        phase='FINITE_CONTROLLER_INTERPOLATION_AUDIT_PASSED',
        model_signature=hw_signature,
        worker_arm=WORKER,
        pen_model='pen_grasp_v1',
        pen_length_m=PEN_LENGTH_M,
        physical_tool_modes=['dry_run_empty_gripper', 'real_pen_grasp_v1'],
        measured_carton=dict(dimensions_nominal_m=dims_nom.tolist(), collision_outer_m=outer),
        task_obstacles=obstacles,
        speed_percent=speed_percent, limits=limits,
        geometry_check_step_rad=0.0025,
        minimum_neighbor_gap_m=min_nb_gap_m,
        max_fixed_grip_error_m=max_closure_m,
        max_fixed_grip_error_rad=max_closure_rad,
        max_pen_tip_error_m=max_pen_err_m,
        total_duration_s=hw_total_s,
        wall_s=time.monotonic() - begun,
        phases=hw_phases_report,
        controller_files=hw_controller_files,
        bound_held_run=(bound['metadata'] if bound is not None else None),
        grasp_offsets={a: v.tolist() for a, v in teacher.offsets.items()},
        continuation=dict(kind='optimized' if operation and operation['selection'] == 'qualified_alternative' else 'replanned',
                          join='approach_y_max', rejected_references=rejected_references)
        if keep_holding else None,
        required_followup='Explicit Motion Review and current N100 state binding before any real execution',
    )
    if operation is not None:
        hw_proof['operation_planning'] = operation
    if workpiece is not None:
        hw_proof.update(checked_samples=sum(p['checked_samples'] for p in hw_records),
                        minimum_pattern_edge_m=pattern_edge)
    write_json(hw_dir / 'proof.json', hw_proof)

    if keep_holding:
        write_continuation_viewer(out, teacher, hw_proof, model)
        return

    # --- Export B: Gazebo 1:1 drawing_recipe.json (1.0 rad/s, 18-joint active + 24-joint state) ---
    gz_dir = out / 'gazebo_1p0'
    gz_dir.mkdir(parents=True, exist_ok=True)
    active_arms = (*HOLDERS, WORKER)
    active_names_18 = [j for a in active_arms for j in joint_names(a)]
    holder_names_12 = [j for a in HOLDERS for j in joint_names(a)]

    def make_recipe_phase(pid, states, face, is_draw, stroke, use_holders_only=False):
        jns = holder_names_12 if use_holders_only else active_names_18
        pos = [[st[j] for j in jns] for st in states]
        kind = 'CARTESIAN_LINE' if len(pos) > 2 else 'JOINT'
        seg = plan_segment(dict(kind=kind, knots=np.linspace(0.0, 1.0, len(pos)).tolist(),
                                positions=pos, check={}),
                           velocity=float(task_cfg['joint_velocity_rad_s']),
                           acceleration=float(task_cfg['joint_acceleration_rad_s2']),
                           jerk=float(task_cfg['joint_jerk_rad_s3']))
        d = dict(id=pid, joint_names=jns, duration_s=seg['time_law']['duration_s'], segment=seg)
        if face is not None:
            d['face'] = face
        if is_draw:
            d['drawing'] = True
        if stroke is not None:
            d['stroke'] = dict(kind='line', start_local_m=stroke[0].tolist(), end_local_m=stroke[1].tolist())
        return d

    connectors = [
        make_recipe_phase('lift', all_raw_phases[0][1], None, False, None, use_holders_only=True),
        make_recipe_phase('worker_to_drawing_start', all_raw_phases[1][1], None, False, None),
        make_recipe_phase('reverse_worker_to_drawing_start', all_raw_phases[-2][1], None, False, None),
        make_recipe_phase('set_down', all_raw_phases[-1][1], None, False, None, use_holders_only=True),
    ]
    drawing_phases = [
        make_recipe_phase(pid, sts, face, is_draw, stroke)
        for pid, sts, _, face, is_draw, stroke in all_raw_phases[2:-2]
    ]
    recipe = seal(dict(
        connectors=connectors,
        drawing=dict(
            status='MODEL_CHECKED_1TO1',
            executable=False,
            working_arm=WORKER,
            pen_model='pen_grasp_v1',
            pen_length_m=PEN_LENGTH_M,
            pen_radius_m=PEN_RADIUS_M,
            min_arm_gap_m=MIN_NEIGHBOR_GAP_M,
            velocity_rad_s=float(task_cfg['joint_velocity_rad_s']),
            initial_state=standoff_state,
            names=active_names_18,
            grasp_offsets={a: v.tolist() for a, v in teacher.offsets.items()},
            dimensions_m=dims_nom.tolist(),
            phases=drawing_phases,
        ),
    ))
    write_json(gz_dir / 'drawing_recipe.json', recipe)

    # --- Export C: Interactive HTML viewer ---
    viewer_frames = []
    elapsed = 0.0
    for pid, states, poses, face, is_draw, stroke in all_raw_phases:
        stride = max(1, len(states) // 25)
        idxs = sorted(set(range(0, len(states), stride)) | {len(states) - 1})
        phase_dur = next(p['duration_s'] for p in hw_phases_report if p['id'] == pid)
        for k in idxs:
            st = states[k]
            t_local = phase_dur * (k / max(1, len(states) - 1))
            pose_c = poses[k]
            tip = model.actual_tip(st)
            viewer_frames.append(dict(
                time_s=float(elapsed + t_local), phase=pid, drawing=bool(is_draw), face=face,
                pose=pose_c.tolist(), tip=tip[:3, 3].tolist(),
                marker_base=(tip[:3, 3] - 0.12 * tip[:3, 2]).tolist(),
                world={arm: pts.round(5).tolist() for arm, pts in problem.spheres.planning_world(st)[0].items()},
            ))
        elapsed += phase_dur

    model.write_viewer(
        out / 'viewer.html',
        frames=viewer_frames,
        duration_s=elapsed,
        summary=dict(status='MODEL_SEQUENCE_COMPLETE', processing_wall_s=round(time.monotonic() - begun, 2),
                     phases=[dict(kind='phase_start', phase=p['id'], model_time_s=0.0) for p in hw_phases_report],
                     detected_events=dict(agent_intervention=None), feedback=[]),
        program=dict(surfaces=['y_max', 'z_min', 'y_min'],
                     scope='1:1 Sim-to-Real 3-face carton drawing (left_rear UR7e, 283.5mm pen_grasp_v1, 440x345x180mm carton, right_table_mount)'),
        policy='1:1 y_max circle -> z_min Nikolaus + circle -> y_min circle -> return -> set_down',
    )

    print(json.dumps(dict(
        success=True,
        output=str(out),
        model_signature=hw_signature,
        phases=len(hw_phases_report),
        hw_total_duration_s=round(hw_total_s, 3),
        min_neighbor_gap_mm=round(min_nb_gap_m * 1000, 3),
        max_grip_closure_mm=round(max_closure_m * 1000, 5),
        max_pen_tip_error_mm=round(max_pen_err_m * 1000, 5),
    ), indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--bind-held-run', type=Path, default=None,
                        help='Completed Program Library carton-supported-v1 run directory to bind start pose from')
    parser.add_argument('--snapshot-file', type=Path, default=None,
                        help='Optional N100 snapshot JSON to verify and bind exact live 4-arm joints')
    parser.add_argument('--keep-holding', action='store_true')
    parser.add_argument('--repeat-from', type=Path, help='Completed drawing run that still holds the carton')
    parser.add_argument('--speed-percent', type=float, default=START_PERCENT)
    parser.add_argument('--audit-workers', type=int, default=None,
                        help='Worker processes for parallel phase controller audits (default: auto)')
    parser.add_argument('--reuse-from', type=Path, action='append', default=[])
    parser.add_argument('--reference-only', action='store_true',
                        help='Keep the qualified held-carton reference sequence for an offline comparison')
    parser.add_argument('--operation-seed-reference', type=Path,
                        help='Qualified compatible offline drawing package supplying a branch seed')
    args = parser.parse_args()
    plan_and_qualify(args)


if __name__ == '__main__':
    main()
