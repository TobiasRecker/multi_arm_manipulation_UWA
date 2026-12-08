"""Archived cell, held carton, and parallel-jaw contact geometry for the sync example."""

import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

import plan_carton_drawing_1to1 as drawing
from carton_sync_tracking import PILOT_FOREARM_FLANGE_MIN_M
from prepare_carton_air_demo import moving_model, carton_coordinates
from return_home_model import carton_model_identities
from task_obstacles import robot_model
from tool_operations_catalog import resolve_operation
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.geometry import SphereModel
from uwa_cell_motion.object_following import mean_pose

REPO = drawing.REPO
ARCHIVE = REPO.parents[1] / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
HOLDERS = drawing.HOLDERS
WORKER = drawing.WORKER
ROBOT_IDS = drawing.ROBOT_IDS
JOINTS = tuple(j for arm in ROBOT_IDS for j in drawing.joint_names(arm))
WORKER_JOINTS = drawing.joint_names(WORKER)
JAW = WORKER + '_robotiq_85_left_knuckle_joint'
PADS = tuple(f'{WORKER}_robotiq_85_{side}_finger_tip_link' for side in ('left', 'right'))
GRIPPER = WORKER + '_robotiq_85_base_link'
TOOL = WORKER + '_tool0'
WALL_THICKNESS_M = .0025
MEASURED_GRIP_LIMITS = (.01, .02)


def fit_pilot_grip(problem, start, offsets):
    first, second = HOLDERS
    first_pose = drawing.measured_repeat_pose(problem, start, offsets, limits=MEASURED_GRIP_LIMITS)
    tools = {arm: problem.chains[arm].forward(start) for arm in HOLDERS}
    center = mean_pose((first_pose, tools[second] @ np.linalg.inv(offsets[second])))
    expected = first_pose @ offsets[second]
    error = dict(translation_m=float(np.linalg.norm(tools[second][:3, 3] - expected[:3, 3])),
                 rotation_rad=Rotation.from_matrix(tools[second][:3, :3] @ expected[:3, :3].T).magnitude())
    # Bind once at the measured start so the rigid model starts with exact closure.
    bound = {arm: np.linalg.solve(center, tools[arm]) for arm in (first, second)}
    return center, bound, error


def _object_model(problem, shapes, obstacles, output):
    scene_problem = copy.copy(problem)
    root = ET.fromstring(problem.description)
    original = ET.fromstring(problem.original_description)
    for link in root.findall('link'):
        name = link.get('name')
        if name.startswith(WORKER + '_robotiq_85_'):
            for item in list(link.findall('collision')):
                link.remove(item)
            link.extend(original.find(f"link[@name='{name}']").findall('collision'))
    scene_problem.description = ET.tostring(root, encoding='unicode')
    return moving_model(scene_problem, dict(object_shapes=shapes, task_obstacles=obstacles),
                        output, physical=True)


class HeldCarton:
    def __init__(self, output, reference, *, source=None, snapshot=None, repeat=None, layout_path=None):
        self.reference = Path(reference).resolve() / 'hardware_0p1/proof.json'
        proof = json.loads(self.reference.read_bytes())
        if (proof.get('success') is not True or proof.get('executable') is not False
                or proof.get('robot_commands_sent') is not False):
            raise ValueError('The synchronized grasp needs an offline-qualified carton reference')
        archive = proof['bound_held_run']
        self.reference_sha256 = drawing.sha256_file(self.reference)
        profile = REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'
        problem = drawing.lightweight_hardware_problem(
            output / 'cell', drawing.config(profile), REPO / 'config/hardware_inventory.yaml', layout_path)
        self.problem = problem
        if proof['model_signature'] != problem.signature:
            raise ValueError('Archived reference and calibrated cell model differ')
        lift = drawing.load_bound_held_run(source or archive['run_dir'], problem)
        if source is None:
            for key in ('weigh_proof_sha256', 'object_pose_sha256', 'contact_scene_sha256'):
                if archive[key] != lift['metadata'][key]:
                    raise ValueError(f'Archived held-carton {key} changed')
        self.archive = lift['metadata'] if source else archive
        self.start = lift['start_q']
        self.jaws = lift['nominal_jaws']

        description = problem.original_description
        self.obstacles = drawing.right_table_mount_obstacles(description)
        problem.collision = robot_model(problem, self.obstacles, output / 'environment')
        problem.spheres = SphereModel(problem.collision.description, problem.names,
                                      problem.cfg['sphere_spacing_m'])
        problem.chains = {arm: Chain(description, 'world', arm + '_tool0') for arm in ROBOT_IDS}
        self.world_from_base = {arm: Chain(description, 'world', arm + '_base_link').forward({})
                                for arm in (*HOLDERS, WORKER)}
        self.tool_from_gripper = Chain(description, TOOL, GRIPPER).forward({})
        self.approach_axis_tcp = self.tool_from_gripper[:3, 2]
        self.feature_tcp = (self.tool_from_gripper @ [0., 0., .145, 1.])[:3]

        asset = REPO / 'uwa_cell_description/assets/carton_avocado_v1'
        measure_path = asset / 'physical_dimensions.json'
        manifest_path = asset / 'asset.json'
        measure = json.loads(measure_path.read_bytes())
        manifest = json.loads(manifest_path.read_bytes())
        outer = np.array([measure['length_m'], max(measure['width_range_m']),
                          max(measure['rim_height_range_m'])])
        self.dimensions = outer.copy()
        self.dimensions[1] = np.mean(measure['width_range_m'])
        self.center_to_corner = np.eye(4)
        self.center_to_corner[:3, 3] = -self.dimensions / 2
        self.center = lift['T_world_held_corner'] @ np.linalg.inv(self.center_to_corner)
        self.lift_center = self.center.copy()
        self.offsets = {arm: np.linalg.solve(self.center, problem.chains[arm].forward(self.start))
                        for arm in HOLDERS}
        if snapshot is not None:
            self.bind_snapshot(source, snapshot, repeat)
        self.shapes = drawing.carton_shapes(
            dict(mesh_file=asset / manifest['visual_mesh'], manifest=manifest),
            output / 'carton-shapes', WALL_THICKNESS_M, dimensions_m=outer.tolist(),
            origin_offset_m=(0., (self.dimensions[1] - outer[1]) / 2, 0.))
        self.wall = [shape for shape in self.shapes if shape['axis'] == 1 and shape['side'] == 1]
        self.carton_binding = dict(asset_id='carton_avocado_v1', manifest_sha256=drawing.sha256_file(manifest_path),
                                   measured_dimensions_sha256=drawing.sha256_file(measure_path),
                                   solid_mesh_sha256=drawing.sha256_file(asset / manifest['solid_mesh']),
                                   nominal_dimensions_m=self.dimensions.tolist(), outer_dimensions_m=outer.tolist(),
                                   wall_thickness_m=WALL_THICKNESS_M,
                                   collision_shape_sha256=[shape['sha256'] for shape in self.shapes])
        self.visual_model = output / 'robot.urdf'
        self.visual_model.write_text(drawing.append_obstacle_boxes(description, self.obstacles, inertial=False))
        self.physical = _object_model(problem, self.shapes, self.obstacles, output / 'held')
        self.teacher = drawing.Measured1to1Teacher(
            problem, self.physical, self.dimensions, [], self.center, self.start,
            {arm: np.eye(4) for arm in ROBOT_IDS}, self.offsets, self.obstacles, self.jaws,
            held_above_table=True)
        self.neighbor_gap_m = math.inf
        self.pilot_clamp_chains = None
        self.forearm_flange_min_m = math.inf
        self.diagnostics = []
        self.check(self.center, self.start)

    def enable_pilot_clamp_check(self):
        self.pilot_clamp_chains = tuple(Chain(self.problem.original_description, f'{WORKER}_base_link',
                                             f'{WORKER}_{link}') for link in ('forearm_link', 'wrist_1_link', 'flange'))

    def check_pilot_clamp(self, state):
        if self.pilot_clamp_chains is None:
            return
        forearm, wrist, flange = [chain.forward(state)[:3, 3] for chain in self.pilot_clamp_chains]
        axis = wrist - forearm
        at = np.clip((flange - forearm) @ axis / (axis @ axis), 0., 1.)
        distance = float(np.linalg.norm(flange - (forearm + at * axis)))
        if distance < PILOT_FOREARM_FLANGE_MIN_M:
            raise ValueError(f'Left-rear forearm/flange planning clearance {distance*1000:.1f} mm below '
                             f'{PILOT_FOREARM_FLANGE_MIN_M*1000:.0f} mm')
        self.forearm_flange_min_m = min(self.forearm_flange_min_m, distance)

    def bind_snapshot(self, source, path, repeat):
        snapshot = json.loads(path.read_bytes())
        if (snapshot.get('protection_backend') != 'minimal' or snapshot.get('commands_sent') != []
                or snapshot.get('model_identity') not in carton_model_identities(self.problem)):
            raise ValueError('The four-arm observation must match the calibrated N100 model.')
        bound = drawing.load_bound_held_run(
            source, self.problem, snapshot_file=path, repeat_from=repeat,
            dimensions=self.dimensions, allow_repeat_replan=True, measured_grip_limits=MEASURED_GRIP_LIMITS)
        self.start = bound['start_q']
        # Retain the measured joint angles even inside the drawing replay's
        # start tolerance: this pilot is planned from scratch, not replayed.
        for arm in ROBOT_IDS:
            q = snapshot['arms'][arm]['samples'][-1]['actual_q']
            self.start.update(zip(drawing.joint_names(arm), q, strict=True))
        if bound['grasp_offsets'] is not None:
            self.offsets = bound['grasp_offsets']
        self.center, self.offsets, grip_error = fit_pilot_grip(self.problem, self.start, self.offsets)
        self.archive = dict(bound['metadata'], pilot_start='measured_four_arm',
                            snapshot_sha256=drawing.sha256_file(path),
                            measured_holder_grip_error=grip_error,
                            T_world_held_corner=(self.center @ self.center_to_corner).tolist())

    def _pad_permissions(self, allowed):
        for pad in PADS:
            self.physical.scene.allowed_collision_matrix.set_entry('air_demo_carton', pad, pad in allowed)

    def _augmented(self, pose, state, jaw):
        return dict(state, **self.jaws, **carton_coordinates(pose @ self.center_to_corner), **{JAW: jaw})

    def physical_check(self, pose, state, jaw, pads=()):
        self._pad_permissions(pads)
        try:
            return self.physical.check(self._augmented(pose, state, jaw))[0]
        finally:
            if pads:
                self._pad_permissions(())

    def check(self, pose, state, jaw=None, allow_pads=False):
        self.check_pilot_clamp(state)
        if not self.problem.collision.check(state)[0]:
            raise ValueError('Full-opening cell collision or joint limit')
        gap = drawing._exact_min_neighbor_gap(self.problem.spheres, state, self.neighbor_gap_m)
        if gap <= drawing.MIN_NEIGHBOR_GAP_M:
            raise ValueError('Neighbor clearance must exceed 40 mm')
        self.neighbor_gap_m = min(self.neighbor_gap_m, gap)
        angle = 0. if jaw is None else float(jaw)
        if not self.physical_check(pose, state, angle, PADS if allow_pads else ()):
            raise ValueError('Moving carton or articulated gripper collision outside allowed pads')
        return gap

    def grip_candidates(self, *, rim_depths=(.025, .035, .045, .015)):
        wall_top = min(wall['wall_base_top_m'] for wall in self.wall)
        wall_outside = max(max(v[1] for v in shape['vertices']) for shape in self.wall)
        wall_center = wall_outside - WALL_THICKNESS_M / 2
        for fraction in (.5, .4, .6, .3, .7):
            for depth in rim_depths:
                point = np.array([self.dimensions[0] * fraction, wall_center, wall_top - depth])
                point -= self.dimensions / 2
                for closing_y in (1., -1.):
                    closing = np.array([0., closing_y, 0.])
                    approach = np.array([0., 0., -1.])
                    grip = np.eye(4)
                    grip[:3, :3] = np.column_stack([closing, np.cross(approach, closing), approach])
                    grip[:3, 3] = point - .145 * approach
                    yield point, grip @ np.linalg.inv(self.tool_from_gripper)

    def offset_tool(self, grasp, gap):
        target = grasp.copy()
        target[:3, 3] -= gap * (grasp[:3, :3] @ self.approach_axis_tcp)
        return target

    def close_angle(self, pose, state):
        if not self.physical_check(pose, state, 0.):
            raise ValueError('Open jaws do not straddle the proposed rim point')
        _, hi = self.physical.bounds[JAW]
        thresholds = []
        for pad in PADS:
            allowed = tuple(link for link in PADS if link != pad)
            previous = 0.
            for trial in np.linspace(0, hi, 45)[1:]:
                if not self.physical_check(pose, state, trial, allowed):
                    break
                previous = trial
            else:
                raise ValueError(f'Modeled closing misses the rim with {pad}')
            for _ in range(12):
                middle = (previous + trial) / 2
                if self.physical_check(pose, state, middle, allowed):
                    previous = middle
                else:
                    trial = middle
            thresholds.append(float(trial))
        angle = max(thresholds) + .0002
        if angle >= hi or abs(thresholds[0] - thresholds[1]) > .015:
            raise ValueError('Modeled pads contact the rim at unequal closing angles')
        if not self.physical_check(pose, state, angle, PADS):
            raise ValueError('Closing intersects other geometry besides the two modeled pads')
        return angle, thresholds

    def check_closed_contacts(self, pose, state, angle):
        for pad in PADS:
            allowed = tuple(link for link in PADS if link != pad)
            if self.physical_check(pose, state, angle, allowed):
                raise ValueError(f'Modeled hold lost contact at {pad}')

    def operation(self, standoff_m):
        result = resolve_operation('robotiq_2f85_v1', 'acquire_grasp',
                                   freedoms={'grasp_slide': [0., standoff_m]})
        if result['status'] != 'resolved':
            raise ValueError('The Robotiq acquisition slide could not be bound')
        return result
