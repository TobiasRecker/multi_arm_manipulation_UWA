#!/usr/bin/env python3
"""Offline continuous directional probe and held-carton center pilot."""

import argparse
from collections import Counter
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'uwa_cell_tasks'))

from carton_corner_geometry import (PHYSICAL_LINKS, approach_rotation, build_scene, clip_contact_cloud,
                                   first_surface, point_for_tool)
from carton_sync_geometry import fit_pilot_grip
from plan_carton_corners import (Approach, CornerPlanner, DEFAULT_REFERENCE, HeldPath,
                                 nominal_roll_order, preview_model, write_artifact)
import plan_carton_drawing_1to1 as drawing
from return_home_model import model_identity
from tactile_probing import MAX_APPROACH_SPEED_MM_S, SPEED_PRESETS_MM_S
from uwa_cell_motion.carton_paths import solve_near
from uwa_cell_motion.smooth_paths import curve_bounds, plan_segment, sample_segment
from uwa_cell_tasks.directional_probe import (
    ACCELERATION_RAD_S2, JOINT_LIMIT_RAD_S, JOINTS, JERK_RAD_S3, MARGIN_M, SCHEMA,
    direction, envelope, positive, probe_return, return_boxes, validate_probe_plan, vector, withdrawal_feed,
)
from uwa_cell_tasks.reviewed_carton import TRACKING_TOLERANCE, preview_model as portable_preview_model
from uwa_cell_tasks.timing import interpolation_peak


CARTON_WORKER = drawing.WORKER
CARTON_HOLDERS = drawing.HOLDERS
MAX_CARTON_TRAVEL_M = .030
NOMINAL_CENTER_TOLERANCE_M = .012
AXIAL_TOLERANCE_M = .00025
MODEL_CONTACT_UNCERTAINTY_M = .003


def _positions(state, names):
    return np.array([state[name] for name in names], dtype=float)


def _tip(chain, state, tool):
    pose = chain.forward(state)
    return pose[:3, :3] @ tool + pose[:3, 3]


def _axis_motion_bound(chain, state, names, tool, axis, radii, spread):
    # Each Revolute-joint derivative is exactly a centered sine increment
    # if the other five joint values are held. The global lever arms bound
    # the Taylor remainder for a simultaneous change of all six axes.
    step = .001
    gradient = np.array([
        axis @ (_tip(chain, dict(state, **{name: state[name] + step}), tool)
                - _tip(chain, dict(state, **{name: state[name] - step}), tool)) / (2 * math.sin(step))
        for name in names
    ])
    hessian_bound = radii[np.maximum.outer(np.arange(6), np.arange(6))]
    return float(np.abs(gradient) @ spread + .5 * spread @ hessian_bound @ spread)


def _controller_points(rows, distance, speed, joint_limit, tcp, arm):
    """Retain a constant Cartesian plateau subject to joint acceleration and speed."""
    knots = np.linspace(0., 1., len(rows))
    segment = dict(kind='CARTESIAN_LINE', positions=np.asarray(rows).tolist(),
                   knots=knots.tolist(), check={})
    joint_per_progress = float(curve_bounds(segment)[0].max())
    # Retain half of the configured joint acceleration during the forward
    # motion, so slowing the trajectory clock can brake at every phase.
    search_acceleration = ACCELERATION_RAD_S2 / 2
    segment = plan_segment(segment, velocity=min(joint_limit, speed / distance * joint_per_progress),
                           acceleration=search_acceleration, jerk=JERK_RAD_S3)
    law = segment['time_law']
    duration = law['duration_s']
    spatial_period = .00075 / (law['peak_progress_speed'] * distance)
    times = np.unique(np.r_[np.linspace(0., duration, max(3, math.ceil(duration / spatial_period) + 1)),
                            law['ramp_s'], law['ramp_s'] + law['cruise_s']])
    samples = [sample_segment(segment, times, derivative) for derivative in range(3)]
    scale = 1.
    for _ in range(5):
        rounded = np.round(times * scale * 1e9) / 1e9
        if np.any(np.diff(rounded) <= 0.):
            raise ValueError('Probe ramp cannot be represented at controller time resolution')
        points = [dict(time=float(t), positions=q.tolist(), velocities=(v / scale).tolist(),
                       accelerations=(a / scale**2).tolist())
                  for t, q, v, a in zip(rounded, *samples, strict=True)]
        points[0]['positions'] = np.asarray(rows[0]).tolist()
        points[-1]['positions'] = np.asarray(rows[-1]).tolist()
        for point in (points[0], points[-1]):
            point['velocities'] = [0.] * 6
            point['accelerations'] = [0.] * 6
        trajectory = dict(joint_names=drawing.joint_names(arm), duration_s=float(rounded[-1]), points=points)
        required = max(tcp.time_scale(arm, points),
                       math.sqrt(interpolation_peak(trajectory, 2) / search_acceleration),
                       (interpolation_peak(trajectory, 3) / JERK_RAD_S3) ** (1. / 3.))
        if required <= 1. + 1e-10:
            tcp.check_trajectory(arm, points)
            return trajectory, law['peak_progress_speed'] * distance / scale
        scale *= required * 1.000001
    raise ValueError('Could not time the checked continuous probe')


def plan_probe(problem, start, *, arm, tool0_point_m, direction_xyz, direction_frame,
               max_travel_m, speed_m_s, force_threshold_n, joint_limit_rad_s,
               label, clearance, solve=None, expects_contact=None, withdrawal_speed_m_s=None):
    """Qualify a single-axis stroke for an explicitly bound tool and collision scene."""
    tool = vector(tool0_point_m, 3)
    travel = positive(max_travel_m, 'Probe travel')
    speed = positive(speed_m_s, 'Probe speed')
    threshold = positive(force_threshold_n, 'Probe force')
    joint_limit = positive(joint_limit_rad_s, 'Joint limit')
    if arm not in drawing.ROBOT_IDS or joint_limit > JOINT_LIMIT_RAD_S:
        raise ValueError('The requested arm or joint speed is outside the probe profile')
    full_start = dict(start)
    start = {name: float(start[name]) for name in JOINTS}
    names = drawing.joint_names(arm)
    chain = problem.chains[arm]
    tool_frame = chain.forward(start)
    axis = direction(direction_xyz)
    if direction_frame == 'tool':
        axis = tool_frame[:3, :3] @ axis
    elif direction_frame != 'world':
        raise ValueError('Probe direction frame must be world or tool')
    origin = tool_frame[:3, :3] @ tool + tool_frame[:3, 3]
    tcp = envelope(problem, arm, tool, joint_limit, speed)
    if solve is None:
        def solve(target, previous):
            q = solve_near(problem, arm, previous, target, _positions(previous, names))
            if np.max(abs(q - _positions(previous, names))) > .15:
                raise ValueError('Probe IK left the continuous branch')
            return dict(previous, **dict(zip(names, q, strict=True)))

    radii = tcp.chains[arm][0].radii
    tracking = np.full(6, TRACKING_TOLERANCE)
    start_margin = _axis_motion_bound(chain, full_start, names, tool, axis, radii, tracking)
    far_target = point_for_tool(tool_frame[:3, :3], origin + axis * travel, tool)
    far_state = solve(far_target, full_start)
    reserve_m = start_margin + _axis_motion_bound(chain, far_state, names, tool, axis, radii, tracking)
    reserve_m += AXIAL_TOLERANCE_M
    for _ in range(4):
        commanded_travel = travel - reserve_m
        if commanded_travel <= 0.:
            raise ValueError('Requested travel is shorter than the reviewed tracking allowance')
        states = [full_start]
        for s in np.linspace(0., commanded_travel, max(6, math.ceil(commanded_travel / .002) + 1))[1:]:
            target = point_for_tool(tool_frame[:3, :3], origin + axis * s, tool)
            states.append(solve(target, states[-1]))
        trajectory, peak = _controller_points([_positions(s, names) for s in states], commanded_travel,
                                              speed, joint_limit, tcp, arm)
        points = trajectory['points']
        values = [[p[key] for key in ('positions', 'velocities', 'accelerations')] for p in points]
        times = np.asarray([p['time'] for p in points], dtype=float)
        spline = BPoly.from_derivatives(times, values)
        maximum_axial = previous_axial = bounded_axial = -math.inf
        deviation = 0.
        collision_samples = []
        # Each joint box includes the interpolant, its first withdrawal
        # chord, and the expected tracking allowance.
        for lo, hi, box in zip(times[:-1], times[1:], return_boxes(trajectory), strict=True):
            middle = .5 * (lo + hi)
            for stamp in (lo, middle, hi):
                q = spline(stamp)
                state = dict(full_start, **dict(zip(names, q, strict=True)))
                point = _tip(chain, state, tool)
                delta = point - origin
                axial = float(delta @ axis)
                deviation = max(deviation, float(np.linalg.norm(delta - axial * axis)))
                if axial < previous_axial - 1e-7 or axial > commanded_travel + AXIAL_TOLERANCE_M:
                    raise ValueError('The continuous probe interpolant reverses or leaves the checked stroke')
                previous_axial = axial
                maximum_axial = max(maximum_axial, axial)
                if stamp == middle:
                    displacement = np.maximum(q - box[0], box[1] - q)
                    bounded_axial = max(bounded_axial, axial + start_margin + _axis_motion_bound(
                        chain, state, names, tool, axis, radii, displacement))
                    collision_samples.append((state, point, axial, displacement))
        if bounded_axial <= travel:
            break
        reserve_m += bounded_axial - travel + AXIAL_TOLERANCE_M
    else:
        raise ValueError('The controller and tracking tube reach beyond the requested travel')
    gap = geometric_clearance = math.inf
    for sample in collision_samples:
        gap_m, collision_m = clearance(*sample)
        gap = min(gap, gap_m)
        geometric_clearance = min(geometric_clearance, collision_m)
    if deviation > AXIAL_TOLERANCE_M or gap < MARGIN_M or geometric_clearance <= 0.:
        raise ValueError('The continuous probe or its withdrawal leaves the checked corridor')
    planned_end = dict(start, **dict(zip(names, points[-1]['positions'], strict=True)))
    return_speed = withdrawal_feed(speed, withdrawal_speed_m_s, .25)
    checked_return = dict(tool0_point_m=tool.tolist(), joint_limit_rad_s=joint_limit, tcp_limit_m_s=return_speed,
                          continuous=True, minimum_neighbor_gap_m=gap, checked_intervals=len(points) - 1)
    duration = trajectory['duration_s']
    group = dict(phase=label, arms=[arm], start=start, end=planned_end, duration_s=duration,
                 trajectories={arm: trajectory}, qualification=dict(
                     checked_samples=len(collision_samples) + 1, minimum_neighbor_gap_m=gap,
                     clearance_over_return_tube_m=geometric_clearance, requested_travel_m=travel,
                     maximum_axial_travel_m=maximum_axial, maximum_axis_deviation_m=deviation,
                     tracking_upper_axial_travel_m=bounded_axial,
                     tracking_reserve_m=reserve_m, command_tcp_plateau_m_s=peak))
    probe = dict(kind='probe', label=label, group=group, axis_world=axis.tolist(),
                 travel_m=travel, force_threshold_n=threshold, expects_contact=expects_contact,
                 checked_return=checked_return, feature_pre_world_m=origin.tolist())
    probe['nominal_return'] = probe_return(probe, planned_end, duration, problem=problem)
    return probe


def _distance(model, worker, positions):
    from moveit.core.collision_detection import CollisionRequest, CollisionResult

    model.state.joint_positions = {name: float(value) for name, value in positions.items() if name in model.bounds}
    model.state.update()
    request = CollisionRequest()
    request.distance = True
    request.joint_model_group_name = worker
    distance = math.inf
    for query in (model.scene.check_collision, model.scene.check_self_collision):
        result = CollisionResult()
        query(request, result, model.state)
        if result.collision:
            raise ValueError('Probe tube overlaps cell, gripper, or held carton')
        distance = min(distance, result.distance)
    return distance


def probe_plan(problem, start, *, output, arm, tool_profile, direction_xyz, direction_frame,
               max_travel_m, speed_m_s, force_threshold_n, clearance, speed_percent=100 / 3,
               holders=(), grasp_binding=None, executable=False, withdrawal_speed_m_s=None):
    """Build a one-stroke recipe from a cell scene with the loaded tool attached.

    The scene-specific clearance callback proves each returned joint box and
    limits any permitted touch to the supplied contact geometry.
    """
    speed_m_s = positive(speed_m_s, 'Probe speed')
    if executable and speed_m_s > MAX_APPROACH_SPEED_MM_S / 1000:
        raise ValueError(f'Approach speed must be at most {MAX_APPROACH_SPEED_MM_S:g} mm/s.')
    out = Path(output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    tool_profile = dict(tool_profile, tool0_point_m=vector(tool_profile['tool0_point_m'], 3).tolist())
    limits = drawing.drawing_limits(speed_percent)
    return_speed = withdrawal_feed(speed_m_s, withdrawal_speed_m_s, limits['tcp_m_s'])
    entry = plan_probe(problem, start, arm=arm, tool0_point_m=tool_profile['tool0_point_m'],
                       direction_xyz=direction_xyz, direction_frame=direction_frame,
                       max_travel_m=max_travel_m, speed_m_s=speed_m_s, force_threshold_n=force_threshold_n,
                       joint_limit_rad_s=limits['joint_rad_s'], clearance=clearance, label='probe',
                       withdrawal_speed_m_s=return_speed)
    group, withdrawal = entry['group'], entry['nominal_return']
    duration = group['duration_s'] + withdrawal['duration_s']
    qualified_start = group['start']
    plan = dict(schema=SCHEMA, task='directional_probe', scope='single_stroke', arm=arm, holders=list(holders),
                axis_world=entry['axis_world'], tool0_point_m=tool_profile['tool0_point_m'],
                tool_profile=tool_profile, executable=executable, qualified=True, success=True,
                robot_commands_sent=False, start=qualified_start, end=qualified_start,
                sequence=[entry], settings=dict(max_travel_m=max_travel_m, speed_m_s=speed_m_s,
                                                withdrawal_speed_m_s=return_speed,
                                                force_threshold_n=force_threshold_n, repetitions=1),
                speed_percent=speed_percent, limits=limits, grasp_binding=grasp_binding or {},
                proof=dict(minimum_neighbor_gap_m=group['qualification']['minimum_neighbor_gap_m'],
                           checked_samples=group['qualification']['checked_samples']),
                model_identity=model_identity(problem), duration_s=duration,
                preview=dict(start=dict(start), duration_s=duration, groups=[group, withdrawal],
                             robot_description=portable_preview_model(problem, out).read_text()))
    validate_probe_plan(plan, problem)
    write_artifact(out / 'plan.json', plan)
    return plan


def _distance_floor(model):
    """Use a bounded floor primitive for FCL's distance queries."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    floor = CollisionObject()
    floor.header.frame_id, floor.id = 'world', 'calibration_floor'
    floor.operation = CollisionObject.REMOVE
    model.scene.apply_collision_object(floor)
    floor.operation = CollisionObject.ADD
    floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[50., 50., 2.])]
    pose = Pose()
    pose.orientation.w = 1.
    pose.position.z = -1.003
    floor.primitive_poses = [pose]
    model.scene.apply_collision_object(floor)
    joints = ET.fromstring(model.description).findall('joint')
    anchored = {'world'}
    for _ in range(len(joints)):
        added = {j.find('child').get('link') for j in joints
                 if j.get('type') == 'fixed' and j.find('parent').get('link') in anchored}
        if added <= anchored:
            break
        anchored.update(added)
    for link in anchored:
        model.scene.allowed_collision_matrix.set_entry(link, floor.id, True)


def _carton_clearance(planner, approach, first_contact, expects_contact):
    scene = planner.scene
    teacher = planner.teacher
    model = teacher.problem.spheres
    arm = CARTON_WORKER
    link_radii = model.motion_radii[arm][:, :6].max(axis=0)
    tip_radii = envelope(teacher.problem, arm, planner.tool_point, .1, .1).chains[arm][0].radii
    tip_extent = float(np.linalg.norm(scene.tool_cloud - planner.tool_point, axis=1).max())
    wall_normal_local = scene.center[:3, :3].T @ approach.outward

    def check(state, point, axial, displacement):
        if any(not lo <= value - spread <= value + spread <= hi for (lo, hi), value, spread in zip(
                planner.bounds, planner.worker_positions(state), displacement, strict=True)):
            raise ValueError('Probe or return tube leaves the joint limits')
        # Twice the maximum surface drift covers self collision. One moving
        # body enters the neighbor clearance while the other arm is held.
        body_drift = float(link_radii @ displacement)
        # The selected tool0 point is at the foremost CAD fingertips and the
        # pose is aimed squarely into the wall. The directed tip displacement
        # plus rotation of its CAD extent bounds the deepest fingertip.
        tip_drift = _axis_motion_bound(planner.worker_chain, state, drawing.joint_names(arm),
                                       planner.tool_point, approach.outward, tip_radii, displacement)
        tip_drift += tip_extent * float(displacement.sum())
        axial_from_contact_start = float((approach.pre - point) @ approach.outward)
        near_wall = axial_from_contact_start + tip_drift >= first_contact
        if near_wall and not expects_contact:
            raise ValueError('The free-air probe tube reaches the possible carton surface')
        permit = expects_contact and near_wall
        if permit:
            tip_pose = planner.worker_chain.forward(state)
            vertices = scene.tool_cloud @ tip_pose[:3, :3].T + tip_pose[:3, 3]
            plane = float(approach.corner @ wall_normal_local)
            for pose in scene.stationary_poses:
                cloud = (vertices - pose[:3, 3]) @ pose[:3, :3]
                possible = clip_contact_cloud(cloud, planner.tip_edges, wall_normal_local,
                                              plane + MODEL_CONTACT_UNCERTAINTY_M + tip_drift)
                if len(possible):
                    offsets = possible - approach.corner
                    lateral = offsets - np.outer(offsets @ wall_normal_local, wall_normal_local)
                    radius = float(np.linalg.norm(lateral, axis=1).max()) + body_drift
                    if radius > planner.tolerance:
                        raise ValueError(f'The possible fingertip contact exceeds the center area ({radius*1000:.1f} mm)')
        planner._allow_tip(permit)
        try:
            if any(not teacher.full_check(pose, state) for pose in scene.stationary_poses):
                raise ValueError('Collision with cell or holder-based carton pose')
        finally:
            planner._allow_tip(False)
        distance = _distance(teacher.collision, arm, state)
        # The signed face check above covers the fingertip-to-carton pair.
        # Use FCL distance for every other collision pair, so that distance
        # is not charged twice against the anticipated contact.
        planner._allow_tip(True)
        try:
            for pose in scene.stationary_poses:
                complete = dict(state, **teacher.nominal_jaws,
                                **drawing.carton_coordinates(pose @ teacher.inv_center))
                distance = min(distance, _distance(teacher.held_model, arm, complete))
        finally:
            planner._allow_tip(False)
        gap = drawing._exact_min_neighbor_gap(model, state, math.inf, MARGIN_M)
        if gap - body_drift < MARGIN_M:
            raise ValueError('The probe and return tube leave less than 40 mm to a neighboring arm')
        if distance <= 2. * body_drift:
            raise ValueError(f'The return tube lacks clearance near {axial*1000:.1f} mm axial travel '
                             f'({distance*1000:.1f} mm FCL, {2000*body_drift:.1f} mm travel bound)')
        return gap - body_drift, distance - 2. * body_drift

    return check


def _center_candidates(planner, travel, precontact_advance_m=0.):
    scene = planner.scene
    worker = planner.worker_chain.forward(scene.start)[:3, 3]
    toward_worker = scene.center[:3, :3].T @ (worker - scene.center[:3, 3])
    normals = sorted((sign * np.eye(3)[i] for i in range(2) for sign in (-1., 1.)
                      if sign * toward_worker[i] > 0.), key=lambda n: -n @ toward_worker)
    geometry = []
    for outward in normals:
        center = outward * scene.teacher.dimensions / 2.
        surface = first_surface(scene.teacher.triangles, center, outward)
        if surface is None:
            continue
        world_normal = scene.center[:3, :3] @ outward
        centers = [pose[:3, :3] @ surface + pose[:3, 3] for pose in scene.stationary_poses]
        shift = [float((point - centers[0]) @ world_normal) for point in centers]
        standoff = travel - min(.008, travel / 3.) - precontact_advance_m
        pre = centers[0] + world_normal * standoff
        first_contact = standoff - max(shift) - MODEL_CONTACT_UNCERTAINTY_M
        last_contact = standoff - min(shift) + MODEL_CONTACT_UNCERTAINTY_M
        if first_contact > .003 and last_contact < travel:
            geometry.append((surface, world_normal, pre, first_contact, last_contact))
    for roll in nominal_roll_order():
        for surface, outward, pre, first, last in geometry:
            yield surface, outward, pre, first, last, approach_rotation(-outward, roll)


def _motions(groups):
    return [dict(kind='motion', group=group) for group in groups]


def _carton_standoff(planner, start, near, outward, precontact_advance_m):
    # Clear the box before following branches with a large wrist rotation.
    # Check each leg at its actual interpolant and holder poses.
    for distance, rise in ((.15, .06), (.10, .06), (.20, .06), (.15, 0.)):
        try:
            clear = []
            # Keep the far pose fixed when the probe's near pose moves toward the carton.
            for state, advance in ((start, 0.), (near, precontact_advance_m)):
                target = planner.worker_chain.forward(state).copy()
                target[:3, 3] += (distance + advance) * outward + [0., 0., rise]
                candidate = planner.worker_ik(target, state, local=False)
                planner.check(candidate)
                clear.append(candidate)
            states = (start, *clear, near)
            groups = []
            for label, initial, final in zip(('clear_carton', 'transfer_carton_center', 'approach_carton_center'),
                                             states[:-1], states[1:], strict=True):
                groups.extend(planner.connect(label, initial, HeldPath([initial]), final, detour=False))
            return groups
        except ValueError:
            continue
    raise ValueError('No checked transfer via a free wall standoff')


def _plan_carton_sequence(planner, settings, *, use_preposition=False, connector='direct', rejections=None):
    scene = planner.scene
    worker = CARTON_WORKER
    problem = scene.teacher.problem
    start = scene.start
    rejections = Counter() if rejections is None else rejections
    defaults = dict(arm=worker, tool0_point_m=planner.tool_point, direction_frame='world',
                    joint_limit_rad_s=scene.limits['joint_rad_s'], speed_m_s=settings['speed_m_s'],
                    withdrawal_speed_m_s=settings['withdrawal_speed_m_s'],
                    force_threshold_n=settings['force_threshold_n'])
    travel = settings['max_travel_m']
    names = drawing.joint_names(worker)
    seeds = [planner.worker_positions(state) for state in (
        start, *planner.station_states, scene.archived['approach_y_max']['end'])]
    initial = seeds[0]
    # Seed neighboring elbow and wrist branches for the short-profile arm
    # when the measured start is near a singularity in the Cartesian solve.
    seeds += [initial + delta for delta in (
        (0., -.4, .7, -.3, 0., 0.), (0., .4, -.7, .3, 0., 0.),
        (0., .5, -.8, -.4, 0., 0.),
        (-.6, 0., 0., 0., 0., 0.), (.6, 0., 0., 0., 0., 0.),
        (0., 0., 0., np.pi, np.pi, 0.), (0., 0., 0., -np.pi, -np.pi, 0.),
    )]
    seen = set()
    advance = settings['precontact_advance_m']
    for surface, outward, pre, first, last, rotation in _center_candidates(planner, travel, advance):
        for seed in seeds:
            stage = 'contact prepoint IK'
            try:
                target = point_for_tool(rotation, pre, planner.tool_point)
                try:
                    near = planner.worker_ik(target, start, seed, local=False)
                except ValueError:
                    q = solve_near(problem, worker, start, target, seed)
                    near = dict(start, **dict(zip(names, q, strict=True)))
                key = tuple(np.round(planner.worker_positions(near), 5))
                if key in seen:
                    continue
                seen.add(key)
                stage = 'contact prepoint collision'
                planner.check(near)
                stage = 'contact connector'
                to_near = []
                if not use_preposition:
                    if connector == 'standoff':
                        to_near = _carton_standoff(planner, start, near, outward, advance)
                    else:
                        try:
                            to_near = planner.connect('approach_carton_center', start, HeldPath([start]),
                                                      near, detour=connector == 'detour')
                        except ValueError:
                            if connector == 'detour':
                                raise
                            to_near = planner.connect_cartesian('approach_carton_center', start, near)
                approach = Approach(scene.center, surface, outward, rotation, pre, near, near,
                                    MODEL_CONTACT_UNCERTAINTY_M, 0.)
                stage = 'continuous contact stroke and return'
                contact = plan_probe(problem, near, **defaults, direction_xyz=-outward, max_travel_m=travel,
                                     label='carton_contact', solve=planner.worker_ik, expects_contact=True,
                                     clearance=_carton_clearance(planner, approach, first, True))
                contact.update(first_possible_contact_m=first, last_possible_contact_m=last,
                               target_world_m=(scene.center[:3, :3] @ surface + scene.center[:3, 3]).tolist())
                if contact['group']['qualification']['maximum_axial_travel_m'] < last:
                    raise ValueError('The reserved travel ends before the possible contact interval')
                stage = 'free-air stroke'
                # Keep the free air control on the same axis, configuration
                # and near pose as the loaded trials.
                air = plan_probe(problem, near, **defaults, direction_xyz=-outward, max_travel_m=first - .003,
                                 label='free_air', solve=planner.worker_ik, expects_contact=False,
                                 clearance=_carton_clearance(planner, approach, first, False))
                repeats = [dict(contact, label=f'carton_contact_{i}',
                                group=dict(contact['group'], phase=f'carton_contact_{i}'),
                                nominal_return=dict(contact['nominal_return'], phase=f'return_carton_contact_{i}'))
                           for i in range(1, settings['repetitions'] + 1)]
                from_near = [planner.reverse_transfer(g) for g in reversed(to_near)]
                return [*_motions(to_near), air, *repeats, *_motions(from_near)], contact, rejections
            except ValueError as error:
                rejections[f'{stage}: {error}'] += 1
    if not use_preposition and connector != 'detour' and any(reason.startswith('contact connector:') for reason in rejections):
        next_connector = 'standoff' if connector == 'direct' else 'detour'
        return _plan_carton_sequence(planner, settings, connector=next_connector, rejections=rejections)
    reason = '; '.join(f'{count} × {reason}' for reason, count in rejections.most_common(10))
    if not reason and advance:
        reason = f'No facing wall center has a free approach and a contact interval with {advance * 1000:g} mm advance.'
    raise ValueError('No complete center-probe route through the facing wall candidates. ' +
                     (reason or 'The center ray did not intersect a solid facing wall.'))


def plan_carton_probe(output, reference=DEFAULT_REFERENCE, *, bind_held_run=None, snapshot_file=None,
                      repeat_from=None, layout=None, speed_percent=100 / 3, max_travel_m=.03,
                      speed_m_s=SPEED_PRESETS_MM_S['normal'] / 1000, force_threshold_n=4., repetitions=5,
                      precontact_advance_m=0., withdrawal_speed_m_s=None):
    if (type(precontact_advance_m) not in (int, float) or not math.isfinite(precontact_advance_m)
            or precontact_advance_m < 0.):
        raise ValueError('Precontact advance must be a finite nonnegative number')
    settings = dict(max_travel_m=positive(max_travel_m, 'Maximum travel'),
                    speed_m_s=positive(speed_m_s, 'Probe speed'),
                    force_threshold_n=positive(force_threshold_n, 'Force threshold'), repetitions=repetitions,
                    precontact_advance_m=float(precontact_advance_m))
    if settings['speed_m_s'] > MAX_APPROACH_SPEED_MM_S / 1000:
        raise ValueError(f'Approach speed must be at most {MAX_APPROACH_SPEED_MM_S:g} mm/s.')
    if (max_travel_m > MAX_CARTON_TRAVEL_M or type(repetitions) is not int or repetitions < 1
            or not 0. < speed_percent <= 100 / 3):
        raise ValueError('The carton pilot needs a travel of at most 30 mm and the approved joint limit')
    if bool(bind_held_run) != bool(snapshot_file):
        raise ValueError('Bind the held run and its four-arm snapshot together for a live probe')
    out = Path(output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    tool = dict(kind='closed_gripper', geometry_source='nominal', contact_link=PHYSICAL_LINKS[1],
                contact_links=list(PHYSICAL_LINKS))
    scene = build_scene(out, Path(reference), tool, speed_percent, lift=bind_held_run,
                        snapshot=snapshot_file, repeat=repeat_from, layout_path=layout)
    settings['withdrawal_speed_m_s'] = withdrawal_feed(settings['speed_m_s'], withdrawal_speed_m_s,
                                                       scene.limits['tcp_m_s'])
    if not scene.stationary_poses:
        problem, original = scene.teacher.problem, scene.teacher.offsets
        estimates = [problem.chains[arm].forward(scene.start) @ np.linalg.inv(original[arm])
                     for arm in CARTON_HOLDERS]
        scene.center, scene.teacher.offsets, _ = fit_pilot_grip(problem, scene.start, original)
        scene.stationary_poses = (scene.center, *estimates)
    # The wall center has room for both complete CAD fingertips. Bound the
    # contact patch using their actual transverse extent plus the existing
    # nominal allowance for the requested target position.
    offsets = scene.tool_cloud[:, :2] - np.asarray(tool['tool0_point_m'])[:2]
    contact_radius = float(np.linalg.norm(offsets, axis=1).max()) + NOMINAL_CENTER_TOLERANCE_M
    if contact_radius >= min(scene.outer) / 2.:
        raise ValueError('The tool contact patch does not fit in the carton wall center')
    recipe = dict(probe=dict(maximum_speed_m_s=speed_m_s, clearance_m=max_travel_m),
                  corner_tolerance_m=contact_radius)
    planner = CornerPlanner(scene, recipe)
    _distance_floor(scene.teacher.collision)
    _distance_floor(scene.teacher.held_model)
    archived_preposition = snapshot_file is None
    sequence, contact, rejected = _plan_carton_sequence(planner, settings, use_preposition=archived_preposition)
    groups = [group for entry in sequence for group in (
        (entry['group'], entry['nominal_return']) if entry['kind'] == 'probe' else (entry['group'],))]
    duration = sum(group['duration_s'] for group in groups)
    proof = dict(minimum_neighbor_gap_m=min(g['qualification']['minimum_neighbor_gap_m'] for g in groups),
                 center_contact_radius_m=contact_radius,
                 start_source='offline_probe_preposition' if archived_preposition else 'measured_snapshot',
                 reference_sha256=scene.reference_sha256, checked_samples=sum(
                     g['qualification']['checked_samples'] for g in groups), rejected=dict(rejected))
    attachment = dict(arm=CARTON_HOLDERS[0], T_tool0_carton=(planner.inverse_grasp @ scene.teacher.inv_center).tolist())
    carton = dict(T_world_object=(scene.center @ scene.teacher.inv_center).tolist(),
                  shell_boxes=scene.shell_boxes, attachment=attachment)
    start = dict(groups[0]['start'])
    plan = dict(schema=SCHEMA, task='directional_probe', scope='carton_center', arm=CARTON_WORKER,
                holders=list(CARTON_HOLDERS), axis_world=contact['axis_world'], tool0_point_m=tool['tool0_point_m'],
                tool_profile=tool, executable=bool(bind_held_run and snapshot_file), qualified=True, success=True,
                robot_commands_sent=False, start=start, end=groups[-1]['end'], sequence=sequence,
                settings=settings, speed_percent=speed_percent, limits=scene.limits, proof=proof,
                grasp_binding=scene.binding, model_identity=scene.identity, duration_s=duration,
                target_world_m=contact['target_world_m'], carton_estimates=[pose.tolist() for pose in scene.stationary_poses],
                preview=dict(start=dict(start, **scene.teacher.nominal_jaws), duration_s=duration, carton=carton,
                             robot_description=preview_model(scene, out), groups=groups))
    validate_probe_plan(plan, scene.teacher.problem)
    write_artifact(out / 'plan.json', plan)
    return plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--reference', type=Path, default=DEFAULT_REFERENCE)
    parser.add_argument('--bind-held-run', type=Path)
    parser.add_argument('--snapshot-file', type=Path)
    parser.add_argument('--repeat-from', type=Path)
    parser.add_argument('--layout', type=Path)
    parser.add_argument('--speed-percent', type=float, default=100 / 3)
    parser.add_argument('--max-travel-mm', type=float, default=30.)
    parser.add_argument('--speed-mm-s', type=float, default=SPEED_PRESETS_MM_S['normal'],
                        help=f'Approach speed for the carton, up to {MAX_APPROACH_SPEED_MM_S:g} mm/s.')
    parser.add_argument('--withdrawal-speed-mm-s', type=float,
                        help='Override the withdrawal feed. Defaults to twice the approach speed.')
    parser.add_argument('--force-threshold-n', type=float, default=4.)
    parser.add_argument('--repetitions', type=int, default=5)
    parser.add_argument('--precontact-advance-mm', type=float, default=0.,
                        help='Move the checked preposition toward the same wall center (mm).')
    args = parser.parse_args()
    plan = plan_carton_probe(args.output, args.reference, bind_held_run=args.bind_held_run,
                             snapshot_file=args.snapshot_file, repeat_from=args.repeat_from, layout=args.layout,
                             speed_percent=args.speed_percent, max_travel_m=args.max_travel_mm / 1000,
                             speed_m_s=args.speed_mm_s / 1000, force_threshold_n=args.force_threshold_n,
                             withdrawal_speed_m_s=None if args.withdrawal_speed_mm_s is None else args.withdrawal_speed_mm_s / 1000,
                             repetitions=args.repetitions, precontact_advance_m=args.precontact_advance_mm / 1000)
    print(f"Checked {len(plan['sequence'])} phases, "
          f"minimum neighbor gap {1000 * plan['proof']['minimum_neighbor_gap_m']:.2f} mm, "
          f"nominal duration {plan['duration_s']:.2f} s")


if __name__ == '__main__':
    main()
