"""Plan an offline Supported carton grasp with a selectable workpiece."""

import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial.transform import Rotation

from carton_workpiece import AVOCADO_CARTON, CartonGripBinding, HOLDERS
from match_cooperative_handling.rigid_object import rigid
from prepare_carton_open_entry import open_model, shell_boxes
from prepare_carton_pregrasp import nearest_winding, targets
from prepare_carton_weigh import (
    HEIGHT, LIFT_JOINT, moving_carton, nominal_pad_contact, separating_supports, set_support_contact,
    shared_trajectories, support_boxes,
)
from run_carton_open_entry import timed_primitive
from uwa_cell_calibration.model import CollisionModel
from uwa_cell_control.scan_separation import Geometry
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.carton_paths import cartesian_entry, joint_segment, quintic, solve_near
from uwa_cell_motion.common import config, joint_names
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_tasks.motion_review import START_PERCENT, caps
from uwa_cell_tasks.reviewed_carton import bernstein_controls, prove_group, retime, speed_envelope
from uwa_cell_tasks.scene import append_obstacle_boxes, right_table_mount_obstacles
from uwa_cell_tasks.timing import interpolation_peak


REPO = Path(__file__).resolve().parents[1]
PREGRASP_M = 0.15
ENTRY_SHIFT_M = 0.01125


def _write(path, payload):
    path.write_text(json.dumps(payload, indent=2, allow_nan=False) + '\n')


def _problem(directory):
    problem = HardwareProblem(directory, config(REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
                              REPO / 'config/hardware_inventory.yaml')
    obstacles = right_table_mount_obstacles(problem.original_description)
    problem.original_description = append_obstacle_boxes(problem.original_description, obstacles, inertial=False)
    problem.description = append_obstacle_boxes(problem.description, obstacles, inertial=False)
    problem.collision = CollisionModel(problem.description, directory / 'environment')
    for pair in ET.parse(directory / 'moveit/robot.srdf').findall('disable_collisions'):
        problem.collision.scene.allowed_collision_matrix.set_entry(pair.get('link1'), pair.get('link2'), True)
    problem.chains = {arm: Chain(problem.original_description, 'world', arm + '_tool0') for arm in HOLDERS}
    return problem


def _board_pose(description, asset, reference_axis):
    board = next((item for item in support_boxes(description) if item[0] == 'right_charuco_plate'), None)
    if board is None:
        raise ValueError('The model has no right ChArUco support surface')
    _, pose, half_size, _ = board
    length, width, _ = asset.collision_dimensions_m
    turn = half_size[1] > half_size[0]
    footprint = [width, length] if turn else [length, width]
    if np.any(np.array(footprint) / 2 > half_size):
        raise ValueError('The carton footprint exceeds the centered right ChArUco support')
    pose = pose.copy()
    if turn:
        pose[:3, :3] = pose[:3, :3] @ Rotation.from_euler('z', np.pi / 2).as_matrix()
    if pose[:3, 0] @ reference_axis < 0:
        pose[:3, :2] *= -1
    pose[:3, 3] -= pose[:3, :3] @ [length / 2, width / 2, 0.0]
    return pose


def _contacts(asset, shapes, source):
    length, width, _ = asset.dimensions_m
    wall = asset.wall_thickness_m
    selected = {}
    for side, arm in enumerate(HOLDERS):
        old = source[arm]
        depth = float(old['continuous_wall_top_object_m'] - old['point_object'][2])
        top = min(part['wall_base_top_m'] for part in shapes if part['axis'] == 0 and part['side'] == side)
        height = top - depth
        if not wall < height < top:
            raise ValueError(f'{arm}: relative grip depth leaves the continuous end wall')
        selected[arm] = dict(axis=0, side=side, normal_object=[1.0, 0.0, 0.0],
                             point_object=[wall / 2 if not side else length - wall / 2, width / 2, height],
                             continuous_wall_top_object_m=top)
    return selected


def _record_start(problem, observation):
    state = {}
    for arm, names in problem.names.items():
        q = np.asarray(observation['arms'][arm]['samples'][-1]['actual_q'], dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError(f'{arm}: archived start lacks six finite joint positions')
        state.update(zip(names[:6], q.tolist(), strict=True))
        state.update(dict.fromkeys(names[6:], 0.0))
    return state


def _timed_phase(problem, primitives, joint_cap, tcp_cap):
    envelope = speed_envelope(problem, HOLDERS, joint_cap, tcp_cap)
    accel = problem.cfg['acceleration_limit_rad_s2']
    paths = {arm: retime(timed_primitive(segment, segment['positions'][0], joint_cap, accel), arm, envelope)
             for arm, segment in primitives.items() if np.ptp(segment['positions'], axis=0).max() > 1e-10}
    if not paths:
        return paths
    duration = max(path['duration_s'] * max(1., np.sqrt(interpolation_peak(path, 2) / accel) * (1 + 1e-8))
                   for path in paths.values())
    duration = float(np.ceil(duration * 1e9) / 1e9)
    # Keep whichever arm determines the shared duration. Preserve the other
    # arm's interpolant by scaling its derivatives with the same time factor.
    for arm, path in paths.items():
        factor = duration / path['duration_s']
        path['duration_s'] = duration
        path['points'] = [dict(time=round(point['time'] * factor * 1e9) / 1e9, positions=point['positions'],
                               velocities=(np.asarray(point['velocities']) / factor).tolist(),
                               accelerations=(np.asarray(point['accelerations']) / factor**2).tolist())
                          for point in path['points']]
        envelope.check_trajectory(arm, path['points'])
        if interpolation_peak(path, 2) > accel + 1e-8:
            raise ValueError(f'{arm}: controller acceleration exceeds {accel:g} rad/s²')
    return paths


def _controller_samples(start, paths, joint_step):
    """Sample the actual quintics and include every controller knot."""
    sample_times, splines = [0.0], {}
    for arm, path in paths.items():
        times = np.asarray([point['time'] for point in path['points']])
        values = [[point[key] for key in ('positions', 'velocities', 'accelerations')] for point in path['points']]
        splines[arm] = BPoly.from_derivatives(times, values)
        controls = bernstein_controls(path['points'])
        travel = np.max(np.abs(5 * np.diff(controls, axis=1)), axis=(1, 2))
        sample_times.extend(times)
        for lo, hi, bound in zip(times[:-1], times[1:], travel, strict=True):
            count = max(1, int(np.ceil(bound / joint_step)))
            sample_times.extend(np.linspace(lo, hi, count + 1)[1:-1])
    times = np.unique(sample_times)
    positions = {arm: spline(times) for arm, spline in splines.items()}
    for i, now in enumerate(times):
        state = dict(start)
        for arm, path in paths.items():
            state.update(zip(path['joint_names'], positions[arm][i].tolist(), strict=True))
        yield float(now), state


def _check_fk(chain, state, target, phase, now):
    actual = chain.forward(state)
    position = np.linalg.norm(actual[:3, 3] - target[:3, 3])
    angle = Rotation.from_matrix(actual[:3, :3] @ target[:3, :3].T).magnitude()
    if position > 1e-4 or angle > 1e-3:
        raise ValueError(f'{phase} pose error at t={now:.6f} s: {position*1000:.3f} mm, {angle:.6f} rad')


def _audit_phase(name, problem, paths, start, joint_cap, check, *, extra_collision=None):
    proof, error = prove_group(problem, start, paths, joint_cap, extra_collision)
    if error:
        raise ValueError(f'{name}: {error}')
    duration = max((p['duration_s'] for p in paths.values()), default=0.0)
    samples = 0
    for now, state in _controller_samples(start, paths, problem.cfg['joint_check_step_rad']):
        check(now, duration, state)
        samples += 1
    gap = proof['min_clearance_m'] if paths else None
    return dict(id=name, duration_s=duration, trajectories=paths, start=start, end=state,
                checked_samples=samples, minimum_neighbor_gap_m=gap)


def _opposing_contacts(problem, model, closed, pose, shapes):
    """Report the two independent contact angles and the residual model gap."""
    geometry = Geometry(problem.original_description, problem.names)
    frames = geometry.fk.frames(closed)
    diagnostics = {}
    for wall_side, arm in enumerate(HOLDERS):
        joint = problem.names[arm][6]
        first = closed[joint]
        tips = [body for body in geometry.bodies[arm] if body.link.endswith('_finger_tip_link')]
        wall = np.concatenate([part['vertices'] for part in shapes if part['axis'] == 0 and part['side'] == wall_side])
        low, high = wall.min(axis=0), wall.max(axis=0)
        records = []
        for tip in tips:
            matrix = model.scene.allowed_collision_matrix
            matrix.set_entry('weigh_carton', tip.link, False)
            previous = first
            threshold = None
            try:
                for q in np.linspace(first, model.bounds[joint][1], 25):
                    if model.check(closed | {joint: float(q), LIFT_JOINT: 0.0})[0]:
                        previous = q
                        continue
                    lo, hi = previous, q
                    for _ in range(20):
                        mid = (lo + hi) / 2
                        if model.check(closed | {joint: float(mid), LIFT_JOINT: 0.0})[0]:
                            lo = mid
                        else:
                            hi = mid
                    threshold = float(hi)
                    break
            finally:
                matrix.set_entry('weigh_carton', tip.link, True)
            if threshold is None or not model.check(closed | {joint: threshold, LIFT_JOINT: 0.0})[0]:
                raise ValueError(f'{tip.link}: no isolated nominal contact on the opposing surface')
            points = (tip.world_visual(frames) - pose[:3, 3]) @ pose[:3, :3]
            inward = float(np.mean(points[:, 0])) > (low[0] + high[0]) / 2
            sign = 1 if inward else -1
            within_wall = ((points[:, 1:] >= low[1:]) & (points[:, 1:] <= high[1:])).all(axis=1)
            if not np.any(within_wall):
                raise ValueError(f'{tip.link}: no pad mesh vertex within the end-wall patch')
            surface = high[0] if inward else low[0]
            gap = float(np.min(sign * (points[within_wall, 0] - surface)))
            records.append(dict(link=tip.link, wall_surface='x_high' if inward else 'x_low',
                                contact_joint_rad=threshold, projected_vertex_gap_at_first_contact_m=gap))
        if {item['wall_surface'] for item in records} != {'x_low', 'x_high'}:
            raise ValueError(f'{arm}: nominal fingertips do not straddle the wall')
        diagnostics[arm] = records
    return diagnostics


def grasp(asset, reference_run, output, *, seed_reference=True, speed_percent=START_PERCENT, world_object=None):
    """Rebuild and audit the approach, nominal closure and shared lift."""
    begun = time.monotonic()
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    reference_run = Path(reference_run).resolve()
    observation_path = reference_run / 'observations.json'
    report = dict(success=False, executable=False, robot_commands_sent=False, workpiece=asset.to_record(),
                  reference_start=str(observation_path), phases=[])

    def save_phase(record):
        path = output / f"{record['id']}.json"
        _write(path, record)
        metrics = {key: record[key] for key in ('id', 'duration_s', 'checked_samples', 'minimum_neighbor_gap_m')}
        report['phases'].append(dict(metrics, path=str(path)))
        return record['end']

    phase = 'prepare_asset'
    try:
        evidence = json.loads((reference_run / 'plan/high-plan/evidence.json').read_bytes())
        contacts_path = reference_run / 'handoff/prepared/recipe/contacts.json'
        if not contacts_path.is_file():
            contacts_path = Path(evidence['inputs']['contact_design']['path'])
        contact_design = json.loads(contacts_path.read_bytes())['candidate']
        problem = _problem(output / 'model')
        joint_cap, tcp_cap = caps(speed_percent)
        report['limits'] = dict(joint_rad_s=joint_cap, tcp_m_s=tcp_cap,
                                acceleration_rad_s2=problem.cfg['acceleration_limit_rad_s2'],
                                neighbor_margin_m=problem.cfg['model_margin_m'])
        old_pose = rigid(evidence['world_object_candidate'])
        if world_object is not None:
            pose, pose_source = rigid(world_object), 'supplied_offline_pose'
        elif asset.asset_id == AVOCADO_CARTON:
            pose, pose_source = old_pose, 'archived_board_registration'
        else:
            pose = _board_pose(problem.original_description, asset, old_pose[:3, 0])
            pose_source = 'synthetic_centered_right_charuco_support'
        report.update(model_signature=problem.signature, object_placement=pose_source,
                      T_world_object_corner=pose.tolist(), archived_ik_seed=seed_reference,
                      contact_design_source=str(contacts_path))
        start = _record_start(problem, json.loads(observation_path.read_bytes()))
        shapes = asset.shapes(output / 'carton_shapes')
        scene = dict(asset_id=asset.asset_id, shapes=shapes)
        avocado = asset.asset_id == AVOCADO_CARTON
        # The Avocado recipe keeps its validated short-wall envelope. The
        # straight nominal tray walls are centered between the fingertips.
        # Their offline design envelope adds the existing 5 mm box padding.
        shell_scene = scene if avocado else dict(scene, shapes=[dict(shape, axis=None) for shape in shapes])
        entry_shift = ENTRY_SHIFT_M if avocado else 0.0
        supports = separating_supports(problem.original_description, pose, scene, shell_boxes(shell_scene))
        if not supports:
            raise ValueError('The declared carton pose has no modeled support')
        report.update(supports=supports, entry_inward_shift_m=entry_shift,
                      entry_envelope='avocado_35mm_end_wall_and_5mm_padding' if avocado else 'nominal_parts_5mm_padding')
        frame_binding = dict(world_object_by_arm={arm: pose.tolist() for arm in HOLDERS})
        nominal = _contacts(asset, shapes, contact_design['contacts'])
        frames = targets(problem.original_description, nominal, pose, PREGRASP_M)
        opening = open_model(problem, frame_binding, shell_scene, HOLDERS[0], output / 'open_carton')

        phase = 'approach'
        archive_final = {}
        if seed_reference:
            archive_final = dict(zip(evidence['path']['joint_names'], evidence['path']['waypoints'][-1], strict=True))
        posture_seeds = contact_design.get('preferred_ik_seeds', {})
        high, entry, lines = {}, {}, {}
        for index, arm in enumerate(HOLDERS):
            names = joint_names(arm)
            actual = [start[j] for j in names]
            seed = [archive_final[j] for j in names] if seed_reference else posture_seeds.get(arm, actual)
            try:
                pregrasp = solve_near(problem, arm, start, frames[arm]['tool0_pregrasp'], seed)
                high[arm] = nearest_winding(pregrasp, actual, [problem.collision.bounds[j] for j in names])
                entry[arm] = np.array(frames[arm]['theoretical_tool0_entry'])
                entry[arm][:3, 3] += pose[:3, 0] * entry_shift * (1 if index == 0 else -1)
                final = solve_near(problem, arm, start, entry[arm], high[arm])
                lines[arm] = cartesian_entry(problem, arm, start, entry[arm], final, PREGRASP_M)
            except ValueError as exc:
                raise ValueError(f'{arm}: {exc}') from exc

        def check_open(now, _duration, state):
            if not problem.collision.check(state)[0] or not opening.check(state)[0]:
                raise ValueError(f'Open gripper or cell collision at controller t={now:.6f} s')

        def check_entry(now, duration, positions):
            check_open(now, duration, positions)
            for arm in HOLDERS:
                desired = entry[arm].copy()
                desired[2, 3] += PREGRASP_M * (1 - quintic(now / duration))
                _check_fk(problem.chains[arm], positions, desired, f'{arm}/entry', now)

        state = start
        primitives = {
            'approach': {arm: joint_segment([start[j] for j in joint_names(arm)], high[arm]) for arm in HOLDERS},
            'align': {arm: joint_segment(high[arm], lines[arm]['positions'][0]) for arm in HOLDERS},
            'entry': lines,
        }
        for phase, segments in primitives.items():
            paths = _timed_phase(problem, segments, joint_cap, tcp_cap)
            check = check_entry if phase == 'entry' else check_open
            state = save_phase(_audit_phase(phase, problem, paths, state, joint_cap, check, extra_collision=opening))

        phase = 'close'
        physical = moving_carton(problem, pose, scene, output / 'physical_contact', physical=True)
        shell = moving_carton(problem, pose, shell_scene, output / 'lift_shell')
        contact_joints = nominal_pad_contact(physical, problem, state, supports, surface='physical')
        closed = state | contact_joints
        if not physical.check(dict(closed, **{LIFT_JOINT: 0.0}))[0]:
            raise ValueError('The combined nominal pad contact collides')
        report['closure'] = dict(contact_joints=contact_joints, nominal=True,
                                 duration_s=None, method='modeled_first_fingertip_contact')
        if not avocado:
            report['closure']['opposing_pad_geometry'] = _opposing_contacts(problem, physical, closed, pose, shapes)
        # The design shell is thicker than the physical skin. Use the existing
        # shell convention during the lift and retain physical fingertip checks.
        for link in ET.fromstring(problem.original_description).findall('link'):
            name = link.get('name')
            if name.startswith(tuple(arm + '_robotiq_85_' for arm in HOLDERS)):
                shell.scene.allowed_collision_matrix.set_entry('weigh_carton', name, True)

        phase = 'lift'
        paths, _, start_targets, _ = shared_trajectories(problem, closed, joint_cap, tcp_cap)

        def check_lift(now, duration, positions):
            height = HEIGHT * float(quintic(now / duration))
            for arm, target in start_targets.items():
                desired = target.copy()
                desired[2, 3] += height
                _check_fk(problem.chains[arm], positions, desired, f'{arm}/lift', now)
            task_state = positions | contact_joints | {LIFT_JOINT: height}
            set_support_contact(physical, supports, height, 'physical')
            set_support_contact(shell, supports, height, 'shell')
            if not (problem.collision.check(positions)[0] and shell.check(task_state)[0]
                    and physical.check(task_state)[0]):
                raise ValueError(f'Moving carton or cell collision at controller t={now:.6f} s')

        lifted = save_phase(_audit_phase(phase, problem, paths, closed, joint_cap, check_lift))
        center = pose.copy()
        center[:3, 3] += center[:3, :3] @ (np.asarray(asset.dimensions_m) / 2) + [0.0, 0.0, HEIGHT]
        inverse = np.linalg.inv(center)
        grip = CartonGripBinding.create(asset, {arm: inverse @ problem.chains[arm].forward(lifted) for arm in HOLDERS})
        hold = dict(start=lifted, nominal_contact_joints=contact_joints,
                    T_world_object_center=center.tolist(), grip=grip.to_record())
        _write(output / 'hold.json', hold)
        report.update(success=True, hold=hold, lift_height_m=HEIGHT,
                      total_duration_s=sum(p['duration_s'] for p in report['phases']),
                      minimum_neighbor_gap_m=min(p['minimum_neighbor_gap_m'] for p in report['phases']
                                                 if p['minimum_neighbor_gap_m'] is not None))
    except ValueError as exc:
        report.update(blocker_phase=phase, error=str(exc))
    report['wall_s'] = time.monotonic() - begun
    _write(output / 'report.json', report)
    return report
