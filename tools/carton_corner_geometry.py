"""Held-carton geometry and object-relative corner approaches for offline planning."""

from itertools import combinations, product
import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

import plan_carton_drawing_1to1 as drawing
from return_home_model import model_identity
from uwa_cell_control.scan_separation import Geometry, corners
from uwa_cell_motion.motion_envelope import MotionEnvelope

HERE = drawing.REPO
CORNERS = {
    '_'.join(f'{axis}_{side}' for axis, side in zip('xyz', sides)): np.array([
        1. if side == 'max' else -1. for side in sides
    ]) for sides in product(('min', 'max'), repeat=3)
}
TASK = 'carton_corner_contact'
PHYSICAL_LINKS = tuple(f'{drawing.WORKER}_robotiq_85_{side}_finger_tip_link'
                       for side in ('left', 'right'))


def _vector(value, size=3):
    array = np.asarray(value, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f'Expected a finite {size}-component vector')
    return array


def read_recipe(path, *, physical=False, nominal=False):
    recipe = json.loads(Path(path).read_bytes())
    if recipe['schema_version'] != 1 or recipe['worker'] != drawing.WORKER:
        raise ValueError('Unsupported carton-corner recipe or working arm')
    order = recipe['corner_order']
    if len(order) != 8 or set(order) != set(CORNERS):
        raise ValueError('A recipe must name the eight distinct carton corners')
    if not all('_y_max_' in corner for corner in order[:4]):
        raise ValueError('The left-side corners must precede the far-side corners')
    probe = recipe['probe']
    bounds = {'clearance_m': .027 if physical else .005,
              'maximum_travel_m': .03 if physical else .008,
              'maximum_depth_m': .008 if nominal else .003,
              'maximum_step_m': .0005, 'maximum_speed_m_s': .005}
    for name, cap in bounds.items():
        if not 0 < probe[name] <= cap:
            raise ValueError(f'{name} exceeds the corner pilot profile')
    if probe['maximum_travel_m'] <= probe['clearance_m'] or probe['threshold_n'] != 4.:
        raise ValueError('Probe must cover the nominal surface using the 4 N pilot threshold')
    if nominal:
        travel = min(probe['maximum_depth_m'], probe['maximum_travel_m'] - probe['clearance_m'])
        if not 0. < probe['axial_uncertainty_m'] <= .003 or 2 * probe['axial_uncertainty_m'] >= travel:
            raise ValueError('Nominal corner uncertainty must leave room for force detection')
    tolerance = recipe['corner_tolerance_m']
    if nominal:
        # The closed-gripper pilot reaches the corner rim at 10-12 mm because
        # the parallel jaw cannot enter the vertex more deeply.
        if not .01 - 1e-9 <= tolerance <= .012 + 1e-9:
            raise ValueError('The reviewed nominal corner tolerance is 10 to 12 mm')
    elif tolerance != .01:
        raise ValueError('The reviewed corner tolerance is 10 mm')
    side_drop = recipe.get('side_contact_below_m')
    if side_drop is not None and (not nominal or type(side_drop) not in (float, int) or not 0 < side_drop < .03):
        raise ValueError('A side contact drop must target the upper wall in the nominal pilot')
    side_radius = recipe.get('side_contact_radius_m')
    if side_radius is not None and (side_drop is None or type(side_radius) not in (float, int)
                                    or not tolerance <= side_radius <= .018):
        raise ValueError('The two-finger side contact radius must be at most 18 mm')
    recess = recipe.get('side_wall_recess_m')
    if recess is not None and (side_drop is None or type(recess) not in (float, int) or not 0 < recess <= .010):
        raise ValueError('The nominal side-wall correction must be at most 10 mm')
    return recipe


def read_tool(path):
    if path is None:
        return dict(kind='virtual_pen', tool0_point_m=[0., 0., drawing.PEN_LENGTH_M])
    path = Path(path)
    data = json.loads(path.read_bytes())
    if (data.get('schema_version') != 1 or data.get('kind') != 'closed_gripper'
            or data.get('arm') != drawing.WORKER or data.get('contact_link') not in PHYSICAL_LINKS
            or not str(data.get('measurement_reference', '')).strip()):
        raise ValueError('A measured closed-gripper contact profile is required')
    if type(data.get('closed_position_raw')) is not int or not 240 <= data['closed_position_raw'] <= 255:
        raise ValueError('Record the measured closed Robotiq POS value in [240, 255]')
    point = _vector(data['tool0_point_m'])
    if not np.isfinite(data['jaw_rad']) or not .65 <= data['jaw_rad'] <= .83:
        raise ValueError('Measured closed jaw position is outside its supported range')
    if not 0 < data['tool_uncertainty_m'] <= .003 or not .01 < np.linalg.norm(point) < .3:
        raise ValueError('Invalid physical contact point or uncertainty')
    localized = data['corners']
    if not localized or not set(localized) <= set(CORNERS):
        raise ValueError('Measured local corner positions are required for a physical probe')
    for corner in localized.values():
        _vector(corner['centered_carton_m'])
        if not 0 < corner['uncertainty_m'] <= .003:
            raise ValueError('Physical corner uncertainty must be in (0, 3] mm')
    return dict(data, sha256=drawing.sha256_file(path))


def load_reference(directory):
    path = Path(directory) / 'hardware_0p1/proof.json'
    proof = json.loads(path.read_bytes())
    if (proof.get('success') is not True or proof.get('executable') is not False
            or proof.get('robot_commands_sent') is not False):
        raise ValueError('Expected an offline qualified drawing reference')
    records = {}
    for name in ('approach_y_max', 'approach_z_min', 'approach_y_min',
                 'present_z_min', 'present_y_min', 'return_box'):
        source = path.with_name(name + '.json')
        if drawing.sha256_file(source) != proof['controller_files'][name]:
            raise ValueError(f'{name}: drawing reference controller file changed')
        records[name] = json.loads(source.read_bytes())
    return proof, records, drawing.sha256_file(path)


def _load_collision(description, problem, directory):
    model = drawing.CollisionModel(description, directory)
    for pair in ET.parse(problem.directory / 'moveit/robot.srdf').findall('disable_collisions'):
        model.scene.allowed_collision_matrix.set_entry(pair.get('link1'), pair.get('link2'), True)
    return model


def _closed_scene(teacher, tool, directory):
    problem = teacher.problem
    original = ET.fromstring(problem.original_description)
    derived = ET.fromstring(teacher.held_model.description)
    for node in list(derived):
        if (node.get('name') or '').startswith('pen_task_'):
            derived.remove(node)
        elif node.tag == 'link' and node.get('name').startswith(drawing.WORKER + '_robotiq_85_'):
            for collision in node.findall('collision'):
                node.remove(collision)
            name = node.get('name')
            node.extend(original.find(f"link[@name='{name}']").findall('collision'))
    closed = _load_collision(ET.tostring(derived, encoding='unicode'), problem, directory)
    closed.bounds.update({'air_demo_' + axis + '_joint': (-10., 10.) for axis in ('x', 'y', 'z')})
    for holder in drawing.HOLDERS:
        for side in ('left', 'right'):
            closed.scene.allowed_collision_matrix.set_entry(
                'air_demo_carton', f'{holder}_robotiq_85_{side}_finger_tip_link', True)
    teacher.held_model = closed
    geometry = Geometry(problem.original_description, problem.names)
    links = tool.get('contact_links') or [tool['contact_link']]
    bodies = [body for body in geometry.bodies[drawing.WORKER] if body.link in links]
    if not bodies:
        raise ValueError('Closed-gripper feature is absent from the collision geometry')
    jaw = problem.names[drawing.WORKER][6]
    nominal = tool.get('geometry_source') == 'nominal'
    if nominal:
        tool['jaw_rad'] = float(geometry.joints[jaw].find('limit').get('upper'))
    teacher.nominal_jaws[jaw] = float(tool['jaw_rad'])
    # A registration can select a small surface patch but cannot invent a remote tip.
    frames = geometry.fk.frames(teacher.nominal_jaws)
    tool_frame = frames[drawing.WORKER + '_tool0']
    tip_clouds = tuple((body.world_visual(frames) - tool_frame[:3, 3]) @ tool_frame[:3, :3] for body in bodies)
    tool_cloud = np.concatenate(tip_clouds)
    if nominal:
        # The Robotiq insertion axis in this mounting is tool0 +Z.
        front = tool_cloud[tool_cloud[:, 2] >= tool_cloud[:, 2].max() - 1e-7]
        tool['tool0_point_m'] = ((front.min(axis=0) + front.max(axis=0)) / 2).tolist()
        tool['corners'] = {
            corner: dict(centered_carton_m=(signs * teacher.dimensions / 2).tolist())
            for corner, signs in CORNERS.items()
        }
    if not nominal and np.linalg.norm(tool_cloud - tool['tool0_point_m'], axis=1).min() > .015:
        raise ValueError('Measured contact point is not near the selected closed finger geometry')
    return tool_cloud, tip_clouds


LAYOUT_CONFIG = HERE / 'uwa_cell_description/config'
# The PRO layout the N100 snapshot was matched against before the 2026-12-08
# OAK4 remount changed the shared calibrated layout's physical geometry.
N100_MATCHED_LAYOUT = {
    'base_layout': 'cell_layout.yaml',
    'calibration_profile': 'calibration/hardware_20261130_pro_optics_v1/profile.json',
    'physical_geometry': 'calibration/pro_boards_20261130/offline_geometry.json',
}


def n100_matched_layout(output):
    """Write the previous N100-matched PRO layout with absolute references.

    ``load_layout`` resolves ``base_layout``, ``calibration_profile`` and
    ``physical_geometry`` against the directory of the referencing file. An
    absolute temporary copy can therefore live in the plan output and be read
    back unchanged, without editing the shared calibrated cell layout.
    """
    config = LAYOUT_CONFIG
    paths = {key: str((config / name).resolve()) for key, name in N100_MATCHED_LAYOUT.items()}
    for key in ('base_layout', 'calibration_profile', 'physical_geometry'):
        if not Path(paths[key]).is_file():
            raise ValueError(f'The N100-matched layout is missing its {key}')
    path = Path(output) / 'n100-matched-layout.yaml'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('# Generated for an exact-hash snapshot match; do not edit.\n'
                    + yaml.safe_dump(paths, sort_keys=False))
    return path


def support_footprint(outer, poses, allowance=.003):
    """Support envelope under every possible carton pose below the held rim."""
    base = corners(outer / 2)
    base = base[base[:, 2] < 0.]
    footprint = np.concatenate([base @ pose[:3, :3].T + pose[:3, 3] for pose in poses])
    low, high = footprint.min(axis=0) - allowance, footprint.max(axis=0) + allowance
    low[2] = -np.inf
    return low, high


def holder_grip_center(problem, start, offsets, holders):
    """Carton pose from the two right holders, widening only on a real disagreement.

    Returns ``(center, offsets, stationary_poses, grip_error)``. ``stationary_poses``
    stays empty when the strict 0.10 mm / 1 mrad repeat pose holds, so the normal
    corner route keeps its single audited carton pose. On a holder disagreement
    outside that bound the mean pilot grip is used and every collision is checked
    against the mean pose plus both individual right-holder estimates.
    """
    try:
        center = drawing.measured_repeat_pose(problem, start, offsets)
    except ValueError:
        from carton_sync_geometry import fit_pilot_grip

        measured = tuple(problem.chains[arm].forward(start) @ np.linalg.inv(offsets[arm])
                         for arm in holders)
        center, bound_offsets, grip_error = fit_pilot_grip(problem, start, offsets)
        return center, bound_offsets, (center, *measured), grip_error
    return center, offsets, (), None


def build_scene(output, reference, tool, speed_percent, *, lift=None, snapshot=None, repeat=None,
                layout_path=None, supported_preview=False):
    proof, archived, reference_sha256 = load_reference(reference)
    cfg_dir = HERE / 'uwa_cell_motion/config'
    cfg = drawing.config(cfg_dir / 'hardware_carton_supported_trend.yaml')
    inventory = HERE / 'config/hardware_inventory.yaml'
    task_cfg = yaml.safe_load((HERE / 'uwa_cell_tasks/config/carton_drawing_1to1_left_rear.yaml').read_text())
    problem = drawing.lightweight_hardware_problem(output / 'model', cfg, inventory, layout_path)
    identity = model_identity(problem)
    matched_layout = None
    observed = None
    if snapshot is not None:
        data = json.loads(snapshot.read_bytes())
        observed = data.get('snapshot', data)
        if observed.get('model_identity') != identity and layout_path is None:
            # Only an exact hash match may replace the calibrated layout. Any
            # near miss keeps the hard snapshot/model mismatch error.
            fallback = n100_matched_layout(output)
            candidate = drawing.lightweight_hardware_problem(
                output / 'model-n100-matched', drawing.config(cfg_dir / 'hardware_carton_supported_trend.yaml'),
                inventory, fallback)
            candidate_identity = model_identity(candidate)
            if candidate_identity == observed.get('model_identity'):
                problem, identity = candidate, candidate_identity
                matched_layout = dict(
                    layout=str(fallback), layout_sha256=drawing.sha256_file(fallback),
                    physical_geometry=str((LAYOUT_CONFIG / N100_MATCHED_LAYOUT['physical_geometry']).resolve()),
                    physical_geometry_sha256=drawing.sha256_file(
                        LAYOUT_CONFIG / N100_MATCHED_LAYOUT['physical_geometry']),
                    calibration_profile=str(
                        (LAYOUT_CONFIG / N100_MATCHED_LAYOUT['calibration_profile']).resolve()),
                    model_identity=candidate_identity)
        if observed.get('model_identity') != identity:
            raise ValueError('Snapshot and local cell model differ')
    obstacles = drawing.right_table_mount_obstacles(problem.original_description)
    problem.description = drawing.append_obstacle_boxes(problem.description, obstacles, inertial=False)
    problem.original_description = drawing.append_obstacle_boxes(
        problem.original_description, obstacles, inertial=False)
    problem.spheres = drawing.SphereModel(problem.description, problem.names, problem.cfg['sphere_spacing_m'])
    problem.chains = {arm: drawing.Chain(problem.original_description, 'world', arm + '_tool0')
                      for arm in drawing.ROBOT_IDS}
    problem.collision = _load_collision(problem.description, problem, output / 'environment')
    asset = HERE / 'uwa_cell_description/assets/carton_avocado_v1'
    measure = json.loads((asset / 'physical_dimensions.json').read_bytes())
    manifest = json.loads((asset / 'asset.json').read_bytes())
    outer = np.array([measure['length_m'], max(measure['width_range_m']), max(measure['rim_height_range_m'])])
    dims = outer.copy()
    dims[1] = np.mean(measure['width_range_m'])
    shapes = drawing.carton_shapes(
        dict(mesh_file=asset / manifest['visual_mesh'], manifest=manifest), output / 'carton-shapes',
        task_cfg['wall_thickness_m'], dimensions_m=outer.tolist(),
        origin_offset_m=(0., (dims[1] - outer[1]) / 2, 0.))
    triangles = np.vstack([np.array(s['vertices'])[s['triangles']] for s in shapes]) - dims / 2
    shell_boxes = [dict(lo=np.min(s['vertices'], axis=0).tolist(),
                        hi=np.max(s['vertices'], axis=0).tolist()) for s in shapes]
    held = drawing.build_held_fcl_model(problem, shapes, obstacles, output / 'held', physical=True)
    grip_options = {}
    if supported_preview or observed is not None:
        # The wider measured grip bound only permits binding at all; an exact
        # hash-verified cell model and both holder poses are still checked, and
        # build_scene narrows the carton pose again below.
        from carton_sync_geometry import MEASURED_GRIP_LIMITS

        grip_options['measured_grip_limits'] = MEASURED_GRIP_LIMITS
    bound = drawing.load_bound_held_run(
        lift, problem, snapshot_file=snapshot, repeat_from=repeat, dimensions=dims,
        allow_repeat_replan=True, **grip_options) if lift else None
    stationary_poses = ()
    support_bounds = None
    if bound:
        start = dict(bound['start_q'])
        if observed is not None:
            from prepare_carton_drawing_1to1_review import extract_live_positions

            # The shared loader may snap a reusable drawing start to the
            # archived entry. Corners are freshly planned from measured joints.
            start.update(extract_live_positions({'snapshot': observed}))
        center = bound['T_world_held_corner'].copy()
        center[:3, 3] += center[:3, :3] @ (dims / 2)
        offsets = bound['grasp_offsets']
        if offsets is None:
            lift_record = drawing.load_bound_held_run(lift, problem) if observed is not None else bound
            if lift_record['metadata'] != bound['metadata']:
                raise ValueError('The held-carton lift evidence changed during start binding.')
            offsets = {arm: np.linalg.solve(center, problem.chains[arm].forward(lift_record['start_q']))
                       for arm in drawing.HOLDERS}
        binding = dict(bound['metadata'])

        def holder_estimates(measured_offsets):
            # Each right holder implies its own carton pose from measured joints.
            return tuple(problem.chains[arm].forward(start) @ np.linalg.inv(measured_offsets[arm])
                         for arm in drawing.HOLDERS)

        if supported_preview:
            from carton_sync_geometry import fit_pilot_grip

            measured = holder_estimates(offsets)
            center, offsets, grip_error = fit_pilot_grip(problem, start, offsets)
            stationary_poses = (center, *measured)
            support_bounds = support_footprint(outer, stationary_poses)
        elif observed is not None:
            center, offsets, stationary_poses, grip_error = holder_grip_center(
                problem, start, offsets, drawing.HOLDERS)
            if stationary_poses:
                # The support envelope belongs to --supported-preview only;
                # installing it here would fence the worker arm out of the
                # whole area below the held carton.
                binding['measured_holder_grip_error'] = grip_error
                binding['measured_holder_grip_fallback'] = 'mean_and_both_right_holder_poses'
        jaws = bound['nominal_jaws']
        if observed is not None:
            corner = center.copy()
            corner[:3, 3] -= center[:3, :3] @ (dims / 2)
            binding.update(snapshot_sha256=drawing.sha256_file(snapshot), corner_start='measured_four_arm',
                           T_world_held_corner=corner.tolist())
            if supported_preview:
                binding['measured_holder_grip_error'] = grip_error
        if matched_layout is not None:
            binding['matched_layout_geometry'] = matched_layout
    else:
        start = archived['approach_y_max']['start']
        offsets = {arm: np.asarray(raw) for arm, raw in proof['grasp_offsets'].items()}
        center = problem.chains[drawing.HOLDERS[0]].forward(start) @ np.linalg.inv(offsets[drawing.HOLDERS[0]])
        binding = proof['bound_held_run']
        lift_proof = Path(binding['run_dir']) / 'plan/weigh-plan/proof.json'
        if drawing.sha256_file(lift_proof) != binding['weigh_proof_sha256']:
            raise ValueError('Archived weigh-lift proof changed')
        jaws = json.loads(lift_proof.read_bytes())['nominal_contact_joints']
        if matched_layout is not None:
            binding = dict(binding, matched_layout_geometry=matched_layout)
    teacher = drawing.Measured1to1Teacher(
        problem, held, dims, triangles, center, start,
        {arm: np.eye(4) for arm in drawing.ROBOT_IDS}, offsets, [], jaws, held_above_table=True)
    teacher.speed_percent = speed_percent
    tool_cloud, tip_clouds = (_closed_scene(teacher, tool, output / 'closed-held')
                              if tool['kind'] == 'closed_gripper' else (None, ()))
    if tool_cloud is not None:
        for corner, measurement in tool['corners'].items():
            if np.linalg.norm(np.asarray(measurement['centered_carton_m']) - CORNERS[corner] * dims / 2) > .01:
                raise ValueError(f'{corner}: measured point is outside the supported asset corner')
    limits = drawing.drawing_limits(speed_percent)
    envelope = drawing.drawing_envelope(problem, drawing.ROBOT_IDS, speed_percent)
    return SimpleNamespace(teacher=teacher, proof=proof, archived=archived, reference_sha256=reference_sha256,
                           start=start, center=center, outer=outer, limits=limits, envelope=envelope,
                           tool=tool, tool_cloud=tool_cloud, identity=identity, binding=binding, bound=bound,
                           shell_boxes=shell_boxes, stationary_poses=stationary_poses, support_bounds=support_bounds,
                           tip_clouds=tip_clouds)


def apply_side_wall_recess(scene, recess):
    """Rebind the held model to an updated nominal location of its y_max wall."""
    delta = -recess * scene.center[:3, 1]
    center = scene.center.copy()
    center[:3, 3] += delta
    alternatives = []
    for original in scene.stationary_poses[1:]:
        shifted = original.copy()
        shifted[:3, 3] += delta
        alternatives.append(shifted)
    scene.stationary_poses = (center, *alternatives)
    scene.center = center
    scene.teacher.initial = center
    for arm in drawing.HOLDERS:
        scene.teacher.offsets[arm] = np.linalg.solve(center, scene.teacher.problem.chains[arm].forward(scene.start))
    scene.binding.update(nominal_side_wall_recess_m=recess,
                         T_world_held_corner=(center @ scene.teacher.inv_center).tolist())


def bind_carton_observation(scene, observation):
    """Bind a measured world carton pose to the two currently held grips."""
    center = np.asarray(observation['T_world_carton_center'], dtype=float)
    if (center.shape != (4, 4) or not np.isfinite(center).all()
            or not np.array_equal(center[3], [0., 0., 0., 1.])
            or not np.allclose(center[:3, :3].T @ center[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(center[:3, :3]), 1., atol=1e-6)):
        raise ValueError('Expected a rigid carton-center transform in world coordinates')
    correction = center @ np.linalg.inv(scene.center)
    scene.stationary_poses = (center, *(correction @ pose for pose in scene.stationary_poses[1:]))
    scene.center = scene.teacher.initial = center
    for arm in drawing.HOLDERS:
        scene.teacher.offsets[arm] = np.linalg.solve(center, scene.teacher.problem.chains[arm].forward(scene.start))
    scene.binding.update(carton_pose_observation=observation,
                         T_world_held_corner=(center @ scene.teacher.inv_center).tolist())


def approach_directions(signs):
    """Use incident face normals and their diagonals, without world-frame assumptions."""
    for size in (1, 2, 3):
        for axes in combinations(range(3), size):
            axis = np.zeros(3)
            axis[list(axes)] = signs[list(axes)]
            yield axis / np.linalg.norm(axis)


def approach_rotation(inward, roll):
    helper = np.eye(3)[np.argmin(np.abs(inward))]
    x = np.cross(helper, inward)
    x /= np.linalg.norm(x)
    base = np.column_stack((x, np.cross(inward, x), inward))
    return base @ Rotation.from_rotvec(np.array([0., 0., roll])).as_matrix()


def point_for_tool(rotation, point, offset):
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = point - rotation @ offset
    return pose


def first_surface(triangles, corner, outward):
    # A short ray is sufficient near a vertex and avoids opposite walls.
    origin = corner + .025 * outward
    ray = -outward
    a = triangles[:, 0]
    edges = triangles[:, 1:] - a[:, None]
    cross = np.cross(ray, edges[:, 1])
    det = np.einsum('ij,ij->i', edges[:, 0], cross)
    live = np.abs(det) > 1e-12
    inverse = np.divide(1., det, out=np.zeros_like(det), where=live)
    d = origin - a
    u = inverse * np.einsum('ij,ij->i', d, cross)
    q = np.cross(d, edges[:, 0])
    v = inverse * (q @ ray)
    t = inverse * np.einsum('ij,ij->i', edges[:, 1], q)
    hits = t[live & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t >= 0)]
    if not len(hits) or hits.min() > .035:
        return None
    return origin + hits.min() * ray


def overlap_radius(cloud, half, corner):
    """Conservative maximum distance for an AABB overlap with the carton envelope."""
    lo, hi = np.maximum(cloud.min(axis=0), -half), np.minimum(cloud.max(axis=0), half)
    if np.any(lo > hi):
        return None
    return float(np.linalg.norm(corners((hi - lo) / 2) + (lo + hi) / 2 - corner, axis=1).max())


def clip_contact_cloud(cloud, edges, axis, plane):
    """Clip the fingertip convex hull to the carton half-space along the probe axis."""
    projections = cloud @ axis - plane
    inside = projections <= 0.
    a, b = edges[inside[edges[:, 0]] != inside[edges[:, 1]]].T
    fractions = projections[a] / (projections[a] - projections[b])
    return np.concatenate((cloud[inside], cloud[a] + fractions[:, None] * (cloud[b] - cloud[a])))


BOX_EDGES = np.array([(i, j) for i, j in combinations(range(8), 2) if (i ^ j).bit_count() == 1])
BOX_NORMALS = np.vstack((np.eye(3), -np.eye(3)))


def segment_vertices(vertices, edges, normals, bounds):
    """Endpoints of convex-polyhedron edge intervals inside the given planes."""
    start, end = vertices[edges].transpose(1, 0, 2)
    delta = end - start
    remaining = bounds - start @ normals.T
    slope = delta @ normals.T
    parallel = abs(slope) <= 1e-12
    fractions = np.divide(remaining, slope, out=np.zeros_like(slope), where=~parallel)
    first = np.maximum(0., np.where(slope < -1e-12, fractions, -np.inf).max(axis=1))
    last = np.minimum(1., np.where(slope > 1e-12, fractions, np.inf).min(axis=1))
    valid = (first <= last) & ~np.any(parallel & (remaining < -1e-12), axis=1)
    return np.concatenate((start[valid] + delta[valid] * first[valid, None],
                           start[valid] + delta[valid] * last[valid, None]))


def hull_box_vertices(cloud, edges, equations, rotation, translation, low, high):
    """Vertex candidates of one fingertip hull intersected with a carton shell box."""
    points = cloud @ rotation.T + translation
    box = corners((high - low) / 2) + (low + high) / 2
    normals = equations[:, :3] @ rotation.T
    bounds = normals @ translation - equations[:, 3]
    return np.concatenate((segment_vertices(points, edges, BOX_NORMALS, np.r_[high, -low]),
                           segment_vertices(box, BOX_EDGES, normals, bounds)))


def probe_envelope(scene, speed):
    point = scene.tool['tool0_point_m']
    return MotionEnvelope(scene.teacher.problem.original_description,
                          {drawing.WORKER: [dict(frame=drawing.WORKER + '_tool0', offset_m=point)]},
                          scene.limits['joint_rad_s'], min(scene.limits['tcp_m_s'], speed))
