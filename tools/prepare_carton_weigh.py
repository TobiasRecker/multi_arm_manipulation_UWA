#!/usr/bin/env python3
"""File-only two-arm vertical lift. No ROS node, device connection or safety changes."""
import argparse
import itertools
import copy
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.interpolate import BPoly
from uwa_cell_calibration.model import CollisionModel, set_origin
from uwa_cell_control.view_geometry import origin
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_motion.common import dump, joint_names
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_motion.carton_paths import cartesian_entry, evaluate, quintic
from uwa_cell_tasks.reviewed_carton import (speed_envelope, retime, prove_group, write_bundle,
    preview_model, file_hash, check_boundaries)
from uwa_cell_tasks.timing import interpolation_peaks
from prepare_carton_open_entry import shell_boxes

REPO = Path(__file__).resolve().parents[1]
ARMS = ('right_front', 'right_rear')
HEIGHT = .020
LIFT_JOINT = 'weigh_carton_vertical'
SUPPORT_POSE_TOLERANCE_M = .001
SHELL_PADDING_M = .005
BOX_FACES = ((0,1,3,2), (4,5,7,6), (0,1,5,4), (2,3,7,6), (0,2,6,4), (1,3,7,5))


def thin_marker_offset(marker_top, size, table_top, shell_padding):
    """Qualify only thin marker plates mounted flush with their local table."""
    normal = table_top[:3, 2]
    if not np.allclose(marker_top[:3, 2], normal, rtol=0., atol=1e-8) or size[2] > shell_padding:
        return None
    offset = float((marker_top[:3, 3] - table_top[:3, 3]) @ normal)
    return max(0., offset) if -1e-8 <= offset <= shell_padding + 1e-9 else None


def clip_face(face, axis, bound, sign):
    """Clip a face to one side of the supporting rectangle."""
    clipped = []
    for a, b in zip(face, face[1:] + face[:1]):
        da, db = sign * (a[axis] - bound), sign * (b[axis] - bound)
        if da <= 0:
            clipped.append(a)
        if (da < 0 < db) or (db < 0 < da):
            clipped.append(a + (b - a) * (da / (da - db)))
    return clipped


def minimum_support_clearance(faces, top, half_size):
    """Lowest signed distance above the part of the surface under the carton.

    Project along the vertical lift axis. The footprint stays fixed during the
    lift even when the support is tilted, and signed distance increases by
    lift travel times the vertical component of that support's normal.
    """
    up = top[2, :3]
    bottom = float('inf')
    for face in faces:
        local = (face - top[:3, 3]) @ top[:3, :3]
        local[:, :2] -= local[:, 2, None] * (up[:2] / up[2])
        clipped = list(local)
        for axis, half in enumerate(half_size):
            clipped = clip_face(clipped, axis, half, 1)
            clipped = clip_face(clipped, axis, -half, -1)
        bottom = min(bottom, min((point[2] for point in clipped), default=float('inf')))
    return bottom


def support_boxes(description):
    root = ET.fromstring(description)
    for side in ('left','right'):
        table_top = None
        for role in ('table', 'charuco'):
            name = f'{side}_{role}_plate'
            link = root.find(f"link[@name='{name}']")
            collisions = [] if link is None else link.findall('collision')
            if len(collisions) != 1 or (box := collisions[0].find('geometry/box')) is None:
                continue
            size = np.fromstring(box.get('size'), sep=' ')
            top = Chain(description, 'world', name).forward({}) @ origin(collisions[0].find('origin'))
            top[:3, 3] += top[:3, 2] * size[2] / 2
            if top[2, 2] <= 1e-8:
                continue  # Keep full collision checking for non-separating surfaces.
            if role == 'table':
                table_top = top
                offset = 0.
            else:
                if table_top is None or (offset := thin_marker_offset(top, size, table_top, SHELL_PADDING_M)) is None:
                    continue
            yield name, top, size[:2] / 2, offset


def separating_supports(description, pose, scene, boxes):
    def world(vertices):
        return np.asarray(vertices) @ pose[:3, :3].T + pose[:3, 3]

    skin = [face for shape in scene['shapes'] for face in world(shape['vertices'])[np.asarray(shape['triangles'])]]
    box_vertices = [world(list(itertools.product(*zip(box['lo'], box['hi'])))) for box in boxes]
    shell = [vertices[list(face)] for vertices in box_vertices for face in BOX_FACES]
    result = {}
    for name, top, half_size, marker_offset in support_boxes(description):
        physical_clearance = minimum_support_clearance(skin, top, half_size)
        shell_clearance = minimum_support_clearance(shell, top, half_size)
        if physical_clearance < -SUPPORT_POSE_TOLERANCE_M - marker_offset:
            raise ValueError(f'Carton penetrates {name} by {-physical_clearance * 1e3:.2f} mm at the measured pose')
        if min(physical_clearance, shell_clearance) > 1e-9:
            continue
        up = top[2, 2]
        release = dict(shell=max(0., -shell_clearance / up), physical=max(0., -physical_clearance / up))
        if max(release.values()) + 1e-9 >= HEIGHT:
            raise ValueError(f'The {HEIGHT * 1e3:g} mm lift does not clear {name}')
        result[name] = dict(normal=top[:3, 2].tolist(), release_lift_m=release,
                            initial_shell_clearance_m=shell_clearance if np.isfinite(shell_clearance) else None,
                            initial_physical_clearance_m=physical_clearance if np.isfinite(physical_clearance) else None)
    return result


def moving_carton(problem, pose, scene, directory, *, physical=False):
    """Nominal grasp geometry, separate from the unchanged full-opening cell proof."""
    root = ET.fromstring(problem.description)
    original = ET.fromstring(problem.original_description)
    for link in root.findall('link'):
        if any(link.get('name').startswith(arm+'_robotiq_85_') for arm in ARMS):
            for collision in list(link.findall('collision')):link.remove(collision)
            for collision in original.find("link[@name='%s']" % link.get('name')).findall('collision'):
                link.append(copy.deepcopy(collision))
    body = ET.SubElement(root, 'link', name='weigh_carton')
    boxes = shell_boxes(scene)
    if physical:
        from urllib.parse import urlsplit, unquote
        for shape in scene['shapes']:
            uri=urlsplit(shape['uri'])
            if uri.scheme!='file' or uri.netloc or file_hash(Path(unquote(uri.path)))!=shape['sha256']:
                raise ValueError('Physical contact skin must match the bound carton mesh')
            collision=ET.SubElement(body,'collision')
            ET.SubElement(ET.SubElement(collision,'geometry'),'mesh',filename=shape['uri'])
    else:
        for box in boxes:
            lo, hi = np.asarray(box['lo']), np.asarray(box['hi'])
            collision = ET.SubElement(body, 'collision')
            ET.SubElement(collision, 'origin', xyz=' '.join(map(str, (lo+hi)/2)))
            ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=' '.join(map(str, hi-lo)))
    joint = ET.SubElement(root, 'joint', name=LIFT_JOINT, type='prismatic')
    ET.SubElement(joint, 'parent', link='world'); ET.SubElement(joint, 'child', link='weigh_carton')
    set_origin(joint, pose)
    ET.SubElement(joint, 'axis', xyz=' '.join(map(str, pose[:3,:3].T @ [0.,0.,1.])))
    ET.SubElement(joint, 'limit', lower='0', upper=str(HEIGHT), effort='1', velocity='1')
    model = CollisionModel(ET.tostring(root, encoding='unicode'), directory)
    model.bounds[LIFT_JOINT] = (0., HEIGHT)
    srdf = ET.fromstring((problem.directory/'moveit/robot.srdf').read_text())
    for item in srdf.findall('disable_collisions'):
        model.scene.allowed_collision_matrix.set_entry(item.get('link1'), item.get('link2'), True)
    for arm in ARMS:
        for side in ('left','right'):
            model.scene.allowed_collision_matrix.set_entry('weigh_carton', arm+f'_robotiq_85_{side}_finger_tip_link', True)
    return model


def set_support_contact(model, supports, height, surface):
    for name, support in supports.items():
        clearance = support[f'initial_{surface}_clearance_m']
        enabled = clearance is not None and clearance <= 1e-9 and height <= support['release_lift_m'][surface] + 1e-9
        model.scene.allowed_collision_matrix.set_entry('weigh_carton', name, enabled)


def nominal_pad_contact(model,problem,start,supports, *, surface='shell'):
    """Find the first modeled pad/wall contact, never close through the object.

    The primary cell proof still contains every opening. This auxiliary grasp
    scene describes the nominal contact constraint, not a measured jaw angle.
    """
    state=dict(start);result={}
    set_support_contact(model, supports or {}, 0., surface)
    for arm in ARMS:
        tips=[arm+f'_robotiq_85_{side}_finger_tip_link' for side in ('left','right')]
        for tip in tips:model.scene.allowed_collision_matrix.set_entry('weigh_carton',tip,False)
        joint=problem.names[arm][6];lo,hi=model.bounds[joint]
        state[joint]=lo
        if not model.check(state)[0]:raise ValueError(arm+': open grasp scene already collides')
        bracket=None
        previous=lo
        for value in np.linspace(lo,hi,81)[1:]:
            state[joint]=float(value)
            if not model.check(state)[0]:bracket=(previous,float(value));break
            previous=float(value)
        if bracket is None:raise ValueError(arm+': no modeled pad contact on carton')
        lo,hi=bracket
        for _ in range(20):
            mid=(lo+hi)/2;state[joint]=mid
            if model.check(state)[0]:lo=mid
            else:hi=mid
        state[joint]=hi
        for tip in tips:model.scene.allowed_collision_matrix.set_entry('weigh_carton',tip,True)
        if not model.check(state)[0]:
            model.check(state,contacts=True)
            raise ValueError(arm+': first modeled closing contact is not confined to the fingertip pads')
        result[joint]=hi
    return result


def shared_trajectories(problem, start, joint_cap, tcp_cap):
    problem.chains = {arm: Chain(problem.original_description, 'world', arm+'_tool0') for arm in ARMS}
    segments, targets = {}, {}
    for arm in ARMS:
        target = problem.chains[arm].forward(start); targets[arm] = target
        down = cartesian_entry(problem, arm, start, target, [start[j] for j in joint_names(arm)], HEIGHT)
        segments[arm] = dict(down, positions=down['positions'][::-1])
    envelope = speed_envelope(problem, ARMS, joint_cap, tcp_cap)
    u = np.linspace(0,1,201)
    duration = max(.01, *(float(abs(evaluate(s,u,1)).max())/joint_cap for s in segments.values()),
                   *(float(np.sqrt(abs(evaluate(s,u,2)).max()/problem.cfg['acceleration_limit_rad_s2'])) for s in segments.values()))
    # One shared time law, scaled only to meet the existing joint/TCP/acceleration bounds.
    for _ in range(8):
        trajectories = {}
        needed = duration
        for arm, segment in segments.items():
            q, v, a = (evaluate(segment,u,d) for d in range(3))
            points = [dict(time=round(float(t*duration)*1e9)/1e9, positions=x.tolist(),
                velocities=(y/duration).tolist(), accelerations=(z/duration**2).tolist()) for t,x,y,z in zip(u,q,v,a)]
            trajectory = retime(dict(points=points, waypoints=segment['positions']), arm, envelope)
            needed = max(needed, trajectory['duration_s'], trajectory['duration_s']*
                np.sqrt(float(interpolation_peaks(trajectory,2).max())/problem.cfg['acceleration_limit_rad_s2']))
            trajectories[arm] = trajectory
        if needed <= duration*(1+1e-10):
            if len({t['duration_s'] for t in trajectories.values()}) != 1:
                raise ValueError('Weigh lift lost its shared time law')
            return trajectories, segments, targets, duration
        duration = needed
    raise ValueError('Unable to represent the shared bounded lift')


def prepare(plan, output, *, base_problem=None):
    output.mkdir(parents=True, exist_ok=False)
    evidence = json.loads((plan/'high-plan/evidence.json').read_text())
    entry = json.loads((plan/'entry-plan/result.json').read_text())
    if not entry.get('success') or entry.get('phase') != 'OFFLINE_OPEN_ENTRY_GEOMETRY_VALID':
        raise ValueError('Complete checked entry required before the lift')
    start = entry['final_positions']
    problem = copy.copy(base_problem) if base_problem is not None else HardwareProblem(output/'model', evidence['configuration'], REPO/'config/hardware_inventory.yaml')
    entry_bundle = json.loads((plan/'review-entry.json').read_text())
    joint_cap, tcp_cap = entry_bundle['joint_limit_rad_s'], entry_bundle['tcp_limit_m_s']
    binding = json.loads(Path(evidence['inputs']['object_pose']['path']).read_text())
    pose = np.asarray(binding['world_object_by_arm'][ARMS[0]])
    if not all(np.allclose(pose, value, atol=1e-8,rtol=0) for value in binding['world_object_by_arm'].values()):
        raise ValueError('One common carton pose required')
    scene = json.loads(Path(evidence['inputs']['contact_scene']['path']).read_text())
    trajectories, segments, targets, duration = shared_trajectories(problem,start,joint_cap,tcp_cap)
    proof, error = prove_group(problem,start,trajectories,joint_cap)
    if error: raise ValueError('Joint lift primary cell proof: '+error)
    supports = separating_supports(problem.original_description, pose, scene, shell_boxes(scene))
    model = moving_carton(problem,pose,scene,output/'carton-scene')
    design=json.loads(Path(evidence['inputs']['contact_design']['path']).read_text())['candidate']
    physical=None
    if design.get('contact_model')=='physical_skin_and_outer_hull':
        physical=moving_carton(problem,pose,scene,output/'physical-contact',physical=True)
        for link in ET.fromstring(problem.original_description).findall('link'):
            if any(link.get('name').startswith(arm+'_robotiq_85_') for arm in ARMS):
                model.scene.allowed_collision_matrix.set_entry('weigh_carton',link.get('name'),True)
    grasp_joints=nominal_pad_contact(physical if physical is not None else model, problem, start, supports,
                                    surface='physical' if physical is not None else 'shell')
    maxima = {arm: dict(position_m=0.,angle_rad=0.) for arm in ARMS}
    polynomials = {arm:BPoly.from_derivatives([p['time'] for p in t['points']],
        [[p['positions'],p['velocities'],p['accelerations']] for p in t['points']])
        for arm,t in trajectories.items()}
    duration = trajectories[ARMS[0]]['duration_s']
    for phase in np.linspace(0,1,257):
        height = HEIGHT*float(quintic(phase)); state = dict(start,**grasp_joints)
        for arm in ARMS: state.update(zip(joint_names(arm), polynomials[arm](phase*duration)))
        for arm in ARMS:
            actual = problem.chains[arm].forward(state); wanted = targets[arm].copy(); wanted[2,3] += height
            pe = float(np.linalg.norm(actual[:3,3]-wanted[:3,3]))
            re = float(Rotation.from_matrix(actual[:3,:3]@wanted[:3,:3].T).magnitude())
            maxima[arm]['position_m'] = max(maxima[arm]['position_m'],pe)
            maxima[arm]['angle_rad'] = max(maxima[arm]['angle_rad'],re)
            if pe>1e-4 or re>1e-3: raise ValueError('Shared carton/tool lift pose error')
        # Only the explicitly intended separating support contact is admitted.
        set_support_contact(model, supports, height, 'shell')
        if physical is not None:
            set_support_contact(physical, supports, height, 'physical')
        if not model.check(dict(state, **{LIFT_JOINT:height}))[0]:
            model.check(dict(state, **{LIFT_JOINT:height}), contacts=True)
            raise ValueError(f'Moving carton collision at lift progress {phase:.6f}')
        if physical is not None and not physical.check(dict(state, **{LIFT_JOINT:height}))[0]:
            physical.check(dict(state, **{LIFT_JOINT:height}),contacts=True)
            raise ValueError(f'Physical carton skin collision outside holder pads at lift progress {phase:.6f}')
    end = dict(start)
    for arm,t in trajectories.items(): end.update(zip(joint_names(arm),t['points'][-1]['positions']))
    sources = [plan/'entry-plan/result.json',plan/'review-entry.json',
        Path(evidence['inputs']['object_pose']['path']),Path(evidence['inputs']['contact_scene']['path']),
        Path(evidence['inputs']['contact_design']['path']),
        Path(__file__), REPO/'tools/prepare_carton_open_entry.py',
        REPO/'tools/carton_weigh_phase.py',REPO/'uwa_cell_tasks/uwa_cell_tasks/carton_weighing.py']
    report = dict(schema_version=1, success=True, phase='OFFLINE_WEIGH_LIFT_PREPARED',
        start=start,end=end,height_m=HEIGHT, duration_s=duration, robot_commands_sent=False,
        inputs={str(p.resolve()):file_hash(p) for p in sources},
        support=dict(links=supports, pose_tolerance_m=SUPPORT_POSE_TOLERANCE_M,
                     contact_policy='Separating vertical lift from each overlapping table or thin marker plate; other contacts checked by FCL'),
        joint_group_proof=proof, moving_carton_samples=257, tool_pose_error=maxima,
        nominal_contact_joints=grasp_joints,nominal_contact_is_measured_opening=False,
        contact_model='physical_skin_and_outer_hull' if physical is not None else 'outer_hull_nominal_pads',
        force_base_to_world={arm:Chain(problem.original_description,'world',arm+'_base').forward({})[:3,:3].tolist() for arm in ARMS},
        limits=['Sampled task-object/coupling geometry, not a proof of real pad contact or mechanical synchronization.',
                'Full-opening whole-cell and independent-progress interarm proof retained; common commanded time law.',
                ('Carton/gripper contact uses existing physical skin; outer hull checks wrists/cameras/arms/environment; only fingertips may touch the skin.'
                 if physical is not None else 'Carton/gripper scene uses first nominal pad contact on the existing design shell; jaw angle and wall thickness are not measured.'),
                'Jaw contact and wall thickness are modeled, not independently measured.'])
    dump(output/'proof.json',report)
    preview = preview_model(problem,output)
    carton = dict(world_pose=pose.tolist(),shell_boxes=shell_boxes(scene))
    groups = [dict(arms=list(ARMS),start=start,trajectories=trajectories,duration_s=trajectories[ARMS[0]]['duration_s'],proof=proof)]
    bundle = write_bundle(output/'review.json','weigh',problem,start,groups,[],output/'proof.json',preview,carton,joint_cap,tcp_cap,REPO/'tools')
    check_boundaries(bundle,start,end,list(ARMS))
    print(json.dumps(dict(success=True,output=str(output),duration_s=duration,height_m=HEIGHT)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,required=True); parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    try:
        prepare(args.plan.resolve(),args.output.resolve())
    except Exception as error:
        args.output.mkdir(parents=True,exist_ok=True)
        dump(args.output/'result.json',dict(success=False,phase='OFFLINE_WEIGH_LIFT_REJECTED',
            error=str(error),robot_commands_sent=False))
        raise
