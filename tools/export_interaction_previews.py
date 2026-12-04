#!/usr/bin/env python3
"""Export self-contained comparison viewers from the checked offline benchmark."""

import argparse
from base64 import b64encode
from functools import partial
from gzip import compress
import itertools
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.interpolate import BPoly

import compare_wood_frame_ik_sampling as wood
import plan_carton_drawing_1to1 as carton
from uwa_cell_motion.adaptive_ik import sample_adaptive_ik
from uwa_cell_tasks.wood_frame_viewer import _model, _phase_label, _table_boxes


REPO = Path(__file__).resolve().parents[1]
TASKS = REPO.parents[1] / 'setup/tasks'
BENCH = TASKS / 'carton-interaction-20261203'
TEMPLATE = Path(__file__).with_name('interaction_comparison_viewer.html')
CORNER_SIGNS = np.asarray(list(itertools.product((-1, 1), repeat=3)))
ARM_ORDER = list(carton.ROBOT_IDS)
CARTON_PHASES = {
    'present_z_min': 'Zur Unterseite drehen',
    'present_y_min': 'Zur Gegenseite drehen',
    'return_from_y_min': 'Von der Gegenseite zurückdrehen',
    'return_box': 'Karton wieder aufrichten',
}
WOOD_PHASES = {
    'carry': 'Querbalken gemeinsam tragen',
    'axial_feed_front_post_upper': 'Axialer Vorschub vorne oben',
}


def read(path):
    return json.loads(path.read_bytes())


def corners(pose, dimensions):
    return array(CORNER_SIGNS * (np.asarray(dimensions) / 2) @ pose[:3, :3].T + pose[:3, 3])


def array(values):
    return np.asarray(values).round(5).tolist()


def scene(model, start, posts=(), tables=None):
    return dict(
        armOrder=ARM_ORDER, radii=[array(model.radii[arm]) for arm in ARM_ORDER],
        tables=_table_boxes(model, start) if tables is None else tables,
        posts=[corners(np.asarray(post['pose']), post['size_m']) for post in posts],
    )


def frame(model, state, pose, dimensions, mount, tip, elbow):
    world, _ = model.planning_world(state)
    return [*(array(world[arm]) for arm in ARM_ORDER), corners(pose, dimensions),
            array(mount), array(tip), round(float(elbow), 5)]


def frames_at(duration, get_frame, *, minimum=12):
    return [get_frame(s) for s in np.linspace(0, 1, max(minimum, min(145, int(duration * 8) + 1)))]


def carton_variant(directory, model, dimensions, holder, tool, label, frame_cache, timing=None):
    directory = directory / 'hardware_0p1'
    proof = read(directory / 'proof.json')
    assert proof['success'] and not proof['executable'] and not proof['robot_commands_sent']
    names = [j for arm in ARM_ORDER for j in carton.joint_names(arm)]
    inverse = np.linalg.inv(proof['grasp_offsets'][carton.HOLDERS[0]])
    phases = []
    for item in proof['phases']:
        pid = item['id']
        path = directory / (pid + '.json')
        digest = carton.sha256_file(path)
        if digest != proof['controller_files'][pid]:
            raise ValueError(f'{pid}: controller file differs from the archived proof')
        phase = read(path)
        times, values = carton.phase_controller_arrays(phase, names)
        spline = BPoly.from_derivatives(times, values)
        duration = phase['duration_s'] if timing is None else timing[pid]

        def sample(progress):
            state = dict(phase['start'], **dict(zip(names, spline(progress * times[-1]), strict=True)))
            transform = tool.forward(state)
            tip = transform[:3, 3] + carton.PEN_LENGTH_M * transform[:3, 2]
            return frame(model, state, holder.forward(state) @ inverse, dimensions,
                         transform[:3, 3], tip, state['left_rear_elbow_joint'])

        key = (digest, tuple(inverse.flat))
        if key not in frame_cache:
            frame_cache[key] = frames_at(duration, sample)
        phases.append(dict(id=pid, label=CARTON_PHASES.get(pid, pid.replace('_', ' ')),
                           duration=duration, frames=frame_cache[key]))
    return dict(label=label, phases=phases)


def carton_scene():
    reference = TASKS / 'carton-drawing-repeat-20261203/offline-repeat'
    env = reference / 'model/env-moveit'
    original = (env / 'orig_robot.urdf').read_text()
    description = (env / 'robot.urdf').read_text()
    model = _model(description)
    holder = carton.Chain(original, 'world', 'right_front_tool0')
    tool = carton.Chain(original, 'world', 'left_rear_tool0')
    proof = read(reference / 'hardware_0p1/proof.json')
    comparison_dir = BENCH / 'shifted-titanpc/output/paths'
    comparison = read(comparison_dir / 'comparison.json')
    create = partial(carton_variant, model=model, dimensions=proof['measured_carton']['dimensions_nominal_m'],
                     holder=holder, tool=tool, frame_cache={})
    variants = [
        create(reference, label='Originalbahn · neu getaktet', timing=comparison['retimed']['phase_duration_s']),
        create(BENCH / 'fixed-confirmation', label='Neue Bahn · feste Kartonposen'),
        create(comparison_dir / 'shifted', label='Neue Bahn · Unterseite −30 mm in Welt-Y'),
        create(reference, label='Archivierte Wiederholung'),
    ]
    start = read(reference / 'hardware_0p1/approach_y_max.json')['start']
    tables = _table_boxes(model, start)
    for obstacle in proof['task_obstacles']:
        tables.append(list(itertools.product(*zip(obstacle['lo_m'], obstacle['hi_m'], strict=True))))
    return dict(scene(model, start, tables=tables), title='Gehaltenen Karton drehen und zeichnen',
                note='26 Phasen · 0,1 rad/s · virtuelle Stiftspitze',
                kind='carton', variants=variants, focus='present_z_min', speed=10)


def wood_scene():
    directory = TASKS / 'wood_frame_20261125/browser-versetzt'
    plan, description, layout, _ = wood.load_recording(directory)
    evidence = read(BENCH / 'adaptive-ik/wood-frame.json')
    if plan['sha256'] != evidence['plan_sha256']:
        raise ValueError('Wood-frame benchmark uses a different archive')
    scene_data = wood.model_scene(plan['scene'])
    labels = {p['id']: p['id'].replace('_', ' ') for p in scene_data['screws']}
    original_phases = []
    variations = {mode: [] for mode in ('fixed', 'adaptive')}

    with TemporaryDirectory(prefix='wood-frame-preview-') as temp:
        model = wood.WoodModel(Path(temp), description, layout, scene_data)
        drawing_model = _model(description)
        dimensions = scene_data['beam']['size_m']
        for entry in plan['phases']:
            pid = entry['id']
            label = WOOD_PHASES.get(pid) or _phase_label(entry, {'label': labels[entry['screw_id']]}
                                                       if 'screw_id' in entry else None)
            times = np.asarray(entry['time_s'])
            rows = np.asarray(entry['positions'])
            derivatives = np.stack((rows, entry['velocities'], entry['accelerations']), axis=1)
            archived = BPoly.from_derivatives(times, derivatives)
            source_poses = np.asarray(entry['beam_poses'])
            fingers = entry['gripper_positions']

            def make_frame(q, finger, beam):
                state = model.state(q, finger)
                tool = model.chains[model.worker].forward(state)
                return frame(drawing_model, state, beam, dimensions, tool[:3, 3],
                             (tool @ model.tip)[:3, 3], q[model.slices[model.worker][2]])

            def sample(s):
                t = s * times[-1]
                # Workpiece orientation is constant within each archived phase.
                beam = source_poses[0].copy()
                beam[:3, 3] = [np.interp(t, times, source_poses[:, i, 3]) for i in range(3)]
                if not np.allclose(source_poses[[0, -1], :3, :3], beam[:3, :3], atol=1e-7, rtol=0.0):
                    index = min(int(np.searchsorted(times, t, side='left')), len(times) - 1)
                    beam[:3, :3] = source_poses[index, :3, :3]
                return make_frame(archived(t), np.interp(t, times, fingers), beam)

            origin = dict(id=pid, label=label, duration=float(times[-1]),
                          frames=frames_at(times[-1], sample))
            original_phases.append(origin)
            if pid not in wood.FIXED_KNOTS:
                for variant in variations.values():
                    variant.append(origin)
                continue

            phase = wood.RecordedWoodPhase(model, entry, plan['grasp']['object_to_tcp'])
            for mode, variant in variations.items():
                samples = (phase.fixed(wood.FIXED_KNOTS[pid]) if mode == 'fixed' else
                           sample_adaptive_ik(phase.start, phase.solve, phase.tangent, phase.accepts_interpolation))
                data = [phase.row(s, q) for s, q in zip(samples.progress, samples.joints, strict=True)]
                data[0], data[-1] = phase.begin.copy(), phase.end.copy()
                timeline, _, spline, _ = wood.controller_spline(np.asarray(data).tolist(), samples.progress,
                                                               evidence['joint_limits'], pid)
                audit = evidence['phases'][pid][mode]
                if not np.isclose(timeline[-1], audit['duration_s'], rtol=0, atol=1e-8) or samples.ik_calls != audit['ik_requests']:
                    raise ValueError(f'{pid} {mode}: regenerated controller differs from the benchmark')

                def regenerated(s):
                    q = spline(s * timeline[-1])
                    state = model.state(q, phase.finger)
                    beam = (model.chains[wood.HOLDERS[0]].forward(state) @ phase.inverse[wood.HOLDERS[0]]
                            if phase.carrying else scene_data['beam']['target_pose'])
                    return make_frame(q, phase.finger, beam)

                variant.append(dict(id=pid, label=label, duration=float(timeline[-1]),
                                    frames=frames_at(timeline[-1], regenerated), ik=audit['arm_ik_calls'],
                                    knots=array(samples.progress)))
        start = model.state(plan['phases'][0]['positions'][0], 0.)
        geometry = scene(drawing_model, start, scene_data['posts'])
    return dict(geometry, title='Holzrahmen montieren', note='Modell · adaptives Raster bei Tragen und axialem Vorschub vorne oben',
                kind='wood', speed=3, focus='carry', variants=[
                    dict(label='Festes IK-Raster', phases=variations['fixed']),
                    dict(label='Adaptives IK-Raster', phases=variations['adaptive']),
                    dict(label='Archivierter Holzrahmenlauf', phases=original_phases),
                ])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    template = TEMPLATE.read_text()
    for name, builder in (('carton', carton_scene), ('wood-frame', wood_scene)):
        data = builder()
        # Identical phases can share the same display samples across variants.
        indices = {}
        frame_sets = []
        for variant in data['variants']:
            for phase in variant['phases']:
                frames = phase['frames']
                if id(frames) not in indices:
                    indices[id(frames)] = len(frame_sets)
                    frame_sets.append(frames)
                phase['frames'] = indices[id(frames)]
        data['frameSets'] = frame_sets
        payload = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()
        packed = b64encode(compress(payload, compresslevel=6)).decode()
        html = template.replace('__TITLE__', data['title']).replace('__DATA__', packed)
        target = args.output / (name + '.html')
        target.write_text(html)
        print(target, flush=True)


if __name__ == '__main__':
    main()
