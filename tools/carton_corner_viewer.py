"""Export the qualified carton-corner controller paths as a local replay."""

import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly

from carton_corner_geometry import CORNERS, drawing


def _preview_phases(sequence):
    for entry in sequence:
        if entry['kind'] == 'probe':
            corner = entry['corner_id']
            if 'nominal_return' in entry:
                yield 'search', corner, entry['group']
                yield 'withdrawal', corner, entry['nominal_return']
                continue
            for step in entry['steps']:
                yield 'search', corner, step['forward']
            for step in reversed(entry['steps']):
                yield 'withdrawal', corner, step['reverse']
            continue
        group = entry['group']
        kind, _, corner = group['phase'].partition('_')
        if kind == 'return':
            yield 'transfer', None, group
        else:
            yield kind, corner, group


def _round(values):
    return np.asarray(values).round(5).tolist()


def preview_payload(plan, scene):
    teacher = scene.teacher
    problem = teacher.problem
    holders = drawing.HOLDERS
    worker = drawing.WORKER
    held_offset = np.linalg.inv(teacher.offsets[holders[0]])
    tool_point = np.asarray(scene.tool['tool0_point_m'])
    spheres = problem.spheres
    names = [joint for arm in drawing.ROBOT_IDS for joint in drawing.joint_names(arm)]
    model_start = {**scene.start, **plan['preview']['start'], **teacher.nominal_jaws}

    def frame(state, elapsed):
        state = {**model_start, **state}
        pose = problem.chains[holders[0]].forward(state) @ held_offset
        tool = problem.chains[worker].forward(state)
        centers, _ = spheres.planning_world(state)
        return dict(time_s=round(elapsed, 5), carton=_round(pose),
                    feature=_round(tool[:3, :3] @ tool_point + tool[:3, 3]), flange=_round(tool[:3, 3]),
                    arms={arm: _round(points) for arm, points in centers.items()})

    geometries = {entry['corner_id']: entry for entry in plan['sequence'] if entry['kind'] == 'probe'}
    ordered = plan.get('recipe_corner_order', [*plan['corner_order'],
                                               *(cid for cid in CORNERS if cid not in plan['corner_order'])])
    corners = []
    for name in ordered:
        probe = geometries.get(name)
        model_position = CORNERS[name] * teacher.dimensions / 2
        measurement = scene.tool.get('corners', {}).get(name)
        if probe is not None:
            model_position = probe['corner_carton_m']
        elif measurement:
            model_position = measurement['centered_carton_m']
        corners.append(dict(id=name, position_carton_m=_round(model_position),
                            checked=name in plan['corner_ids'], in_scope=name in plan['corner_order'],
                            corner_bounds_mm=probe.get('corner_bounds_mm', []) if probe else []))

    paths = []
    elapsed = 0.
    for kind, corner, group in _preview_phases(plan['sequence']):
        times, values = drawing.phase_controller_arrays(dict(group, id=group['phase']), names)
        controller = BPoly.from_derivatives(times, values)
        sample_count = min(75, max(3, int(group['duration_s'] * 5) + 1))
        frames = [frame(dict(zip(names, controller(t))), elapsed + t)
                  for t in np.linspace(0., times[-1], sample_count)]
        if paths and (paths[-1]['kind'], paths[-1]['corner']) == (kind, corner):
            paths[-1]['frames'].extend(frames[1:])
        else:
            paths.append(dict(kind=kind, corner=corner, frames=frames))
        elapsed += times[-1]

    environment_frames = spheres.geometry.fk.frames(model_start)
    boxes = [_round(body.world_visual(environment_frames))
             for body in spheres.environment if body.kind in ('box', 'cylinder')]
    return dict(corners=corners, phases=paths, duration_s=round(elapsed, 5),
                initial=frame(model_start, 0.), triangles=_round(teacher.triangles), boxes=boxes,
                radii={arm: _round(radius) for arm, radius in spheres.radii.items()},
                tool=scene.tool['kind'], closed_profile=scene.tool['kind'] == 'closed_gripper',
                geometry_source=scene.tool.get('geometry_source'),
                qualified=plan['qualified'], scope=plan['scope'], reason=plan.get('reason'),
                upright_return=plan['proof']['upright_return'],
                selected_mode=plan['proof']['mode'],
                tolerance_mm=1000 * plan.get('side_contact_radius_m', plan.get('corner_tolerance_m', .01)))


def write_viewer(path, plan, scene):
    path = Path(path)
    template = Path(__file__).with_suffix('.html').read_text()
    payload = json.dumps(preview_payload(plan, scene), separators=(',', ':'), allow_nan=False)
    # Leave literal corner IDs and statuses available to search and screen readers.
    html = template.replace('__CARTON_CORNER_DATA__', payload.replace('</', '<\\/'))
    temporary = path.with_suffix('.html.tmp')
    temporary.write_text(html)
    temporary.replace(path)
