#!/usr/bin/env python3
"""Export a standalone replay from the synchronized carton qualification."""

import argparse
from base64 import b64encode
from gzip import compress
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly

from uwa_cell_tasks.wood_frame_viewer import _model, _table_boxes


TEMPLATE = Path(__file__).with_suffix('.html')
LEFT = 'left_rear'
RIGHT = ('right_front', 'right_rear')
SIGNS = np.array(list(product((-1, 1), repeat=3)))
STAGE_LABELS = {
    'reposition_held_carton': 'Reposition for following',
    'start_periodic_motion': 'Start turning',
    'advance_to_grasp': 'Advance to grasp',
    'close_while_moving': 'Close while turning',
    'hold_while_moving': 'Turn with three arms',
    'stop_upright_all_held': 'Settle into upright hold',
    'stop_upright_open': 'Settle upright with Left rear open',
}


def bound_bytes(directory, name, digest):
    path = directory / name
    if path.resolve().parent != directory.resolve():
        raise ValueError(f'Unexpected artifact path for {name}')
    data = path.read_bytes()
    if sha256(data).hexdigest() != digest:
        raise ValueError(f'{name} differs from the offline qualification')
    return data


def pack_array(values):
    return np.asarray(values).round(5).tolist()


def stage_label(stage_id, initial_gap_m):
    if stage_id == 'enter_standoff':
        if initial_gap_m == 0.:
            return 'Enter the open grasp position'
        return f'Enter at {1000 * initial_gap_m:g} mm'
    for prefix, verb in (('track_at_', 'Follow at'), ('advance_to_', 'Advance to')):
        if stage_id.startswith(prefix) and stage_id.endswith('_mm'):
            distance = stage_id.removeprefix(prefix).removesuffix('_mm')
            return f'{verb} {distance} mm'
    return STAGE_LABELS.get(stage_id, stage_id.replace('_', ' '))


def model_replay(controller, description):
    model = _model(description)
    arms = list(model.names)
    points = controller['points']
    times = np.array([point['time_s'] for point in points])
    if len(times) < 2 or times[0] != 0. or not np.isfinite(times).all() or (np.diff(times) <= 0.).any():
        raise ValueError('Controller times do not define an ordered replay')
    names = controller['joint_names']
    values = [[point[key] for key in ('positions', 'velocities', 'accelerations')] for point in points]
    spline = BPoly.from_derivatives(times, values, extrapolate=False)
    state = dict(zip(names, points[0]['positions'], strict=True), **points[0]['finger_positions'])
    tables = _table_boxes(model, state)
    tools = [f'{arm}_tool0' for arm in (LEFT, *RIGHT)]
    jaw_links = [f'{LEFT}_robotiq_85_{part}_link' for part in ('base', 'left_finger_tip', 'right_finger_tip')]
    initial_frames = model.geometry.fk.frames(state)
    offset = np.linalg.solve(initial_frames[tools[1]], points[0]['carton_pose'])
    grip_points = [points[0]['left_grip_world_m'], *(points[0]['holder_grip_world_m'][arm] for arm in RIGHT)]
    local_grips = [np.linalg.solve(initial_frames[tool], [*grip, 1.])
                   for tool, grip in zip(tools, grip_points, strict=True)]
    carton_points = SIGNS * np.asarray(controller['carton_dimensions_m']) / 2.
    feature = np.asarray(controller['grip_feature_carton_m'])
    fingers = {name: [point['finger_positions'][name] for point in points]
               for name in points[0]['finger_positions']}
    chart = [[round(float(t), 5), point['phase_rad'], point['gap_m']]
             for t, point in zip(times, points, strict=True)]
    initial_gap = next((gap for _, _, gap in chart if gap is not None), None)
    if initial_gap is None or not np.isfinite(initial_gap) or initial_gap < 0.:
        raise ValueError('The synchronized replay requires a non-negative initial stand-off')
    stages = [dict(stage, label=stage_label(stage['id'], initial_gap)) for stage in controller['stages']]

    # Sample the exact quintic and retain every phase boundary in the display.
    regular = np.linspace(0., times[-1], min(1401, int(np.ceil(times[-1] * 10.)) + 1))
    display_times = np.unique(np.r_[regular, [stage['start_s'] for stage in stages]])
    frames = []
    for time, positions in zip(display_times, spline(display_times), strict=True):
        state.update(zip(names, positions, strict=True))
        state.update({name: float(np.interp(time, times, samples)) for name, samples in fingers.items()})
        world, _ = model.planning_world(state)
        transforms = model.geometry.fk.frames(state)
        pose = transforms[tools[1]] @ offset
        object_points = carton_points @ pose[:3, :3].T + pose[:3, 3]
        grip_points = [(transforms[tool] @ local)[:3] for tool, local in zip(tools, local_grips, strict=True)]
        jaws = [transforms[link][:3, 3] for link in jaw_links]
        contact = pose[:3, :3] @ feature + pose[:3, 3]
        frames.append([round(float(time), 5), [pack_array(world[arm]) for arm in arms],
                       pack_array(object_points), pack_array(grip_points), pack_array(contact), pack_array(jaws)])
    return dict(arms=arms, radii=[pack_array(model.radii[arm]) for arm in arms],
                tables=tables, frames=frames, stages=stages, schedule=chart, duration_s=float(times[-1]),
                initial_gap_m=initial_gap)


def write_preview(plan, output, mock=None):
    proof = json.loads((plan / 'proof.json').read_bytes())
    if (proof.get('schema_version') != 1 or proof.get('success') is not True or
            proof.get('executable') is not False or proof.get('robot_commands_sent') is not False):
        raise ValueError('A complete offline qualification is required for replay')
    controller = json.loads(bound_bytes(plan, proof['controller_file'], proof['controller_sha256']))
    if controller.get('schema_version') != 1 or proof['model_urdf_sha256'] != controller['model_urdf_sha256']:
        raise ValueError('Controller does not reference the qualified model')
    description = bound_bytes(plan, controller['model_urdf'], controller['model_urdf_sha256']).decode()
    data = model_replay(controller, description)
    data['proof'] = {key: proof[key] for key in (
        'minimum_neighbor_gap_m', 'checked_samples', 'cycle_period_s', 'rotation_amplitudes_deg',
        'max_fixed_grip_error_m', 'max_left_tracking_error_m',
    )}
    data['proof']['limiting_commands'] = proof.get('limiting_commands', {})
    data['approach_offsets_m'] = proof['approach_offsets_m']
    data['profile'] = proof.get('profile', 'reference')
    if mock is not None:
        entry_end = controller['stages'][0]['end_s']
        data['mock'] = mock_display(json.loads(mock.read_bytes()), proof, entry_end)
    raw = json.dumps(data, allow_nan=False, separators=(',', ':')).encode()
    template = TEMPLATE.read_text()
    output.parent.mkdir(parents=True, exist_ok=True)
    partial = output.with_suffix(output.suffix + '.tmp')
    partial.write_text(template.replace('__CARTON_SYNC_DATA__', b64encode(compress(raw, mtime=0)).decode()))
    partial.replace(output)


def mock_display(report, proof, entry_end):
    if report.get('mock_reference_sha256') != proof.get('mock_reference_sha256'):
        raise ValueError('Mock result does not match the qualified reference')
    replay = report.get('replay', {})
    metrics = []
    baseline = report.get('time_only_baseline', {})
    if record := baseline.get('tcp_position_error_m'):
        metrics.append(['Time-only TCP error RMS', f'{1000 * record["rmse"]:.2f} mm'])
    for key, label in (
        ('tcp_position_error_m', 'Follower TCP error RMS'),
        ('lateral_offset_error_m', 'Lateral error RMS'),
        ('axial_offset_error_m', 'Axial error RMS'),
    ):
        if record := replay.get(key):
            metrics.append([label, f'{1000 * record["rmse"]:.2f} mm'])
    if record := replay.get('measured_holder_phase_lag_s'):
        metrics.append(['Measured phase lag RMS', f'{1000 * record["rmse"]:.0f} ms'])
    for mode, name in (('zero', 'Zero gain TCP shift'), ('positive', 'Positive gain TCP shift')):
        if response := report.get('compliance', {}).get(mode):
            metrics.append([name, f'{1000 * response["actual_tool0_shift_m"]:.2f} mm'])
    offsets = [[point['time_s'] + entry_end, point['actual_offset_m']]
               for point in replay.get('trace', [])]
    return dict(success=report.get('success') is True, metrics=metrics, offsets=offsets)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mock', type=Path)
    args = parser.parse_args()
    write_preview(args.plan, args.output, args.mock)


if __name__ == '__main__':
    main()
