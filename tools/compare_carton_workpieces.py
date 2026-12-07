#!/usr/bin/env python3
"""Plan the two carton programs as one offline task using one selected asset."""

import argparse
import json
import os
from pathlib import Path
import time


REPOSITORY = Path(__file__).resolve().parents[1]
ARCHIVED_GRASP = Path('setup/tasks/uwa_program_library/3378cb1bff894ac180fa4e6fe45950a5')
ARCHIVED_DRAWING = Path('setup/tasks/carton-interaction-20261203/program-library/published-repeat-check')


def write_report(path, report):
    path.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')


def run_stage(operation, *args, **settings):
    started = time.monotonic()
    try:
        result = operation(*args, **settings)
    except (OSError, ValueError) as error:
        return {'success': False, 'error': str(error), 'wall_s': time.monotonic() - started}
    return dict(result, wall_s=time.monotonic() - started)


def summarize(grasp, drawing):
    phases = (grasp, drawing)
    complete = all(phase.get('success') for phase in phases)
    gaps = [phase['minimum_neighbor_gap_m'] for phase in phases
            if phase.get('minimum_neighbor_gap_m') is not None]
    durations = [phase.get('total_duration_s') for phase in phases]
    return {
        'planning_wall_s': sum(phase.get('wall_s', 0.) for phase in phases),
        'grasp_planning_wall_s': grasp.get('wall_s'),
        'drawing_planning_wall_s': drawing.get('wall_s'),
        'total_duration_s': sum(durations) if complete and None not in durations else None,
        'minimum_neighbor_gap_m': min(gaps) if gaps else None,
        'drawing_strategy': (drawing.get('continuation') or {}).get('kind'),
    }


def run_programs(asset, output, grasp_reference, drawing_reference, *, seed_reference, workers,
                 shared_grasp=None, world_object=None):
    from carton_workpiece_drawing import draw
    from carton_workpiece_grasp import grasp

    output.mkdir()
    grasp_result = shared_grasp
    if grasp_result is None:
        grasp_result = run_stage(grasp, asset, grasp_reference, output / 'grasp',
                                 seed_reference=seed_reference, world_object=world_object)
    result = {'asset': asset.to_record(), 'drawing_reference_seed': seed_reference, 'grasp': grasp_result}
    if shared_grasp is not None:
        result['grasp_reused_from'] = 'seeded'
    if grasp_result.get('success'):
        draw_result = run_stage(
            draw, asset, grasp_result['hold'], drawing_reference, output / 'drawing',
            seed_reference=seed_reference, workers=workers,
        )
    else:
        draw_result = {'success': False, 'status': 'waiting_for_held_start'}
    result['drawing'] = draw_result
    result['success'] = bool(grasp_result.get('success') and draw_result.get('success'))
    result['summary'] = summarize(grasp_result, draw_result)
    write_report(output / 'result.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset', metavar='ASSET_ID', help='Default: carton_three_compartment_v1')
    parser.add_argument('--output', required=True, type=Path, help='New output directory')
    parser.add_argument('--mode', choices=('compare', 'seeded', 'cold'), default='compare')
    parser.add_argument('--workspace', type=Path, default=Path(os.environ.get('UWA_WS', REPOSITORY.parents[1])))
    parser.add_argument('--grasp-reference', type=Path, help='Archived grasp with a free four-arm observation')
    parser.add_argument('--drawing-reference', type=Path, help='Archived, checked drawing sequence')
    parser.add_argument('--object-pose', type=Path, help='Offline registration JSON for the selected asset')
    parser.add_argument('--workers', type=int, default=6, help='Parallel controller audit workers')
    args = parser.parse_args()
    if args.workers < 1:
        parser.error('--workers must be positive')

    from carton_workpiece import AVOCADO_CARTON, THREE_COMPARTMENT_CARTON, load_carton_workpiece

    try:
        asset = load_carton_workpiece(args.asset or THREE_COMPARTMENT_CARTON)
    except ValueError as error:
        parser.error(str(error))

    grasp_reference = (args.grasp_reference or args.workspace / ARCHIVED_GRASP).resolve()
    drawing_reference = (args.drawing_reference or args.workspace / ARCHIVED_DRAWING).resolve()
    required_files = [grasp_reference / 'observations.json', grasp_reference / 'plan/high-plan/evidence.json']
    if args.mode != 'cold':
        required_files.append(drawing_reference / 'hardware_0p1/proof.json')
    for required in required_files:
        if not required.is_file():
            parser.error(f'Missing offline input: {required}')

    world_object = None
    if args.object_pose is not None:
        from match_cooperative_handling.rigid_object import rigid

        try:
            world_object = rigid(json.loads(args.object_pose.read_bytes())['T_world_object_candidate']).tolist()
        except (OSError, ValueError, KeyError, TypeError) as error:
            parser.error(f'Cannot read T_world_object_candidate from --object-pose: {error}')

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    cases = {
        'seeded': [(asset, 'seeded', True)],
        'cold': [(asset, 'cold', False)],
        'compare': [(asset, 'seeded', True), (asset, 'cold', False)],
    }[args.mode]
    if args.mode == 'compare' and asset.asset_id != AVOCADO_CARTON:
        cases.append((load_carton_workpiece(AVOCADO_CARTON), 'avocado', True))

    report = {
        'schema_version': 1,
        'selected_asset_id': asset.asset_id,
        'executable': False,
        'robot_commands_sent': False,
        'grasp_reference': str(grasp_reference),
        'drawing_reference': str(drawing_reference) if args.mode != 'cold' else None,
        'object_pose_file': str(args.object_pose.resolve()) if args.object_pose else None,
        'cases': {},
    }
    for workpiece, label, seeded in cases:
        print(f'{label}: {workpiece.asset_id}', flush=True)
        seeded_grasp = report['cases'].get('seeded', {}).get('grasp', {})
        shared_grasp = seeded_grasp if label == 'cold' and seeded_grasp.get('success') else None
        result = run_programs(
            workpiece, output / label, grasp_reference, drawing_reference,
            seed_reference=seeded, workers=args.workers, shared_grasp=shared_grasp,
            world_object=world_object if workpiece.asset_id == asset.asset_id else None,
        )
        report['cases'][label] = result
        write_report(output / 'comparison.json', report)
        print(f"{label}: {'passed' if result['success'] else 'blocked'}", flush=True)
        for phase in ('grasp', 'drawing'):
            if result[phase].get('error'):
                print(f"  {phase}: {result[phase]['error']}", flush=True)
    return 0 if all(result['success'] for result in report['cases'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
