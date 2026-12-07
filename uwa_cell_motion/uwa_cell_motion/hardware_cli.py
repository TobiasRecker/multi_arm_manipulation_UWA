"""Hardware motion CLI using the minimal collision-only protection backend."""
import argparse
import json
from pathlib import Path
import tempfile

from .common import config, dump
from .hardware_model import HardwareProblem, inventory_path
from .hardware_state import require_domain
from .minimal_execution import MinimalHardwareClient, execute as minimal_execute, protection_call
from .execution import motion_context


def stop_all(cfg, inventory, mode):
    return protection_call('pause_all', mode)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['mock', 'hardware'], default='mock')
    parser.add_argument('--inventory', type=Path)
    parser.add_argument('--layout')
    parser.add_argument('--config')
    commands = parser.add_subparsers(dest='op', required=True)
    commands.add_parser('stop')
    p = commands.add_parser('snapshot')
    p.add_argument('--output', required=True)
    p = commands.add_parser('plan')
    p.add_argument('request')
    p.add_argument('--method', choices=['rrtconnect', 'circular'], required=True)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--output', required=True)
    p = commands.add_parser('execute')
    p.add_argument('plan')
    p.add_argument('--output', required=True)
    p = commands.add_parser('preview')
    p.add_argument('plan')
    p.add_argument('--output', required=True)
    p = commands.add_parser('check-model')
    p.add_argument('--output', required=True)
    args, ros = parser.parse_known_args(argv)
    if ros and ros[0] != '--ros-args':
        parser.error('Unrecognized arguments: ' + ' '.join(ros))
    if args.op == 'preview':
        from .preview import render
        plan = json.loads(Path(args.plan).read_text())
        if not plan.get('hardware_plan') or plan.get('execution_mode') != args.mode:
            raise ValueError('Preview requires a plan for the selected hardware/mock backend')
        render(plan, args.output)
        print(args.output)
        return
    from ament_index_python.packages import get_package_share_directory
    cfg = config(args.config or Path(get_package_share_directory('uwa_cell_motion')) / 'config/hardware_motion.yaml')
    inventory = args.inventory or inventory_path()
    if args.op == 'stop':
        result = stop_all(cfg, inventory, args.mode)
        print(json.dumps(result))
        if not result['success']:
            raise SystemExit(1)
        return
    if args.op == 'execute':
        plan = json.loads(Path(args.plan).read_text())
        if args.inventory and args.inventory.resolve() != Path(plan['inventory']).resolve():
            raise ValueError('CLI inventory differs from plan')
        if args.config and cfg != plan['config']:
            raise ValueError('CLI operating bounds differ from plan')
        result = minimal_execute(plan, args.output, args.mode)
        print(json.dumps(result))
        if not result['success']:
            raise SystemExit(1)
        return
    with tempfile.TemporaryDirectory(prefix='uwa-hardware-cli-') as directory:
        problem = HardwareProblem(directory, cfg, inventory, args.layout)
        if args.op == 'snapshot':
            require_domain(args.mode)
            with motion_context():
                client = MinimalHardwareClient(problem, args.mode)
                try:
                    client.connect()
                    client.health()
                    dump(args.output, dict(
                        schema_version=1, start=client.positions, goals={}, hardware_binding=problem.binding,
                        source='shared C++ RTDE actual joints' if args.mode == 'hardware' else 'MOCK states',
                        source_records=client.records,
                        tool_policy='unobserved fingers: full opening envelope; zero is a model coordinate',
                        execution_mode=args.mode,
                    ))
                finally:
                    client.destroy_node()
        elif args.op == 'plan':
            request = json.loads(Path(args.request).read_text())
            if request.get('execution_mode', args.mode) != args.mode or request.get('hardware_binding', problem.binding) != problem.binding:
                raise ValueError('Request backend/model binding differs')
            result = problem.plan(request, args.method, args.seed)
            result['execution_mode'] = args.mode
            dump(args.output, result)
            print(json.dumps(dict(success=result['success'], error=result.get('error'), planning_time_s=result['planning_time_s'])))
            if not result['success']:
                raise SystemExit(1)
        elif args.op == 'check-model':
            dump(args.output, dict(
                model_signature=problem.signature, hardware_binding=problem.binding,
                mesh_sha256=problem.spheres.geometry.assets,
                envelope=problem.envelope_audit,
                tool_internal_pairs='Coupled gripper opening hulls excluded internally only; external pairs retained',
                inventory=str(inventory),
            ))
