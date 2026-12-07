#!/usr/bin/env python3
"""Dispatch offline-checked serial observation trajectories on N100."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from uwa_cell_motion.common import dump, joint_names
from uwa_cell_motion.execution import motion_context
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_motion.hardware_state import require_domain
from uwa_cell_motion.minimal_execution import MinimalHardwareClient
from uwa_cell_tasks.minimal_reviewed_execution import _start_matches, start_programs

_DEFAULT_HARDWARE_PROBLEM = HardwareProblem


def checked_plans(folder, digest, cap):
    raw = (folder / 'sequence.json').read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError('Authorized sequence SHA changed')
    sequence = json.loads(raw)
    if sequence['command_velocity_limit_rad_s'] != cap:
        raise ValueError('Task-specific approved command cap changed')
    plans = []
    for entry in sequence['segments']:
        file = folder / entry['plan']
        if file.parent.resolve() != folder.resolve() or hashlib.sha256(file.read_bytes()).hexdigest() != entry['sha256']:
            raise ValueError('Offline-checked plan file changed')
        plan = json.loads(file.read_text())
        if not (plan['success'] and plan['hardware_plan'] and plan['execution_mode'] == 'hardware'
                and plan['compiled_command_limit_rad_s'] == cap and plan['request']['selected'] == [entry['arm']]
                and plan['metrics']['full_cell_collision_checked']):
            raise ValueError('Invalid offline checked hardware trajectory')
        points = plan['trajectory']['points']
        times = np.array([p['time'] for p in points])
        q = np.array([p['positions'] for p in points])
        v = np.array([p['velocities'] for p in points])
        a = np.array([p['accelerations'] for p in points])
        if not (len(times) > 1 and times[0] == 0 and np.all(np.diff(times) > 0)
                and q.shape == v.shape == a.shape == (len(times), 6)
                and np.isfinite(np.r_[times, q.ravel(), v.ravel(), a.ravel()]).all()
                and np.max(abs(v)) <= cap + 1e-12
                and np.max(abs(a)) <= plan['config']['acceleration_limit_rad_s2'] + 1e-12
                and plan['trajectory']['joint_names'] == joint_names(entry['arm'])
                and np.allclose(q[0], [plan['request']['start'][j] for j in joint_names(entry['arm'])], rtol=0, atol=1e-10)
                and np.allclose(q[-1], plan['request']['goals'][entry['arm']], rtol=0, atol=1e-10)):
            raise ValueError('Malformed timing, bounds or endpoints in frozen trajectory')
        plans.append(plan)
    return sequence, plans


def follow_frozen(client, plan, record):
    rid = plan['request']['selected'][0]
    trajectory = plan['trajectory']
    group = dict(arms=[rid], start=plan['request']['start'],
                 trajectories={rid: trajectory}, duration_s=trajectory['duration_s'])
    client.wait_unpaused()
    client.health()
    _start_matches(client.problem, client, group['start'], arms=[rid])
    record.update(phase='MOVING', protection_backend='minimal')
    client.follow_group(group['trajectories'], duration_s=group['duration_s'], segment=record)
    record.update(success=True, phase='COMPLETE')


def run_minimal_sequence(problem, plans, args):
    """Keep exact serial paths while using only the shared protection service."""
    selected = list(dict.fromkeys(plan['request']['selected'][0] for plan in plans))
    client = MinimalHardwareClient(problem, 'hardware', selected)
    records = []
    try:
        client.connect()
        if args.prepare_stopped_programs:
            start_programs(client, args.output, selected)
        for plan in plans:
            rid = plan['request']['selected'][0]
            record = dict(arm=rid, success=False, phase='CONNECT', frozen_trajectory=True,
                          protection_backend='minimal', command_limit_rad_s=args.command_cap)
            began = time.monotonic()
            try:
                client.connect()
                follow_frozen(client, plan, record)
            except KeyboardInterrupt as error:
                record.update(error=str(error) or 'Operator cancelled the observation sequence')
                try:
                    record['stop_result'] = client.stop()
                except Exception as stop_error:
                    record['stop_error'] = str(stop_error)
            except Exception as error:
                record['error'] = str(error)
            finally:
                record.update(total_wall_s=time.monotonic() - began, protection_status=client.protection_status)
                records.append(record)
                dump(args.output / ('result-' + rid + '.json'), record)
                dump(args.output / 'sequence-result.json', dict(protection_backend='minimal',
                    complete=len(records) == len(plans) and all(r['success'] for r in records),
                    results=[{k: r.get(k) for k in ('arm', 'success', 'phase', 'error', 'total_wall_s')} for r in records]))
            print(json.dumps({k: record.get(k) for k in ('arm', 'success', 'phase', 'error', 'total_wall_s')}), flush=True)
            if not record['success']:
                raise RuntimeError('Sequence stopped at ' + rid + ': ' + record.get('error', 'unknown failure'))
    finally:
        client.destroy_node()


def main(args):
    require_domain('hardware')
    _, plans = checked_plans(args.plans.resolve(), args.sequence_sha256, args.command_cap)
    args.output.mkdir(parents=True, exist_ok=False)
    with motion_context():
        first = plans[0]
        if HardwareProblem is _DEFAULT_HARDWARE_PROBLEM:
            from lightweight_hardware_model import lightweight_hardware_problem
            problem = lightweight_hardware_problem(args.output / 'model', first['config'],
                                                  first['inventory'], first.get('layout_path'))
        else:
            problem = HardwareProblem(args.output / 'model', first['config'],
                                      first['inventory'], first.get('layout_path'))
        for plan in plans:
            if (problem.binding != plan['hardware_binding']
                    or problem.spheres.geometry.assets != plan['mesh_sha256']
                    or problem.cfg != plan['config']):
                raise ValueError('Active hardware model/assets/configuration changed; recompile')
        run_minimal_sequence(problem, plans, args)
        print('ALL_FOUR_OBSERVATION_POSES_REACHED', flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plans', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--sequence-sha256', required=True)
    p.add_argument('--command-cap', type=float, required=True)
    p.add_argument('--prepare-stopped-programs', action='store_true')
    p.add_argument('--area-session')
    main(p.parse_args())
