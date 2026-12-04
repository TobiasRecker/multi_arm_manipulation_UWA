#!/usr/bin/env python3
"""Compare complete held-carton paths offline at the archived task limits."""

import argparse
from dataclasses import asdict
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from scipy.interpolate import BPoly

import plan_carton_drawing_1to1 as drawing
from carton_drawing_limits import drawing_envelope, drawing_limits


ROOT = drawing.REPO.parents[1]
REFERENCE = ROOT / 'setup/tasks/carton-drawing-repeat-20261203/offline-repeat'
BOTTOM_START = 'approach_z_min'
BOTTOM_END = 'from_bottom_circle'
TRANSFERS = ('present_z_min', 'present_y_min', 'return_from_y_min', 'return_box')
OPPOSITE_WORK = ('approach_y_min', 'draw_y_min', 'retract_y_min')


class CartonCase:
    """Read-only access to a checked reference and its original FCL models."""

    def __init__(self, reference_dir, weigh_proof=None):
        reference_dir = Path(reference_dir).resolve()
        proof_path = reference_dir / 'hardware_0p1/proof.json'
        self.proof = json.loads(proof_path.read_bytes())
        ids = [record['id'] for record in self.proof['phases']]
        first, last = ids.index('approach_y_max'), ids.index('return_box')
        self.phases = {}
        self.reference_sha256 = drawing.sha256_file(proof_path)
        for pid in ids[first:last + 1]:
            path = proof_path.with_name(pid + '.json')
            data = path.read_bytes()
            if hashlib.sha256(data).hexdigest() != self.proof['controller_files'][pid]:
                raise ValueError(f'{pid}: archived controller hash changed')
            self.phases[pid] = json.loads(data)
        if (self.proof['success'] is not True or self.proof['robot_commands_sent'] is not False
                or self.proof['executable'] is not False):
            raise ValueError('Expected a successful offline controller proof')
        if self.proof['worker_arm'] != drawing.WORKER or self.proof['pen_length_m'] != drawing.PEN_LENGTH_M:
            raise ValueError('The archived working arm or tool differs from the checked drawing model')
        entry = self.phases['approach_y_max']['start']
        self.names = tuple(joint for arm in drawing.ROBOT_IDS for joint in drawing.joint_names(arm))
        self.worker_names = tuple(drawing.joint_names(drawing.WORKER))
        self.holder_names = tuple(j for arm in drawing.HOLDERS for j in drawing.joint_names(arm))
        names_map = {arm: list(drawing.joint_names(arm)) + [
            joint for joint in entry if joint.startswith(arm + '_') and joint.endswith('_left_knuckle_joint')
        ] for arm in drawing.ROBOT_IDS}
        bound = self.proof['bound_held_run']
        if weigh_proof is None:
            weigh_proof = Path(bound['run_dir']) / 'plan/weigh-plan/proof.json'
        weigh_bytes = Path(weigh_proof).read_bytes()
        if hashlib.sha256(weigh_bytes).hexdigest() != bound['weigh_proof_sha256']:
            raise ValueError('The bound weigh proof hash changed')
        self.dimensions = np.asarray(self.proof['measured_carton']['dimensions_nominal_m'])
        joint_cfg = drawing.config(drawing.REPO / 'uwa_cell_motion/config/hardware_carton_supported_trend.yaml')
        env = reference_dir / 'model/env-moveit'
        worker_cfg = dict(
            env_urdf_path=env / 'robot.urdf',
            orig_env_urdf_path=env / 'orig_robot.urdf',
            held_urdf_path=reference_dir / 'held-fcl/held-model/robot.urdf',
            base_srdf_path=reference_dir / 'model/moveit/robot.srdf',
            sphere_spacing_m=joint_cfg['sphere_spacing_m'], names_map=names_map,
            dimensions=self.dimensions, initial=np.eye(4),
            tcp_offsets={arm: np.eye(4) for arm in drawing.ROBOT_IDS},
            offsets={arm: np.asarray(value) for arm, value in self.proof['grasp_offsets'].items()},
            nominal_jaws=json.loads(weigh_bytes)['nominal_contact_joints'], held_above_table=True,
        )
        drawing._init_audit_worker(worker_cfg)
        self.teacher = drawing._AUDIT_WORKER_CTX['teacher']
        # Retain the temporary model even if a second benchmark case is opened.
        self._model_directory = drawing._AUDIT_WORKER_CTX['tmp']
        self.teacher.problem.original_description = Path(worker_cfg['orig_env_urdf_path']).read_text()
        self.teacher.problem.signature = self.proof['model_signature']
        self.teacher.speed_percent = self.proof['speed_percent']
        self.limits = drawing_limits(self.teacher.speed_percent)
        if self.limits != self.proof['limits']:
            raise ValueError('The task limits differ from the reference')
        self.envelope = drawing_envelope(self.teacher.problem, drawing.ROBOT_IDS, self.teacher.speed_percent)
        self.worker_bounds = np.array([self.teacher.problem.collision.bounds[j] for j in self.worker_names])

    def spline(self, pid, names=None):
        return self._spline(pid, tuple(names) if names is not None else self.names)

    @lru_cache(maxsize=64)
    def _spline(self, pid, names):
        times, values = drawing.phase_controller_arrays(self.phases[pid], names)
        return times, BPoly.from_derivatives(times, values)

    def audit(self, pid, states):
        face, stroke = drawing.drawing_mark(pid, self.dimensions)
        start = states[0]
        rows = [[state[j] for j in self.names] for state in states]
        return drawing.audit_controller_samples(self.teacher, pid, start, self.names, rows, face, stroke)

    def qualify(self, pid, states, knots=None):
        face, stroke = drawing.drawing_mark(pid, self.dimensions)
        return drawing.qualify_controller_phase(
            self.teacher, pid, states, states[0], face, stroke, knots=knots, envelope=self.envelope,
        )

    def retimed_reference(self, pid):
        source = self.phases[pid]
        record, samples = drawing._retime_controller_phase_uniform(
            source, self.names, source['start'], self.limits, self.envelope, retime=True,
        )
        face, stroke = drawing.drawing_mark(pid, self.dimensions)
        record.update(drawing.audit_controller_samples(
            self.teacher, pid, source['start'], self.names, samples, face, stroke,
        ))
        return record

    def state(self, pid, uniform_progress):
        times, spline = self.spline(pid)
        return dict(self.phases[pid]['start'], **dict(zip(self.names, spline(uniform_progress * times[-1]))))

    def worker(self, state):
        return np.array([state[j] for j in self.worker_names])


def state_with_worker(case, held, q):
    return dict(held, **dict(zip(case.worker_names, q, strict=True)))


def check_junctions(case, records):
    states = [records[0]['start'], *(record['end'] for record in records)]
    expected = [record['start'] for record in records] + [next(reversed(case.phases.values()))['end']]
    expected[0] = next(iter(case.phases.values()))['start']
    for index, (actual, target) in enumerate(zip(states, expected, strict=True)):
        if any(abs(actual[joint] - target[joint]) > 1e-6 for joint in case.names):
            raise ValueError(f'Controller phase junction {index} differs')
    if [record['id'] for record in records] != list(case.phases):
        raise ValueError('Expected every phase in the archived sequence')


def summarize(records):
    return {
        'duration_s': sum(row['duration_s'] for row in records),
        'samples': sum(row['checked_samples'] for row in records),
        'min_gap_mm': 1000 * min(row['minimum_neighbor_gap_m'] for row in records),
        'max_grip_error_mm': 1000 * max(row['fixed_grip_error_m'] for row in records),
        'max_tool_error_mm': 1000 * max(row['virtual_task_error_m'] for row in records),
        'phase_duration_s': {row['id']: row['duration_s'] for row in records},
    }


def worker_seeds(case):
    points = []
    for pid in TRANSFERS[:2]:
        points.extend(case.worker(case.state(pid, progress)) for progress in np.linspace(0., 1., 7))
    reference = case.worker(case.phases[BOTTOM_START]['start'])
    elbow = reference[2]
    points.append(reference + [0, elbow, -2 * elbow, elbow, 0, 0])
    wrist = reference[4]
    points.append(reference + [0, 0, 0, np.pi, -2 * wrist, np.pi])
    return points


def find_transfer(case, pid, start, end, adjustment_start, adjustment_end, budget):
    from carton_interaction_poses import PoseAdjustment, qualify_shifted_worker_transfer, retarget_holder_curve
    from carton_interaction_transitions import qualify_recorded_worker_transfer, search_worker_transfer

    shifted = adjustment_start != PoseAdjustment() or adjustment_end != PoseAdjustment()
    if shifted:
        hold = retarget_holder_curve(case, pid, adjustment_start, adjustment_end, start, end)

        def held_at(s):
            # Progress for pose retargeting uses the archived normalized controller time.
            return dict(start, **dict(zip(case.holder_names, hold(s))))

        def ref_worker(s):
            return case.worker(case.state(pid, s))
    else:

        @lru_cache(maxsize=1024)
        def held_at(s):
            return case.state(pid, s)

        def ref_worker(s):
            return case.worker(held_at(s))

    def clear(s, q):
        case.audit(pid, [state_with_worker(case, held_at(s), q)])
        return True

    options, stats = search_worker_transfer(
        case.worker(start), case.worker(end), check_state=clear,
        bounds=case.worker_bounds, reference_at=ref_worker, max_checks=budget,
    )
    if not options:
        raise ValueError(f'{pid}: no worker transfer passed screening ({stats})')
    errors = []
    # Worker candidates are ordered by joint travel. Perform the full check
    # once a cheap screen has found a route, then advance to the next phase.
    for option in options:
        try:
            if shifted:
                record = qualify_shifted_worker_transfer(case, pid, hold, option, start, end)
            else:
                record = qualify_recorded_worker_transfer(
                    case.teacher, case.phases[pid], option, envelope=case.envelope,
                )
        except ValueError as error:
            errors.append(str(error))
            continue
        return (record, option), stats
    raise ValueError(f'{pid}: controller audit rejected screened routes: {errors}')


def qualified_reversal(case, pid, source):
    times, values = drawing.phase_controller_arrays(source, case.names)
    rev_time = np.round(times[-1] - times[::-1], 9)
    rev_values = values[::-1].copy()
    rev_values[:, 1, :] *= -1
    trajectories = {}
    for arm, trajectory in source['trajectories'].items():
        points = [dict(p, time=float(t), velocities=[-v for v in p['velocities']])
                  for t, p in zip(rev_time, reversed(trajectory['points']), strict=True)]
        case.envelope.check_trajectory(arm, points)
        trajectories[arm] = dict(trajectory, points=points)
    record = dict(id=pid, duration_s=float(rev_time[-1]), start=source['end'],
                  end=source['start'], trajectories=trajectories)
    face, stroke = drawing.drawing_mark(pid, case.dimensions)
    record.update(drawing.audit_controller_samples(
        case.teacher, pid, record['start'], case.names,
        drawing.interpolated_samples(rev_time, rev_values), face, stroke,
    ))
    return record


def opposite_work_on_nearby_winding(case, bottom_end):
    """Keep the opposite work poses while selecting a consistent angle winding."""
    base = case.worker(case.phases[OPPOSITE_WORK[0]]['start'])
    controls = [case.spline(pid, case.worker_names)[1].c for pid in OPPOSITE_WORK]
    minimum = np.min([np.min(c, axis=(0, 1)) for c in controls], axis=0)
    maximum = np.max([np.max(c, axis=(0, 1)) for c in controls], axis=0)
    feasible = np.column_stack((case.worker_bounds[:, 0] + base - minimum,
                                case.worker_bounds[:, 1] + base - maximum))
    choices = drawing.expand_periodic_branches(base, case.worker(bottom_end), feasible)
    winding = choices[0] - base
    records = {}
    if not np.any(winding):
        return case.phases[OPPOSITE_WORK[0]]['start'], records

    for pid in OPPOSITE_WORK:
        source = case.phases[pid]
        original = source['trajectories'][drawing.WORKER]
        trajectory = dict(original, points=[dict(p, positions=(np.asarray(p['positions']) + winding).tolist())
                                             for p in original['points']])
        start, end = (state_with_worker(case, source[key], case.worker(source[key]) + winding)
                      for key in ('start', 'end'))
        record = dict(source, start=start, end=end,
                      trajectories=dict(source['trajectories'], **{drawing.WORKER: trajectory}))
        case.envelope.check_trajectory(drawing.WORKER, trajectory['points'])
        times, values = drawing.phase_controller_arrays(record, case.names)
        face, stroke = drawing.drawing_mark(pid, case.dimensions)
        record.update(drawing.audit_controller_samples(
            case.teacher, pid, start, case.names, drawing.interpolated_samples(times, values), face, stroke,
        ))
        records[pid] = record
    return records[OPPOSITE_WORK[0]]['start'], records


def benchmark_candidate(case, candidate, budget):
    from carton_interaction_poses import PoseAdjustment, retarget_stationary_phases

    phase_ids = list(case.phases)
    bottom = phase_ids[phase_ids.index(BOTTOM_START):phase_ids.index(BOTTOM_END) + 1]
    alt = retarget_stationary_phases(case, bottom, candidate.adjustment, candidate.state)
    for pid, (states, _) in alt.items():
        case.audit(pid, [*states[::8], states[-1]])
    bottom_end = alt[BOTTOM_END][0][-1]
    opposite_start, opposite_records = opposite_work_on_nearby_winding(case, bottom_end)
    incoming, in_stats = find_transfer(
        case, 'present_z_min', case.phases['present_z_min']['start'], candidate.state,
        PoseAdjustment(), candidate.adjustment, budget,
    )
    outgoing, out_stats = find_transfer(
        case, 'present_y_min', bottom_end, opposite_start,
        candidate.adjustment, PoseAdjustment(), budget,
    )
    a, b = incoming[0], outgoing[0]
    replacements = {
        **opposite_records,
        a['id']: a,
        b['id']: b,
        'return_from_y_min': qualified_reversal(case, 'return_from_y_min', b),
        'return_box': qualified_reversal(case, 'return_box', a),
    }
    if candidate.adjustment != PoseAdjustment() or np.max(np.abs(
        case.worker(candidate.state) - case.worker(case.phases[BOTTOM_START]['start'])
    )) > 1e-6:
        for pid, (states, knots) in alt.items():
            replacements[pid] = case.qualify(pid, states, knots=knots)
    return replacements, dict(
        methods=[incoming[1].method, outgoing[1].method],
        checks=[in_stats, out_stats],
    )


def open_result(path, case, baseline, mode, candidate_limit, budget, candidate_rank=None):
    from carton_interaction_poses import PoseAdjustment, pose_adjustments, screen_pose_candidates

    begun = time.monotonic()
    adjustments = [PoseAdjustment()] if mode == 'fixed' else [
        adjustment for adjustment in pose_adjustments() if adjustment != PoseAdjustment()
    ]
    adjacent = [case.phases['present_z_min']['start'], case.phases['present_y_min']['end']]
    candidates = screen_pose_candidates(case, BOTTOM_START, worker_seeds(case), adjustments,
                                        adjacent_states=adjacent, limit=candidate_limit)
    ranked = list(enumerate(candidates, 1))
    if candidate_rank is not None:
        ranked = [(rank, candidate) for rank, candidate in ranked if rank == candidate_rank]
    screening_wall = time.monotonic() - begun
    attempts = []
    best = None
    for rank, candidate in ranked:
        start = time.monotonic()
        attempt = dict(rank=rank, adjustment=asdict(candidate.adjustment), worker_q=case.worker(candidate.state).tolist(),
                       sigma_min=candidate.sigma_min, neighbor_gap_m=candidate.neighbor_gap_m,
                       joint_travel_lower_bound_s=candidate.transition_rate_lower_bound_s)
        print(f'{mode} {rank}/{len(candidates)} started', flush=True)
        try:
            replacements, metrics = benchmark_candidate(case, candidate, budget)
            records = [replacements.get(pid, baseline[pid]) for pid in case.phases]
            check_junctions(case, records)
        except (ValueError, np.linalg.LinAlgError) as error:
            attempt.update(status='rejected', reason=str(error))
        else:
            summary = summarize(records)
            attempt.update(status='checked', **metrics, **summary)
            if best is None or summary['duration_s'] < best[0]['duration_s']:
                best = (summary, records, len(attempts))
        attempt['wall_s'] = time.monotonic() - start
        attempts.append(attempt)
        print(json.dumps(attempt, allow_nan=False), flush=True)
        drawing.write_json(path / f'{mode}-attempts.json', attempts)
    report = dict(status='checked' if best else 'no_checked_candidate', mode=mode,
                  attempts=attempts, wall_s=time.monotonic() - begun, screening_wall_s=screening_wall,
                  first_checked_wall_s=next((screening_wall + sum(r['wall_s'] for r in attempts[:index+1])
                                             for index, r in enumerate(attempts)
                                             if r['status']=='checked'), None),
                  operator_questions=0, executable=False, robot_commands_sent=False)
    if best:
        summary, records, index = best
        report.update(summary, best_attempt=index + 1, best_rank=attempts[index]['rank'],
                      best_adjustment=attempts[index]['adjustment'])
        result_path = path / mode
        drawing.continuation_proof(result_path, records, dict(
            case.proof, continuation=dict(kind='offline_benchmark', mode=mode, adjustment=report['best_adjustment']),
            phase='FINITE_CONTROLLER_INTERPOLATION_AUDIT_PASSED', executable=False, robot_commands_sent=False,
            source_reference_sha256=case.reference_sha256, wall_s=report['wall_s'],
        ))
    drawing.write_json(path / f'{mode}.json', report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, default=REFERENCE)
    parser.add_argument('--weigh-proof', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', nargs='+', choices=('fixed', 'shifted'), default=['fixed', 'shifted'])
    parser.add_argument('--candidates', type=int, default=8)
    parser.add_argument('--candidate-rank', type=int, help='check only this rank in the screened shortlist')
    parser.add_argument('--checks-per-transition', type=int, default=1200)
    args = parser.parse_args()
    if args.candidates < 1 or args.checks_per_transition < 1:
        parser.error('Candidate and transfer budgets must be positive')
    if args.candidate_rank is not None and not 1 <= args.candidate_rank <= args.candidates:
        parser.error('Candidate rank must be within the selected shortlist')
    case = CartonCase(args.reference, args.weigh_proof)
    args.output.mkdir(parents=True, exist_ok=False)
    baseline = case.phases.copy()
    # Normalize time on the same four archived transfers for a stronger control.
    begun = time.monotonic()
    for pid in TRANSFERS:
        baseline[pid] = case.retimed_reference(pid)
    check_junctions(case, list(baseline.values()))
    report = dict(
        archived=summarize(list(case.phases.values())),
        retimed=summarize(list(baseline.values())),
        retiming_and_audit_wall_s=time.monotonic() - begun,
        limits=case.limits, reference_sha256=case.reference_sha256,
        model_signature=case.proof['model_signature'],
        executable=False, robot_commands_sent=False,
    )
    drawing.write_json(args.output / 'comparison.json', report)
    for mode in args.mode:
        report[mode] = open_result(args.output, case, baseline, mode, args.candidates,
                                   args.checks_per_transition, args.candidate_rank)
        drawing.write_json(args.output / 'comparison.json', report)


if __name__ == '__main__':
    main()
