"""Bounded contact search between independently qualified controller goals."""

from collections.abc import Mapping
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
from numbers import Real
from pathlib import Path
from threading import Lock
import time

import numpy as np
import yaml

if __package__:
    from .carton_weighing import sample_arm
else:
    from corner_carton_weighing import sample_arm


DEFAULT_TRAVEL_M = .008
MAX_TRAVEL_M = .030
MAX_STEP_M = .0005
MAX_STEPS = 60


@dataclass(frozen=True)
class ProbeForceProfile:
    threshold_n: float = 4.
    corroboration_n: float = 2.
    tare_s: float = 1.
    measure_s: float = .35
    settle_s: float = .1

    def __post_init__(self):
        if not all(map(math.isfinite, (self.threshold_n, self.corroboration_n, self.tare_s,
                                      self.measure_s, self.settle_s))):
            raise ValueError('Non-finite contact measurement settings')
        if self.threshold_n < 4. or not 0 < self.corroboration_n <= self.threshold_n:
            raise ValueError('Invalid contact or corroboration force thresholds')
        if not .35 <= self.measure_s <= self.tare_s <= 10. or not 0 <= self.settle_s <= 1.:
            raise ValueError('Invalid finite contact measurement windows')


class ProbeForceSession:
    """Read three output-only RTDE windows only at stopped probe endpoints."""

    def __init__(self, inventory, rotations, axis_world, *, worker='left_rear',
                 holders=('right_front', 'right_rear'), profile=ProbeForceProfile(), trace=None):
        self.arms = (worker, *holders)
        if len(self.arms) != 3 or len(set(self.arms)) != 3:
            raise ValueError('A worker and two distinct holders are required')
        document = inventory if isinstance(inventory, Mapping) else yaml.safe_load(Path(inventory).read_text())
        self.hosts = {arm: document['robots'][arm]['ip'] for arm in self.arms}
        axis = np.asarray(axis_world, float)
        if axis.shape != (3,) or not np.isfinite(axis).all() or not np.isclose(np.linalg.norm(axis), 1.):
            raise ValueError('Expected a finite unit inward approach axis in the world frame')
        self.axis_world = axis
        self.axes = {}
        for arm in self.arms:
            rotation = np.asarray(rotations[arm], float)
            if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-8, rtol=0)
                    or not np.isclose(np.linalg.det(rotation), 1., atol=1e-8, rtol=0)):
                raise ValueError(arm + ': invalid native base to world rotation')
            self.axes[arm] = rotation.T @ axis
        self.profile = profile
        self.trace = trace
        self.reference = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.reference = None

    def _measure(self, label, duration):
        time.sleep(self.profile.settle_s)
        start = time.monotonic()
        raw = {arm: [] for arm in self.arms}
        first_receipt = {}
        receipt_lock = Lock()
        common_start = None
        measured = {}
        errors = {}

        def record(arm, row):
            nonlocal common_start
            raw[arm].append(row)
            with receipt_lock:
                first_receipt.setdefault(arm, row['received_monotonic_s'])
                if common_start is None and len(first_receipt) == len(self.arms):
                    common_start = max(first_receipt.values())

        def window_start():
            with receipt_lock:
                return common_start

        try:
            with ThreadPoolExecutor(max_workers=len(self.arms)) as pool:
                reads = {arm: pool.submit(sample_arm, self.hosts[arm], duration,
                                          on_sample=lambda row, arm=arm: record(arm, row),
                                          window_start=window_start) for arm in self.arms}
                for arm, read in reads.items():
                    try:
                        measured[arm] = read.result()
                    except Exception as exc:
                        errors[arm] = str(exc)
        finally:
            if self.trace is not None:
                self.trace(dict(event='force_window', label=label, arms=raw, errors=errors,
                                started_monotonic_s=start, requested_device_window_s=duration,
                                common_window_start_monotonic_s=common_start,
                                axis_world_inward=self.axis_world.tolist()))
        if errors:
            raise RuntimeError('; '.join(arm + ': ' + error for arm, error in errors.items()))
        return self._summarize(measured)

    def _summarize(self, raw):
        # Local receipt times select contemporaneous static windows. Device time
        # is per controller and must never be compared across robots.
        if any(len(rows) < 5 for rows in raw.values()):
            raise ValueError('Insufficient contact-force coverage')
        begin = max(rows[0]['received_monotonic_s'] for rows in raw.values())
        end = min(rows[-1]['received_monotonic_s'] for rows in raw.values())
        if end - begin < .15:
            raise ValueError('Contact-force receipt windows do not overlap sufficiently')
        result = {}
        for arm, stream in raw.items():
            rows = [row for row in stream if begin <= row['received_monotonic_s'] <= end]
            device = np.asarray([row['device_time_s'] for row in rows], float)
            received = np.asarray([row['received_monotonic_s'] for row in rows], float)
            settings = np.asarray([(row['payload_kg'], *row['payload_cog'], *row['tcp_offset']) for row in rows])
            force = np.asarray([row['wrench_base'] for row in rows], float)
            if (len(rows) < 4 or not np.isfinite(device).all() or device[0] < 0
                    or not np.isfinite(received).all() or np.any(np.diff(device) <= 0)
                    or np.any(np.diff(device) > .15) or np.any(np.diff(received) <= 0)
                    or np.any(np.diff(received) > .15) or received[-1] - received[0] < .12
                    or settings.shape != (len(rows), 10) or not np.isfinite(settings).all()
                    or force.shape != (len(rows), 6) or not np.isfinite(force).all()):
                raise ValueError(arm + ': stale, incomplete or invalid contact-force samples')
            if not np.allclose(settings, settings[0], rtol=0, atol=1e-10):
                raise ValueError(arm + ': TCP or payload changed during contact measurement')
            projection = force[:, :3] @ self.axes[arm]
            low, center, high = map(float, np.percentile(projection, [5, 50, 95]))
            result[arm] = dict(projected_median_n=center, scatter_n=max(center-low, high-center),
                               payload_tcp=settings[0].tolist(), samples=len(rows),
                               received_range_s=[float(received[0]), float(received[-1])],
                               device_range_s=[float(device[0]), float(device[-1])])
        return result

    def tare(self):
        self.reference = None
        reference = self._measure('tare', self.profile.tare_s)
        worker, *holders = self.arms
        worker_noise = reference[worker]['scatter_n']
        holder_noise = sum(reference[arm]['scatter_n'] for arm in holders)
        if max(worker_noise, holder_noise) >= self.profile.threshold_n:
            raise ValueError('Tare scatter reaches the contact threshold')
        self.reference = reference
        return dict(arms=reference, axis_world_inward=self.axis_world.tolist(),
                    force_sign='negative worker projection and positive summed holder projection',
                    worker_noise_n=worker_noise, holder_noise_n=holder_noise)

    def observe(self):
        if self.reference is None:
            raise ValueError('Contact force requires a current tare')
        window = self._measure('probe_endpoint', self.profile.measure_s)
        for arm in self.arms:
            if not np.allclose(window[arm]['payload_tcp'], self.reference[arm]['payload_tcp'],
                               rtol=0, atol=1e-10):
                raise ValueError(arm + ': TCP or payload differs from tare')
            window[arm]['delta_inward_n'] = (window[arm]['projected_median_n']
                                            - self.reference[arm]['projected_median_n'])
        worker, *holders = self.arms
        worker_force = -window[worker]['delta_inward_n']
        holder_force = sum(window[arm]['delta_inward_n'] for arm in holders)
        worker_noise = max(self.reference[worker]['scatter_n'], window[worker]['scatter_n'])
        holder_noise = max(sum(values[arm]['scatter_n'] for arm in holders)
                           for values in (self.reference, window))
        threshold = self.profile.threshold_n
        corroboration = self.profile.corroboration_n
        decision = 'continue'
        if max(worker_noise, holder_noise) >= threshold:
            decision = 'inconclusive'
        elif max(worker_force, holder_force) >= threshold:
            confirmed = (worker_force >= corroboration and worker_force > worker_noise
                         and holder_force >= corroboration and holder_force > holder_noise)
            decision = 'contact' if confirmed else 'inconclusive'
        elif min(worker_force, holder_force) <= -threshold:
            decision = 'inconclusive'
        return dict(decision=decision, arms=window, worker_reaction_n=worker_force,
                    holder_reaction_n=holder_force, worker_noise_n=worker_noise,
                    holder_noise_n=holder_noise, threshold_n=threshold, corroboration_n=corroboration)


@dataclass(frozen=True)
class ProbeStep:
    """Already reviewed forward/reverse commands and cumulative approach distance."""

    forward: object
    reverse: object
    distance_m: float


def _validate_steps(steps, max_travel_m):
    if (not isinstance(max_travel_m, Real) or isinstance(max_travel_m, bool)
            or not math.isfinite(max_travel_m) or not 0 < max_travel_m <= MAX_TRAVEL_M):
        raise ValueError('The approved probe travel must be greater than 0 mm and at most 30 mm')
    max_steps = min(MAX_STEPS, math.ceil(max_travel_m / MAX_STEP_M))
    if not steps or len(steps) > max_steps:
        raise ValueError(f'A probe must contain one to {max_steps} checked increments')
    previous = 0.
    for step in steps:
        distance = step.distance_m
        if (step.forward is None or step.reverse is None or not isinstance(distance, Real)
                or isinstance(distance, bool) or not math.isfinite(distance)
                or distance > max_travel_m + 1e-10 or not 0 < distance - previous <= MAX_STEP_M + 1e-10):
            raise ValueError(f'Probe increments must advance by at most 0.5 mm within the approved {max_travel_m * 1000:g} mm')
        previous = distance


def run_checked_probe(steps, *, send, check_start, force, contact_position, trace=None,
                      max_travel_m=DEFAULT_TRAVEL_M):
    """Follow a checked prefix, observe at rest, then follow only its checked reverse.

    `check_start` raises unless the command matches fresh measured state.
    `send` waits for the command's successful controller result or raises.
    `contact_position(last_free_m, first_trigger_m)` returns geometry evidence
    with a boolean `within_tolerance` derived using the measured handoff.
    `max_travel_m` is the maximum travel of the approved plan.
    """
    steps = tuple(steps)
    _validate_steps(steps, max_travel_m)
    report = dict(outcome='measurement_unavailable', distance_m=0., retracted=False,
                  at_preposition=False, trace=[])

    def record(event, **details):
        entry = dict(event=event, monotonic_s=time.monotonic(), **details)
        report['trace'].append(entry)
        if trace is not None:
            try:
                trace(entry)
            except Exception as exc:
                # A failing trace cannot interrupt the checked reverse.
                report.setdefault('trace_error', str(exc))

    def failed(outcome, stage, error):
        report.update(outcome=outcome, stage=stage, error=str(error))
        record('failed', stage=stage, error=str(error))
        return report

    try:
        check_start(steps[0].forward)
    except Exception as exc:
        return failed('start_mismatch', 'preposition', exc)
    try:
        tare = force.tare()
    except Exception as exc:
        report['at_preposition'] = True
        return failed('measurement_unavailable', 'tare', exc)
    record('tare', evidence=tare)
    report['outcome'] = 'travel_exhausted'
    visited = []
    for step in steps:
        try:
            check_start(step.forward)
        except Exception as exc:
            return failed('start_mismatch', 'forward', exc)
        record('forward_dispatch', distance_m=step.distance_m)
        if 'trace_error' in report:
            report.update(outcome='measurement_unavailable', error=report['trace_error'])
            break
        try:
            send(step.forward)
        except Exception as exc:
            return failed('controller_error', 'forward', exc)
        last_free = report['distance_m']
        report['distance_m'] = step.distance_m
        visited.append(step)
        try:
            evidence = force.observe()
        except Exception as exc:
            report.update(outcome='measurement_unavailable', error=str(exc))
            record('measurement_unavailable', distance_m=step.distance_m, error=str(exc))
            break
        record('observation', distance_m=step.distance_m, evidence=evidence)
        if evidence['decision'] != 'continue':
            report['outcome'] = 'contact_inconclusive'
            if evidence['decision'] == 'contact':
                try:
                    hit = contact_position(last_free, step.distance_m)
                    report['hit'] = hit
                    if hit['within_tolerance'] is True:
                        report['outcome'] = 'contact_found'
                except Exception as exc:
                    report['error'] = str(exc)
                record('hit_geometry', evidence=report.get('hit'), error=report.get('error'))
            break

    outcome = report['outcome']
    for step in reversed(visited):
        record('reverse_dispatch', distance_m=step.distance_m)
        try:
            send(step.reverse)
        except Exception as exc:
            report['probe_outcome'] = outcome
            return failed('controller_error', 'reverse', exc)
    report.update(retracted=True, at_preposition=True)
    record('retracted', outcome=outcome)
    return report
