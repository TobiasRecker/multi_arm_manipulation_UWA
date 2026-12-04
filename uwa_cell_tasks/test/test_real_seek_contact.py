import numpy as np
import pytest

from uwa_cell_tasks import real_seek_contact as probe


ARMS = ('left_rear', 'right_front', 'right_rear')
INVENTORY = {'robots': {arm: {'ip': arm} for arm in ARMS}}


def sample(inward_projection, *, receipt=100., noise=0., payload=0.5):
    return [dict(received_monotonic_s=receipt + index * .05, device_time_s=20. + index * .05,
                 payload_kg=payload, payload_cog=[0., 0., .1], tcp_offset=[0.] * 6,
                 wrench_base=[inward_projection + noise * (-1) ** index, 0., 0., 0., 0., 0.])
            for index in range(9)]


@pytest.mark.parametrize(('forces', 'decision'), [
    ((-4.5, 1.4, 1.6), 'contact'),
    ((-2.3, 2.1, 2.2), 'contact'),
    ((-5., 3.1, -2.9), 'inconclusive'),
    ((-5., -1.5, -1.6), 'inconclusive'),
    ((-1., -3., -2.), 'inconclusive'),
    ((-3., 1.5, 1.), 'continue'),
])
def test_three_signed_tared_wrenches(monkeypatch, forces, decision):
    # The front holder's native +Y points toward world -X.
    rotations = {arm: np.eye(3) for arm in ARMS}
    rotations['right_front'] = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]
    bias = (8., -2., 10.)

    def read(arm, duration, *, on_sample):
        index = ARMS.index(arm)
        value = bias[index] + (0. if duration == 1. else forces[index])
        for row in sample(value, noise=.1):
            if arm == 'right_front':
                row['wrench_base'][:2] = [12., -row['wrench_base'][0]]
            on_sample(row)

    monkeypatch.setattr(probe, 'sample_arm', read)
    events = []
    with probe.ProbeForceSession(INVENTORY, rotations, [1., 0., 0.], trace=events.append,
                                 profile=probe.ProbeForceProfile(settle_s=0.)) as session:
        tare = session.tare()
        obs = session.observe()

    assert tare['axis_world_inward'] == [1., 0., 0.]
    assert obs['decision'] == decision
    assert obs['worker_reaction_n'] == pytest.approx(-forces[0])
    assert obs['holder_reaction_n'] == pytest.approx(forces[1] + forces[2])
    assert len(events) == 2 and all(len(event['arms']['right_front']) == 9 for event in events)


@pytest.mark.parametrize('problem', ['changed_settings', 'stale', 'partial', 'misaligned'])
def test_force_failure_preserves_raw_window(monkeypatch, problem):
    def read(arm, duration, *, on_sample):
        rows = sample(0.)
        if duration != 1. and arm == 'right_rear':
            if problem == 'changed_settings':
                rows = sample(0., payload=1.)
            elif problem == 'stale':
                rows[2]['device_time_s'] = rows[1]['device_time_s']
            elif problem == 'partial':
                on_sample(rows[0])
                raise TimeoutError('RTDE capture timeout')
            else:
                rows = sample(0., receipt=200.)
        for row in rows:
            on_sample(row)

    monkeypatch.setattr(probe, 'sample_arm', read)
    events = []
    rotations = {arm: np.eye(3) for arm in ARMS}
    with probe.ProbeForceSession(INVENTORY, rotations, [1., 0., 0.], trace=events.append,
                                 profile=probe.ProbeForceProfile(settle_s=0.)) as session:
        session.tare()
        with pytest.raises((RuntimeError, ValueError)):
            session.observe()
    assert events[-1]['label'] == 'probe_endpoint'
    assert events[-1]['arms']['right_rear']
    if problem == 'partial':
        assert 'RTDE capture timeout' in events[-1]['errors']['right_rear']


class MeasuredProbe:
    steps = tuple(probe.ProbeStep((index - 1, index), (index, index - 1), index * .0005)
                  for index in range(1, 4))

    def __init__(self, decisions, *, within=True, controller_error=None, measured_error=None):
        self.decisions = iter(decisions)
        self.within = within
        self.controller_error = controller_error
        self.measured_error = measured_error
        self.state = 0
        self.motions = []
        self.events = []

    def check_start(self, command):
        if self.state != command[0] or self.state == self.measured_error:
            raise ValueError('start differs')

    def send(self, command):
        self.motions.append(command)
        if command == self.controller_error:
            raise RuntimeError('controller failed')
        self.state = command[1]

    def tare(self):
        return {'sample': 'tare'}

    def observe(self):
        decision = next(self.decisions)
        if decision == 'unavailable':
            raise TimeoutError('force timeout')
        return {'decision': decision}

    def contact_position(self, lower, upper):
        return {'within_tolerance': self.within, 'interval_m': [lower, upper]}

    def run(self):
        return probe.run_checked_probe(self.steps, send=self.send, check_start=self.check_start,
                                       force=self, contact_position=self.contact_position, trace=self.events.append)


@pytest.mark.parametrize(('decisions', 'within', 'outcome'), [
    (('continue', 'contact'), True, 'contact_found'),
    (('continue', 'contact'), False, 'contact_inconclusive'),
    (('continue', 'inconclusive'), True, 'contact_inconclusive'),
    (('continue', 'unavailable'), True, 'measurement_unavailable'),
])
def test_early_result_uses_only_prequalified_reverse_prefix(decisions, within, outcome):
    execution = MeasuredProbe(decisions, within=within)
    result = execution.run()
    assert result['outcome'] == outcome
    assert result['retracted']
    assert execution.motions == [(0, 1), (1, 2), (2, 1), (1, 0)]
    assert execution.events == result['trace']
    if within and outcome == 'contact_found':
        assert result['hit']['interval_m'] == pytest.approx([.0005, .001])


def test_exhausting_travel_has_no_hit_and_retracts_all_steps():
    execution = MeasuredProbe(['continue'] * 3)
    result = execution.run()
    assert result['outcome'] == 'travel_exhausted'
    assert result['retracted']
    assert execution.motions == [(0, 1), (1, 2), (2, 3), (3, 2), (2, 1), (1, 0)]


@pytest.mark.parametrize(('controller_error', 'measured_error', 'expected', 'outcome'), [
    ((1, 2), None, [(0, 1), (1, 2)], 'controller_error'),
    ((2, 1), None, [(0, 1), (1, 2), (2, 1)], 'controller_error'),
    (None, 2, [(0, 1), (1, 2)], 'start_mismatch'),
])
def test_controller_failure_or_measured_mismatch_forbids_further_motion(
        controller_error, measured_error, expected, outcome):
    execution = MeasuredProbe(['continue', 'contact'], controller_error=controller_error,
                              measured_error=measured_error)
    result = execution.run()
    assert result['outcome'] == outcome
    assert not result['retracted']
    assert execution.motions == expected


def test_probe_rejects_unapproved_step_before_any_action():
    execution = MeasuredProbe([])
    execution.steps = (probe.ProbeStep((0, 1), (1, 0), .0006),)
    with pytest.raises(ValueError, match='at most 0.5 mm'):
        execution.run()
    assert not execution.motions


@pytest.mark.parametrize('drift', [False, True])
def test_failed_tare_only_returns_checked_preposition(drift):
    execution = MeasuredProbe([])

    def bad_tare():
        if drift:
            execution.state = 2
        raise TimeoutError('tare did not complete')

    execution.tare = bad_tare
    result = execution.run()
    assert result['at_preposition'] == (not drift)
    assert result['outcome'] == ('start_mismatch' if drift else 'measurement_unavailable')
    assert not execution.motions
