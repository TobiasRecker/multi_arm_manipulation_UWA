"""Safety and operator outcomes for the two actions, with fake Dashboard TCP."""
from contextlib import nullcontext
from subprocess import CompletedProcess
import sys
from types import SimpleNamespace

import pytest

from test_ur_bringup import Robot, TARGET, dashboard, script

sys.path.insert(0, str(script.parent))
import ur_cell_power as power


class StandbyRobot(Robot):
    def reply(self, cmd):
        if cmd == 'stop':
            self.commands.append(cmd)
            if cmd in self.reject:
                return 'Failed to execute: stop'
            self.playback = 'STOPPED'
            return 'Stopped'
        if cmd == 'power off':
            self.commands.append(cmd)
            self.mode = 'POWER_OFF'
            return 'Powering off'
        return super().reply(cmd)


@pytest.mark.parametrize('series', (3, 5))
def test_standby_stops_before_power_off_and_can_be_repeated(series):
    robot = StandbyRobot(series, program=TARGET, playback='PLAYING', mode='RUNNING')
    with dashboard(robot) as arm:
        report = power.stop_for_standby(arm)
        assert report['code'] == 'standby'
        assert report['state']['mode'] == 'POWER_OFF'
        assert report['state']['playback'] == 'STOPPED'
        assert power.stop_for_standby(arm)['commands'] == []
    assert robot.commands == ['stop', 'power off']


@pytest.mark.parametrize('state,code,commands', [
    ({'remote': False}, 'local_control', []),
    ({'program': '/programs/example.urp'}, 'program_in_use', []),
    ({'reject': ('stop',)}, 'command_rejected', ['stop']),
])
def test_standby_does_not_cut_power_on_blocker(state, code, commands):
    robot = StandbyRobot(5, **(dict(program=TARGET, playback='PLAYING', mode='RUNNING') | state))
    with dashboard(robot) as arm:
        assert power.stop_for_standby(arm)['code'] == code
    assert robot.commands == commands


def test_standby_leaves_an_already_off_local_arm_alone():
    robot = StandbyRobot(5, remote=False, mode='POWER_OFF')
    with dashboard(robot) as arm:
        assert power.stop_for_standby(arm)['code'] == 'standby'
        assert power.status(arm)['code'] == 'standby'
    assert robot.commands == []


def test_group_reports_each_arm_and_does_not_claim_partial_success(monkeypatch):
    from dataclasses import replace
    from contextlib import ExitStack

    with ExitStack() as stack:
        robots = [StandbyRobot(5, program=TARGET, playback='STOPPED', mode='RUNNING', remote=remote)
                  for remote in (True, False, True, True)]
        arms = [replace(stack.enter_context(dashboard(robot)), id=str(i)) for i, robot in enumerate(robots)]
        monkeypatch.setattr(power, 'operation_lock', nullcontext)
        messages = []
        assert not power.execute('standby', arms, lambda kind, **kw: messages.append((kind, kw)))
        results = [event['result']['code'] for kind,event in messages if kind=='arm']
        assert results == ['standby', 'local_control', 'standby', 'standby']
        assert [r.commands for r in robots] == [['power off'], [], ['power off'], ['power off']]


@pytest.mark.parametrize('before,after,positions,code', [
    ('old', 'new', True, 'driver_restarted'),
    ('old', 'new', False, 'driver_restarted'),
    ('old', 'old', True, 'driver_restart_failed'),
    ('', '', True, 'driver_restart_failed'),
])
def test_driver_restart_requires_a_new_instance_and_fresh_positions(monkeypatch, before, after, positions, code):
    invocations = iter((before, after))
    calls, observations = [], []
    unit = 'uwa-ur-driver-right-front.service'

    def run(command, **options):
        assert command[:2] == ['systemctl', '--user']
        assert command[-1] == unit
        assert options['check']
        calls.append(command[2])
        if command[2] == 'show':
            invocation = next(invocations)
            state = 'active' if invocation else 'inactive'
            return CompletedProcess(command, 0, f'ActiveState={state}\nInvocationID={invocation}\n')
        return CompletedProcess(command, 0)

    def observe(**options):
        observations.append(options)
        if not positions:
            raise TimeoutError

    monkeypatch.setattr(power.subprocess, 'run', run)
    monkeypatch.setitem(sys.modules, 'uwa_cell_tasks.minimal_snapshot', SimpleNamespace(observe=observe))
    report = power.restart_driver(SimpleNamespace(id='right_front'))
    assert report['code'] == code
    assert calls == ['show', 'restart', 'show']
    assert bool(observations) == (bool(after) and before != after)
    if observations:
        assert observations[0]['arm'] == 'right_front'
        assert observations[0]['received_after'] > 0
        assert 'Start + ROS' in report['detail']


def test_status_reports_missing_driver_when_listener_is_down():
    robot = StandbyRobot(5, mode='RUNNING', program=TARGET, playback='PLAYING', listener=False)
    with dashboard(robot) as arm:
        report = power.status(arm, get_transport=robot.transport)
    assert report['code'] == 'ros_driver_missing'
    assert report['ros_script_listener'] is False
    assert report['ros_reverse_connected'] is True
