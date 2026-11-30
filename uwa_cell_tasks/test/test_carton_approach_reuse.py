"""Offline evidence admission tests for exact carton controller groups."""
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))

import run_carton_reuse_plan as reuse


def test_sweep_requires_every_arm_box_to_clear_the_current_carton():
    members = ['left_front', 'right_front']
    carton = np.array([[.5, .5, .5], [.7, .7, .7]])
    clear_arm = [[[0, 0, 0], [.3, 1, 1]], [[.8, 0, 0], [1, 1, 1]]]
    stationary = [[[0, 0, 0], [.1, .1, .1]]]
    boxes = dict(left_front=stationary, right_front=clear_arm)
    assert reuse.sweep_clear(boxes, carton, members)
    assert not reuse.sweep_clear(dict(right_front=clear_arm), carton, members)
    box_at_contact = [[[.7, 0, 0], [.8, 1, 1]]]
    assert not reuse.sweep_clear(dict(boxes, right_front=clear_arm + box_at_contact), carton, members)


def test_overlap_and_changed_static_scope_never_inherit_the_saved_proof(monkeypatch):
    command = 'controller-command'
    start = {'joint': 0.}
    robot = SimpleNamespace(names=['arm'])
    scope = dict(hardware_binding='same-cell', object_pose=[.5, .5, .5])
    certificate = dict(command_sha256=command, scope=scope,
                       sweep={'arm': [[[0, 0, 0], [1, 1, 1]]]})
    group = dict(start=start, trajectories={'arm': 'exact'}, proof=dict(reusable_high=certificate))
    carton = np.array([[.5, .5, .5], [.7, .7, .7]])
    monkeypatch.setattr(reuse, 'trajectory_sha256', lambda rows: command)
    rechecked = []

    def collide(*args):
        rechecked.append(args)
        return None, 'arm/carton collision'

    monkeypatch.setattr(reuse, 'prove_group', collide)
    accepted, kind = reuse.qualify_prefix(robot, group, scope, carton, .1)
    assert accepted['trajectories'] is group['trajectories']
    assert kind == 'reused'
    assert not rechecked
    with pytest.raises(ValueError, match='arm/carton collision'):
        reuse.qualify_prefix(robot, group, dict(scope, object_pose=[.6, .6, .6]), carton, .1)
    with pytest.raises(ValueError, match='arm/carton collision'):
        reuse.qualify_prefix(robot, group, dict(scope, hardware_binding='changed'), carton, .1)
    assert len(rechecked) == 2
