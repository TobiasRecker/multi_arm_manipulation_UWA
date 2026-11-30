"""Offline evidence admission tests for exact carton controller groups."""
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))

import run_carton_reuse_plan as reuse


def test_longer_reference_keeps_its_earlier_stop_when_a_later_group_is_blocked():
    approach = dict(id='known-safe-approach', duration_s=5.)
    blocked = dict(id='blocked-extension', duration_s=2.)
    other = dict(id='other-shorter-approach', duration_s=4.)
    candidates = [('long-reference', {}, [approach, blocked], {}),
                  ('other-reference', {}, [other], {})]
    attempts = reuse.saved_prefixes(candidates)
    assert [(duration, ref) for duration, ref, _, _ in attempts] == [
        (7., 'long-reference'), (5., 'long-reference'), (4., 'other-reference')]
    safe = next(groups for _, _, _, groups in attempts if blocked not in groups)
    assert safe == [approach]


def test_saved_prefixes_prefers_spatially_closest_carton_pose():
    def pose(cx, cy, yaw_deg=90.):
        c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
        rot = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        origin = np.array([cx, cy, .9]) - rot @ np.array([.202, .171, 0.])
        mat = np.eye(4)
        mat[:3, :3] = rot
        mat[:3, 3] = origin
        return mat.tolist()

    far = dict(run_id='far', poses=[pose(.22, .00, 90.)])
    near = dict(run_id='near', poses=[pose(.42, .00, 90.)])
    rotated = dict(run_id='rotated', poses=[pose(.42, .00, 120.)])
    long_far = [dict(id='far-1', duration_s=40.), dict(id='far-2', duration_s=10.)]
    short_near = [dict(id='near-1', duration_s=15.), dict(id='near-2', duration_s=5.)]
    rot_group = [dict(id='rot-1', duration_s=30.)]
    candidates = [(far, {}, long_far, {}), (rotated, {}, rot_group, {}), (near, {}, short_near, {})]
    attempts = reuse.saved_prefixes(candidates, target_pose=pose(.41, .01, 52.))
    assert [(ref['run_id'], duration) for duration, ref, _, _ in attempts] == [
        ('near', 20.), ('near', 15.), ('rotated', 30.), ('far', 50.), ('far', 40.)]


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
