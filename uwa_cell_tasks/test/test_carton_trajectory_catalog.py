from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'tools'))
from carton_trajectory_catalog import TrajectoryCatalog, source_file, trajectory_sha256


def group(target=.5, duration=1.):
    def point(q, time):
        return dict(time=time, positions=[q], velocities=[-0.], accelerations=[0.])

    return dict(arms=['right_front'], start={'shoulder': 0., 'stationary': -1.}, duration_s=duration,
                trajectories={'right_front': dict(joint_names=['shoulder'],
                                                   points=[point(0., 0.), point(target, duration)])})


def pose(x=0., degrees=0.):
    angle = math.radians(degrees)
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0., x], [s, c, 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]


@pytest.fixture
def store(tmp_path):
    catalog = TrajectoryCatalog(tmp_path/'catalog')
    receipt = tmp_path/'review.json'
    receipt.write_text('{"phase":"high"}')
    source = source_file(receipt)

    def register(number, *, groups=None, phase='high', clearance=None, scope='proof-v1',
                 status='real_executed', poses=()):
        return catalog.record('carton', phase, groups=[group()] if groups is None else groups,
                              source=source, completed_at=f'2026-11-30T{number:02}:00:00+08:00',
                              run_id=f'run-{number}', status=status, context={'clearance_scope': scope},
                              clearance_m=clearance, poses=poses)

    return catalog, register, receipt


def test_exact_controller_payload_keeps_numeric_values_and_order():
    original = group()
    changed = deepcopy(original)
    changed['proof'] = {'minimum': .040}
    changed['trajectories']['right_front']['waypoints'] = [[0.], [.5]]
    assert trajectory_sha256([original]) == trajectory_sha256([changed])
    changed['trajectories']['right_front']['points'][0]['velocities'][0] = 0.
    assert trajectory_sha256([original]) != trajectory_sha256([changed])
    assert trajectory_sha256([original, changed]) != trajectory_sha256([changed, original])


def test_exact_and_near_duplicates_prefer_comparable_clearance_or_newer_timestamp(store):
    catalog, register, _ = store
    scope = {'checker': 'proof-v1', 'pairs': [('right_front', 'right_rear')]}
    original = register(1, clearance=.12, poses=[pose()], scope=scope)
    assert register(2, clearance=.11, poses=[pose()], scope=scope)['run_id'] == 'run-1'
    stronger = register(3, groups=[group(.51)], clearance=.15, poses=[pose(.005)], scope=scope)
    assert stronger['trajectory_sha256'] != original['trajectory_sha256']
    different_scope = register(4, clearance=.10, scope='different proof', poses=[pose()])
    assert [row['run_id'] for row in catalog.candidates('carton', 'high')] == ['run-4']
    assert different_scope['trajectory_sha256'] == original['trajectory_sha256']
    assert len(list(catalog.controllers.glob('*.json'))) == 1


def test_distinct_variants_use_pose_and_interpolated_joint_coverage(store, tmp_path):
    catalog, register, receipt = store
    register(1, poses=[pose()])
    register(2, poses=[pose(.021)], groups=[group(.501)])
    register(3, poses=[pose(.021, 3.1)], groups=[group(.502)])
    bent = group(.502)
    bent['trajectories']['right_front']['points'].insert(1, dict(
        time=.5, positions=[.45], velocities=[0.], accelerations=[0.]))
    register(4, poses=[pose(.021, 3.1)], groups=[bent])
    candidates = catalog.candidates('carton', 'high')
    assert [row['run_id'] for row in candidates] == ['run-4', 'run-3', 'run-2', 'run-1']
    assert len(list(catalog.controllers.glob('*.json'))) == 4
    bounded = TrajectoryCatalog(tmp_path/'bounded', max_variants=3)
    source = source_file(receipt)
    for number, p, g in ((1, pose(), group()), (2, pose(.021), group(.501)),
                         (3, pose(.021, 3.1), group(.502)), (4, pose(.021, 3.1), bent)):
        bounded.record('carton', 'high', groups=[g], source=source,
                       completed_at=f'2026-11-30T{number:02}:00:00+08:00',
                       run_id=f'run-{number}', status='real_executed', poses=[p])
    assert [row['run_id'] for row in bounded.candidates('carton', 'high')] == ['run-4', 'run-3', 'run-2']
    assert len(list(bounded.controllers.glob('*.json'))) == 3


def test_near_replacement_keeps_active_variants_different_from_each_other(store):
    catalog, register, _ = store
    register(1, groups=[group(.5)], clearance=.15)
    register(2, groups=[group(.58)], clearance=.12)
    assert register(3, groups=[group(.54)], clearance=.13)['run_id'] == 'run-1'
    assert len(catalog.candidates('carton', 'high')) == 2
    assert register(4, groups=[group(.54)], clearance=.17)['run_id'] == 'run-4'
    assert [row['run_id'] for row in catalog.candidates('carton', 'high')] == ['run-4']


def test_group_content_is_shared_across_sequences_and_statuses_remain_visible(store):
    catalog, register, _ = store
    first = register(1, status='simulated')
    second = register(2, groups=[group(), group(1.)], phase='air', status='offline_qualified')
    assert len(list(catalog.controllers.glob('*.json'))) == 2
    assert first['controller_groups'][0] == second['controller_groups'][0]
    assert catalog.candidates('carton', 'high', statuses=['real_executed']) == []
    assert catalog.candidates('carton', 'air', statuses=['offline_qualified']) == [second]


def test_catalog_detects_modified_payload_and_source(store):
    catalog, register, receipt = store
    reference = register(1)
    payload = catalog.controllers/(reference['controller_groups'][0]+'.json')
    payload.write_text('{}')
    assert catalog.candidates('carton', 'high') == []
    register(2)
    assert [row['run_id'] for row in catalog.candidates('carton', 'high')] == ['run-2']
    receipt.write_text('{"phase":"edited"}')
    assert catalog.candidates('carton', 'high') == []
    with pytest.raises(ValueError, match='source digest changed'):
        register(3)


def test_concurrent_distinct_publications_respect_capacity(store, tmp_path):
    catalog, register, receipt = store

    def publish(number):
        register(number, groups=[group(number/5)])

    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(publish, (8, 2, 3, 6, 7, 1, 5, 4)))
    assert catalog.max_variants == 50
    assert [row['run_id'] for row in catalog.candidates('carton', 'high')] == [
        f'run-{n}' for n in range(8, 0, -1)]

    bounded = TrajectoryCatalog(tmp_path/'bounded-concurrent', max_variants=3)
    source = source_file(receipt)

    def publish_bounded(number):
        bounded.record('carton', 'high', groups=[group(number/5)], source=source,
                       completed_at=f'2026-11-30T{number:02}:00:00+08:00',
                       run_id=f'run-{number}', status='real_executed')

    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(publish_bounded, (8, 2, 3, 6, 7, 1, 5, 4)))
    assert [row['run_id'] for row in bounded.candidates('carton', 'high')] == ['run-8', 'run-7', 'run-6']
