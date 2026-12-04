from dataclasses import dataclass
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from uwa_cell_motion.operation_route import (  # noqa: E402
    CheckedConnection,
    PhaseVariant,
    RejectedConnection,
    select_operation_route,
)


@dataclass(frozen=True)
class Station:
    scene: str
    wrist_rad: float
    cartesian_target: str


@pytest.mark.parametrize('workpiece, first_phase, second_phase', [
    ('held-panel', 'trace', 'bounded-contact'),
    ('timber-assembly', 'shared-carry', 'axial-tool'),
])
def test_route_crosses_two_phase_kinds_and_preserves_unwrapped_state(workpiece, first_phase, second_phase):
    start = Station(workpiece, .1, 'observed')
    through_near = Station(workpiece, .2, 'same target')
    through_far = Station(workpiece, .2 - math.tau, 'same target')
    second_entry = Station(workpiece, .3 - math.tau, 'second entry')
    second_exit = Station(workpiece, .4 - math.tau, 'second exit')
    end = Station(workpiece, .1, 'approved end')
    near = PhaseVariant('near', start, through_near, 1., first_phase)
    far = PhaseVariant('far', start, through_far, 3., first_phase)
    next_phase = PhaseVariant('work', second_entry, second_exit, 2., second_phase)
    checked = []

    def connect(request):
        checked.append(request)
        if request.start == through_near:
            return RejectedConnection('Intermediate corridor is blocked from this winding')
        return CheckedConnection(.5, (request.start, request.end))

    result = select_operation_route([[near, far], [next_phase]], start=start, end=end, check_connection=connect)
    assert result.status == 'complete'
    assert result.route.variants == (far, next_phase)
    assert result.route.duration_s == 6.5
    assert [edge.payload for edge in result.route.connections] == [
        (start, start), (through_far, second_entry), (second_exit, end),
    ]
    assert checked[0].source is None and checked[0].target is near
    assert checked[-1].source is next_phase and checked[-1].target is None
    assert len(set(checked)) == result.edge_checks
    assert [(f.boundary, f.source_key, f.target_key) for f in result.rejected_connections] == [(1, 'near', 'work')]


def test_uses_full_route_cost_and_lexicographic_tie():
    a = PhaseVariant('a', 'a-in', 'a-out', 3.)
    b = PhaseVariant('b', 'b-in', 'b-out', 1.)
    c = PhaseVariant('c', 'c-in', 'c-out', 1.)
    durations = {'a-out': 1., 'b-out': 4., 'c-out': 3., 'start': 0.}

    def connect(request):
        return CheckedConnection(durations[request.start])

    result = select_operation_route([[c, b, a]], start='start', end='end', check_connection=connect)
    assert result.status == 'complete'
    assert result.route.variants == (a,)
    assert result.route.duration_s == 4.
    assert sum(edge.duration_s for edge in result.route.connections) == 1.


def test_budget_returns_only_a_fully_checked_route_as_incumbent():
    a = PhaseVariant('a', 'a', 'a', 0.)
    b = PhaseVariant('b', 'b', 'b', 4.)

    def connect(request):
        return CheckedConnection(1. if request.source is None else 10.)

    selected = select_operation_route([[a, b]], start='start', end='end',
                                      check_connection=connect, max_edge_checks=2)
    assert selected.status == 'budget_exhausted'
    assert selected.edge_checks == selected.max_edge_checks == 2
    assert selected.optimistic_duration_s == 4.
    assert selected.route.variants == (a,)
    assert selected.route.duration_s == 11.
    assert len(selected.route.connections) == 2

    selected = select_operation_route([[a, b]], start='start', end='end',
                                      check_connection=connect, max_edge_checks=1)
    assert selected.status == 'budget_exhausted'
    assert selected.route is None


def test_no_route_is_distinct_from_a_check_budget():
    def reject(request):
        return RejectedConnection(f'Blocked boundary {request.boundary}')

    selected = select_operation_route([], start='start', end='end',
                                      check_connection=reject, max_edge_checks=1)
    assert selected.status == 'no_route'
    assert selected.route is None
    assert selected.optimistic_duration_s is None
    assert selected.edge_checks == 1
    assert selected.rejected_connections[0].reason == 'Blocked boundary 0'

    selected = select_operation_route([[]], start='start', end='end', check_connection=reject)
    assert selected.status == 'no_route'
    assert selected.edge_checks == 0
    assert selected.rejected_connections == ()


def test_exact_endpoints_without_an_interior_phase():
    def connect(request):
        assert request.source is request.target is None
        return CheckedConnection(2.5, (request.start, request.end))

    selected = select_operation_route([], start='exact start', end='exact end',
                                      check_connection=connect, max_edge_checks=1)
    assert selected.status == 'complete'
    assert selected.route.variants == ()
    assert selected.route.connections[0].payload == ('exact start', 'exact end')
    assert selected.route.duration_s == selected.optimistic_duration_s == 2.5


def test_lower_bound_saves_avoidable_checks_and_rejects_invalid_claim():
    fast, slow = PhaseVariant('fast', 1, 1, 1.), PhaseVariant('slow', 2, 2, 1.)
    calls = []

    def bound(request):
        return abs(request.end - request.start)

    def connect(request):
        calls.append(request)
        return CheckedConnection(bound(request))

    route = select_operation_route([[slow, fast]], start=0, end=0, lower_bound=bound, check_connection=connect)
    assert route.route.variants == (fast,)
    assert route.edge_checks == 2
    assert len(calls) == 2
    assert route.route.duration_s == 3.

    with pytest.raises(ValueError, match='smaller than its supplied lower bound'):
        select_operation_route([], start=0, end=5, lower_bound=bound,
                               check_connection=lambda request: CheckedConnection(1.))


def test_rejects_duplicate_variant_identity_within_one_layer():
    candidates = [[PhaseVariant('same', 0, 1, 2.), PhaseVariant('same', 0, 2, 1.)]]
    with pytest.raises(ValueError, match='unique within a layer'):
        select_operation_route(candidates, start=0, end=5,
                               check_connection=lambda request: CheckedConnection(1.))
