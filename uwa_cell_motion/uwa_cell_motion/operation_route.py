"""Offline route selection across ordered layers of already checked phases.

An operation adapter supplies task states, qualified within-phase variants and
an independent connector checker. This module never generates motion or
interprets a state as a Cartesian pose, joint vector or attachment.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
from typing import Any, Callable, Generic, Literal, Sequence, TypeVar


State = TypeVar('State')
EdgeKey = tuple[int, int, int]


def _duration(value: float, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value) or value < 0.:
        raise ValueError(f'{name} must be finite and nonnegative')


@dataclass(frozen=True)
class PhaseVariant(Generic[State]):
    """One qualified realization of a required phase.

    The adapter chooses keys unique within a layer. Distinct IK solutions,
    windings and relevant scene states need distinct keys even at the same TCP
    pose. States and payloads are consumed by reference and must stay fixed
    during the search.
    """

    key: str
    entry: State
    exit: State
    duration_s: float
    payload: Any = None

    def __post_init__(self):
        if not isinstance(self.key, str) or not self.key:
            raise ValueError('Phase variant key must be a nonempty string')
        _duration(self.duration_s, 'Phase duration')


@dataclass(frozen=True)
class ConnectionRequest(Generic[State]):
    """Connect a phase exit to the following entry, or either exact boundary."""

    boundary: int
    source: PhaseVariant[State] | None
    target: PhaseVariant[State] | None
    start: State
    end: State


@dataclass(frozen=True)
class CheckedConnection:
    """A connector accepted by the task's own trajectory qualification."""

    duration_s: float
    payload: Any = None

    def __post_init__(self):
        _duration(self.duration_s, 'Checked connection duration')


@dataclass(frozen=True)
class RejectedConnection:
    reason: str

    def __post_init__(self):
        if not isinstance(self.reason, str) or not self.reason.strip():
            raise ValueError('Connection rejection needs a reason')


@dataclass(frozen=True)
class ConnectionFailure:
    boundary: int
    source_key: str | None
    target_key: str | None
    reason: str


@dataclass(frozen=True)
class OperationRoute(Generic[State]):
    variants: tuple[PhaseVariant[State], ...]
    connections: tuple[CheckedConnection, ...]
    duration_s: float


@dataclass(frozen=True)
class RouteSelection(Generic[State]):
    status: Literal['complete', 'no_route', 'budget_exhausted']
    route: OperationRoute[State] | None
    edge_checks: int
    max_edge_checks: int
    optimistic_duration_s: float | None
    rejected_connections: tuple[ConnectionFailure, ...]


@dataclass(frozen=True)
class _Label:
    duration_s: float
    keys: tuple[str, ...]
    edges: tuple[EdgeKey, ...]


def _shortest_chain(levels, estimate):
    """Dynamic programming over adjacent layers with deterministic ties."""
    labels = {0: _Label(0., (), ())}
    for boundary, targets in enumerate(levels[1:]):
        following = {}
        for target_index, target in enumerate(targets):
            duration = 0. if target is None else target.duration_s
            keys = () if target is None else (target.key,)
            best = None
            for source_index, previous in labels.items():
                key = (boundary, source_index, target_index)
                edge_duration = estimate(key)
                if edge_duration is None:
                    continue
                candidate = _Label(previous.duration_s + edge_duration + duration,
                                   previous.keys + keys, previous.edges + (key,))
                if best is None or (candidate.duration_s, candidate.keys) < (best.duration_s, best.keys):
                    best = candidate
            if best is not None:
                following[target_index] = best
        if not following:
            return None
        labels = following
    return labels[0]


def select_operation_route(
    layers: Sequence[Sequence[PhaseVariant[State]]],
    *,
    start: State,
    end: State,
    check_connection: Callable[[ConnectionRequest[State]], CheckedConnection | RejectedConnection],
    lower_bound: Callable[[ConnectionRequest[State]], float] | None = None,
    max_edge_checks: int = 512,
) -> RouteSelection[State]:
    """Find the fastest complete route over the supplied candidates and connectors.

    Checked phase duration and actual checked edge duration contribute to the
    same cost. Unknown edges use the caller's admissible bound, or zero.
    Each iteration checks one unknown edge on the cheapest optimistic route.
    Only a route whose connectors all passed can be returned. A bounded run
    may return a fully checked incumbent with status `budget_exhausted`. A
    `complete` result is optimal within the supplied layers and connector
    choices. Exact time ties use the lexicographic tuple of phase keys.

    The caller is responsible for candidate generation, phase qualification,
    controller boundaries and the admissibility of any lower-bound callback.
    The connection check is specific to the complete request, including any
    relevant scene or holding state that the adapter puts in its states.
    """
    if type(max_edge_checks) is not int or max_edge_checks <= 0:
        raise ValueError('Edge-check budget must be a positive integer')
    phases = tuple(tuple(layer) for layer in layers)
    for layer in phases:
        if any(not isinstance(variant, PhaseVariant) for variant in layer):
            raise TypeError('Operation layers must contain checked PhaseVariant values')
        if len({variant.key for variant in layer}) != len(layer):
            raise ValueError('Phase variant keys must be unique within a layer')
    levels = ((None,), *phases, (None,))
    bounds: dict[EdgeKey, float] = {}
    checks: dict[EdgeKey, CheckedConnection | RejectedConnection] = {}
    failures = []

    def request(key):
        boundary, source_index, target_index = key
        source = levels[boundary][source_index]
        target = levels[boundary + 1][target_index]
        return ConnectionRequest(boundary, source, target, start if source is None else source.exit,
                                 end if target is None else target.entry)

    def checked_time(key):
        result = checks.get(key)
        return result.duration_s if isinstance(result, CheckedConnection) else None

    def optimistic_time(key):
        if key in checks:
            return checked_time(key)
        if key not in bounds:
            estimate = 0. if lower_bound is None else lower_bound(request(key))
            _duration(estimate, 'Connection lower bound')
            bounds[key] = estimate
        return bounds[key]

    def qualified_route(label):
        if label is None:
            return None
        variants = tuple(levels[boundary + 1][target] for boundary, _, target in label.edges[:-1])
        return OperationRoute(variants, tuple(checks[key] for key in label.edges), label.duration_s)

    def finish(status, label=None, optimistic=None):
        return RouteSelection(status, qualified_route(label), len(checks), max_edge_checks, optimistic,
                              tuple(failures))

    while True:
        optimistic = _shortest_chain(levels, optimistic_time)
        if optimistic is None:
            return finish('no_route')
        unknown = next((key for key in optimistic.edges if key not in checks), None)
        if unknown is None:
            return finish('complete', optimistic, optimistic.duration_s)
        if len(checks) == max_edge_checks:
            return finish('budget_exhausted', _shortest_chain(levels, checked_time), optimistic.duration_s)
        candidate = request(unknown)
        result = check_connection(candidate)
        if isinstance(result, RejectedConnection):
            failures.append(ConnectionFailure(candidate.boundary,
                            None if candidate.source is None else candidate.source.key,
                            None if candidate.target is None else candidate.target.key, result.reason))
        elif not isinstance(result, CheckedConnection):
            raise TypeError('Connector must return CheckedConnection or RejectedConnection')
        elif result.duration_s < bounds[unknown]:
            raise ValueError('Checked duration is smaller than its supplied lower bound')
        checks[unknown] = result
