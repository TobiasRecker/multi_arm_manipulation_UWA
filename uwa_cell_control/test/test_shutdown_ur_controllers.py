"""Exercise the four shutdown service outcomes without connecting to robots."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from shutdown_ur_controllers import ROBOT_IDS, execute


@pytest.mark.parametrize('apply', [False, True])
def test_shutdown_attempts_every_available_service_and_reports_each_reply(apply):
    states = [
        SimpleNamespace(success=True, message='Shutting down'),
        None,
        SimpleNamespace(success=False, message='Remote control required'),
        None,
    ]
    requested = []

    class Client:
        def __init__(self, arm, response, ready):
            self.arm = arm
            self.response = response
            self.ready = ready

        def wait_for_service(self, *, timeout_sec):
            return self.ready

        def call_async(self, request):
            requested.append(self.arm)
            return SimpleNamespace(done=lambda: self.response is not None, result=lambda: self.response)

    clients = {f'/uwa_hardware/{arm}/dashboard_client/shutdown': Client(arm, response, index != 1)
               for index, (arm, response) in enumerate(zip(ROBOT_IDS, states))}
    node = SimpleNamespace(create_client=lambda kind, service: clients[service])
    events = []

    def emit(event, **payload):
        events.append((event, payload))

    def forbid_dashboard(arm):
        raise AssertionError(f'Unexpected robot network connection for {arm}')

    success = execute(node, SimpleNamespace(Request=object), lambda *args, **kwargs: None,
                      '/uwa_hardware', apply=apply, emit=emit, dashboard=forbid_dashboard)

    assert not success
    rows = [data['result'] for event, data in events if event == 'arm']
    assert tuple(row['arm'] for row in rows) == ROBOT_IDS
    if apply:
        assert requested == [ROBOT_IDS[index] for index in (0, 2, 3)]
        assert [row['code'] for row in rows] == [
            'shutdown_acknowledged', 'shutdown_unavailable', 'shutdown_rejected', 'shutdown_unconfirmed',
        ]
        assert rows[2]['detail'] == 'Remote control required'
    else:
        assert not requested
        assert rows[0]['code'] == 'shutdown_service_ready'


def test_shutdown_dashboard_tcp_fallback_uses_explicit_arms_without_network():
    arms = {
        arm: SimpleNamespace(name=arm, ip=f'198.51.100.{index + 1}', dashboard_port=29999)
        for index, arm in enumerate(ROBOT_IDS)
    }
    responses = {
        'left_front': 'Shutting down',
        'left_rear': 'Cannot shut down: Remote control required',
    }
    dashboard_calls = []

    class FakeDashboard:
        def __init__(self, arm):
            self.arm = arm

        def connect(self):
            dashboard_calls.append(self.arm.name)
            return self

        def __enter__(self):
            if self.arm.name == 'right_front':
                raise OSError('connection refused')
            return self

        def __exit__(self, exc_type, exc, tb):
            return False

        def ask(self, command):
            assert command == 'shutdown'
            return responses[self.arm.name]

    class Client:
        def __init__(self, ready, response=None):
            self.ready = ready
            self.response = response

        def wait_for_service(self, *, timeout_sec):
            return self.ready

        def call_async(self, request):
            return SimpleNamespace(done=lambda: True, result=lambda: self.response)

    clients = {
        f'/uwa_hardware/{arm}/dashboard_client/shutdown': Client(
            arm == 'right_rear',
            SimpleNamespace(success=True, message='Shutting down') if arm == 'right_rear' else None,
        )
        for arm in ROBOT_IDS
    }
    node = SimpleNamespace(create_client=lambda kind, service: clients[service])

    check_events = []
    assert not execute(
        node, SimpleNamespace(Request=object), lambda *args, **kwargs: None,
        '/uwa_hardware', apply=False, emit=lambda event, **payload: check_events.append((event, payload)),
        arms=arms, dashboard=FakeDashboard,
    )
    assert dashboard_calls == []
    check_rows = [data['result'] for event, data in check_events if event == 'arm']
    assert [row['code'] for row in check_rows] == [
        'shutdown_unavailable', 'shutdown_unavailable', 'shutdown_unavailable', 'shutdown_service_ready',
    ]

    apply_events = []
    assert not execute(
        node, SimpleNamespace(Request=object), lambda *args, **kwargs: None,
        '/uwa_hardware', apply=True, emit=lambda event, **payload: apply_events.append((event, payload)),
        arms=arms, dashboard=FakeDashboard,
    )
    assert dashboard_calls == ['left_front', 'left_rear', 'right_front']
    apply_rows = [data['result'] for event, data in apply_events if event == 'arm']
    assert [row['code'] for row in apply_rows] == [
        'shutdown_acknowledged', 'shutdown_rejected', 'shutdown_unconfirmed', 'shutdown_acknowledged',
    ]
