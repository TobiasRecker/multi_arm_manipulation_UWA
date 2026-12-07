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

    success = execute(node, SimpleNamespace(Request=object), lambda *args, **kwargs: None,
                      '/uwa_hardware', apply=apply, emit=emit)

    assert not success
    rows = [data['result'] for event, data in events if event == 'arm']
    assert tuple(row['arm'] for row in rows) == ROBOT_IDS
    if apply:
        assert requested == [ROBOT_IDS[index] for index in (0, 2, 3)]
        assert [row['code'] for row in rows] == [
            'shutdown_acknowledged', 'shutdown_unconfirmed', 'shutdown_rejected', 'shutdown_unconfirmed',
        ]
        assert rows[2]['detail'] == 'Remote control required'
    else:
        assert not requested
        assert rows[0]['code'] == 'shutdown_service_ready'
