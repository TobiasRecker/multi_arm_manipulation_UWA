import asyncio
import json
from types import SimpleNamespace

from PIL import Image
import pytest

import carton_geometry_agent as agent
import carton_multiview
import run_carton_program as runner

MESSAGE = "Individual quota reached"


def test_quota_notice_ends_geometry_on_first_prompt(tmp_path, monkeypatch):
    prompts = []

    class Client:
        def __init__(self, process):
            self.text = []
            self.used_tools = False

        async def request(self, method, params):
            if method == 'initialize':
                return {'agentCapabilities': {'promptCapabilities': {'image': True}}}
            if method == 'session/new':
                return {'sessionId': 'mock'}
            if method == 'session/set_config_option':
                return {'configOptions': [{'id': 'model', 'currentValue': agent.MODEL},
                                          {'id': 'thought_level', 'currentValue': agent.EFFORT}]}
            prompts.append(params)
            self.text.append(f'\n⚠ {MESSAGE}. Resets in 17m11s.\n')
            return {'stopReason': 'end_turn'}

    async def spawn(*args, **kwargs):
        async def communicate():
            pass
        return SimpleNamespace(stdin=SimpleNamespace(close=lambda: None), communicate=communicate)

    async def inline(function):
        return function()

    monkeypatch.setattr(agent.asyncio, 'create_subprocess_exec', spawn)
    monkeypatch.setattr(agent.asyncio, 'to_thread', inline)
    monkeypatch.setattr(agent, '_load_native_and_preview',
                        lambda *_: (Image.new('RGB', (8, 8)), b'preview', None, None))
    with pytest.raises(RuntimeError, match=f'^{MESSAGE}$'):
        asyncio.run(agent.observe(tmp_path / 'unused.png', {'image_window': [0, 0, 8, 8]},
                                  tmp_path, client_factory=Client))
    assert len(prompts) == 1
    assert MESSAGE in json.loads((tmp_path / 'hydrogen-geometry.json').read_text())['rounds'][0]['raw_response']


def test_runner_and_multiview_keep_quota_message(tmp_path, monkeypatch):
    progress = runner.Progress(tmp_path)

    def rejected(*args):
        report = tmp_path / 'registration-geometry/registration.json'
        report.parent.mkdir()
        report.write_text(json.dumps({'error': MESSAGE}))
        raise RuntimeError('geometry-registration failed')

    monkeypatch.setattr(runner, 'logged_command', rejected)
    with pytest.raises(runner.CartonFitRejected, match=f'^{MESSAGE}$') as exc:
        runner.register_current_carton({'localization_method': 'mesh_landmarks', 'intrinsics': 'intrinsics'},
                                       progress, tmp_path, 'image', 'metadata')
    description = tmp_path / 'robot.urdf'
    description.write_text('<robot name="fixture"/>')
    monkeypatch.setattr(carton_multiview, 'carton_dimensions', lambda *_: (.44, .34, .18))
    out = tmp_path / 'multiview'
    with pytest.raises(ValueError, match=f'^{MESSAGE}$'):
        carton_multiview.combine({'description': description, 'views': {
            'oak4': {'fit_rejected': str(exc.value)}, 'oak_usb': {'fit_rejected': 'geometry rejected'},
        }}, out)
    assert json.loads((out / 'decision.json').read_text())['error'] == MESSAGE
