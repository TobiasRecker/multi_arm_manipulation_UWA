"""Speculative cross-view scheduling and evidence, with no live capture or model request."""

import asyncio
import io
import json
from pathlib import Path
import sys
import threading
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import carton_multiview as multi
import run_carton_program as runner
from uwa_cell_tasks import hardware_registration


@pytest.mark.parametrize('second_fit_succeeds', [False, True])
def test_projection_starts_before_second_fit_finishes(tmp_path, monkeypatch, second_fit_succeeds):
    out = tmp_path / 'run'
    out.mkdir()
    config = dict(intrinsics=tmp_path/'oak4-optics.json', camera_session=tmp_path/'oak4-session.json',
                  secondary_camera=dict(intrinsics=tmp_path/'usb-optics.json',
                                        camera_session=tmp_path/'usb-session.json', gemini_enabled=True))
    config['secondary_camera']['camera_session'].write_text('{}')
    monkeypatch.setattr(runner, 'validate_session', lambda *args, **kwargs: {})
    monkeypatch.setattr(runner, 'capture_usb', lambda *args: (tmp_path/'usb.png', tmp_path/'usb-meta.json'))
    monkeypatch.setattr(runner, 'offline_tool', lambda script, *args, **kwargs: [script, *args])
    monkeypatch.setattr(runner, 'refine_cross_view', lambda *args: None)
    started = threading.Event()
    process = SimpleNamespace(stdin=io.BytesIO(), wait=lambda timeout: 0)

    def fit(config, progress, *args, **kwargs):
        if progress.output == out:
            assert started.wait(timeout=3), 'The second fit waited for the speculative process to start.'
            if not second_fit_succeeds:
                raise runner.CartonFitRejected('The opposing fit was inconclusive.', out/'registration')
        return progress.output/'object-pose.json'

    def start(command, **kwargs):
        assert command[-1] == '--project-only'
        views = runner.load_json(out/'multiview-projection-input.json')['views']
        assert views['oak_usb']['pose']
        assert views['oak4']['image'] and 'pose' not in views['oak4']
        started.set()
        return process

    def finalize(command, *args, **kwargs):
        assert started.is_set()
        assert ('--prechecked' in command) is (not second_fit_succeeds)
        assert process.stdin.closed is second_fit_succeeds
        return json.dumps(dict(pose='chosen.json', mode='checked', primary_camera='oak4'))

    monkeypatch.setattr(runner, 'register_current_carton', fit)
    monkeypatch.setattr(runner.subprocess, 'Popen', start)
    monkeypatch.setattr(runner, 'logged_command', finalize)
    assert runner.register_multiview(config, runner.Progress(out), tmp_path, tmp_path/'oak4.png',
                                     tmp_path/'oak4-meta.json') == Path('chosen.json')
    assert process.stdin.closed


@pytest.mark.parametrize('scenario', ['accepted', 'contradicted', 'changed_pixels', 'changed_overlay', 'two_fits'])
def test_final_selection_rechecks_speculative_evidence(tmp_path, monkeypatch, scenario):
    description = tmp_path/'hardware.urdf'
    description.write_text('fixture robot description')
    views = {name: {key: str(tmp_path/f'{name}-{key}') for key in
                    ('image', 'metadata', 'intrinsics', 'session')}
             for name in ('oak4', 'oak_usb')}
    for view in views.values():
        for file in view.values():
            Path(file).write_text('{}')
    pose = tmp_path/'usb-pose.json'
    pose.write_text('{}')
    views['oak_usb']['pose'] = str(pose)
    manifest = dict(description=str(description), views=views, gemini_enabled=True)
    monkeypatch.setattr(multi, 'validate_session', lambda *args, **kwargs: {})
    monkeypatch.setattr(multi, 'accepted_binding', lambda *args: dict(
        T_world_object_candidate=np.eye(4).tolist(), source_inputs={}))
    monkeypatch.setattr(hardware_registration, 'validate_per_arm_binding', lambda *args: None)
    calls = []

    async def verify(view, world_pose, description, output, *, dimensions):
        calls.append(output)
        for name in multi.PROJECTION_IMAGES:
            (output/name).write_bytes(b'synthetic image evidence')
        status = 'contradicted' if len(calls) == 1 and scenario in {'contradicted', 'two_fits'} else 'confirmed'
        return dict(status=status, reason='Synthetic observation.')

    monkeypatch.setattr(multi, 'projected_verification', verify)
    precheck = tmp_path/'projected'
    asyncio.run(multi.save_projected_verification(manifest, precheck))
    if scenario == 'changed_pixels':
        Path(views['oak4']['image']).write_text('another frame')
    elif scenario == 'changed_overlay':
        (precheck/multi.PROJECTION_IMAGES[1]).write_bytes(b'another overlay')
    elif scenario == 'two_fits':
        second_pose = tmp_path/'oak4-pose.json'
        second_pose.write_text('{}')
        views['oak4']['pose'] = str(second_pose)

    output = tmp_path/'combined'
    if scenario == 'contradicted':
        with pytest.raises(ValueError, match='second view visibly contradicts'):
            multi.combine(manifest, output, prechecked=precheck)
    else:
        result = multi.combine(manifest, output, prechecked=precheck)
        assert result['mode'] == ('primary_checked' if scenario == 'two_fits' else 'single_confirmed')
        assert result['primary_camera'] == ('oak4' if scenario == 'two_fits' else 'oak_usb')
    decision = multi.read_json(output/'decision.json')
    assert (decision.get('verification_origin') == 'speculative') is (scenario in {'accepted', 'contradicted'})
    assert calls == ([precheck, output] if scenario.startswith('changed_') else [precheck])
