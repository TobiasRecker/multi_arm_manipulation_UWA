import asyncio
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'tools'))
import carton_geometry as geometry
import carton_geometry_agent as agent


def fixture():
    # Calibrated camera above the table, looking down. One unequal mesh corner.
    ctx = dict(K=[[1200, 0, 800], [0, 1200, 600], [0, 0, 1]], D=[0]*5,
               image_size=[1600, 1200], image_window=[0, 0, 1600, 1200],
               T_camera_table=[[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 2], [0, 0, 0, 1]],
               model_corners_m=[[0, 0, .163], [.404, 0, .163], [.404, .342, .159], [0, .342, .163]])
    angle = .47
    R = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    model = np.array(ctx['model_corners_m'])
    points = model.copy()
    points[:, :2] = model[:, :2] @ R.T + [-.25, -.2]
    T = np.array(ctx['T_camera_table'])
    camera = points @ T[:3, :3].T + T[:3, 3]
    pixels = camera[:, :2]/camera[:, 2, None]*1200 + [800, 600]
    yx = np.rint((pixels/[1600, 1200]*1000)[:, ::-1]).astype(int).tolist()
    return ctx, yx, points[:, :2].mean(0)


@pytest.mark.parametrize('reverse,shift', [(a, b) for a in [False, True] for b in range(4)])
def test_recovers_current_metric_centre_from_cyclic_landmarks(reverse, shift):
    ctx, corners, centre = fixture()
    corners = np.roll(np.asarray(corners)[::-1] if reverse else corners, shift, axis=0).tolist()
    result = geometry.evaluate(ctx, corners)
    assert result['success']
    T = np.array(result['T_table_object'])
    recovered = T[:2, :2] @ np.array(ctx['model_corners_m'])[:, :2].mean(0) + T[:2, 3]
    assert np.linalg.norm(recovered-centre) < .002
    assert max(result['corner_error_mm']) < 2
    assert not result['absolute_accuracy_validated']


def test_bad_B_is_rejected_without_silently_dropping_it():
    ctx, corners, _ = fixture()
    corners[1][1] += 55
    result = geometry.evaluate(ctx, corners)
    assert not result['success']
    assert len(result['corner_error_mm']) == 4
    assert result['max_corner_error_mm'] > 10


def test_corner_pilot_changes_only_the_corner_limit():
    ctx, corners, _ = fixture()
    pixels = np.asarray(corners)
    centre = pixels.mean(axis=0)
    expanded = np.rint(centre + 1.045 * (pixels-centre)).astype(int).tolist()
    standard = geometry.evaluate(ctx, expanded)
    relaxed = geometry.evaluate(dict(ctx, corner_limit_mm=15), expanded)
    assert 10 < standard['max_corner_error_mm'] < 15
    assert not standard['success'] and relaxed['success']
    assert geometry.should_refine_corners(relaxed)
    assert relaxed['limits'] == dict(corner_error_mm=15, centre_spread_mm=10, angle_spread_deg=2)
    assert relaxed['T_table_object'] == standard['T_table_object']
    too_wide = np.rint(centre + 1.09 * (pixels-centre)).astype(int).tolist()
    assert not geometry.evaluate(dict(ctx, corner_limit_mm=15), too_wide)['success']


def test_landmarks_around_one_wall_are_not_accepted_as_the_whole_rim():
    ctx, corners, _ = fixture()
    corners[2] = [int(.8*corners[1][0]+.2*corners[2][0]), corners[2][1]]
    result = geometry.evaluate(ctx, corners)
    assert not result['success']


@pytest.mark.parametrize('corners', [None, [[0, 0]]*4,
    [[0, 0], [1000, 1000], [0, 1000], [1000, 0]],
    [[0, 0], [0, 1001], [1000, 1000], [1000, 0]],
    [[0., 0], [0, 1000], [1000, 1000], [1000, 0]]])
def test_rejects_invalid_image_coordinates(corners):
    with pytest.raises(ValueError):
        geometry.checked_corners(corners)


def test_feedback_contains_no_target_pixels_or_absolute_pose():
    ctx, corners, _ = fixture()
    feedback = geometry.model_feedback(geometry.evaluate(ctx, corners))
    assert feedback['success']
    assert 'T_table_object' not in feedback and 'T_camera_table' not in feedback
    assert 'projected_rim_corners_2d' not in feedback and 'projected_native_xy' not in feedback


def test_measured_carton_rim_and_collision_use_the_measured_ranges():
    measured = geometry.physical_carton()
    assert measured['dimensions_m'] == pytest.approx([.44, .3425, .18])
    assert measured['collision_dimensions_m'] == pytest.approx([.44, .345, .18])
    assert measured['rim_height_range_m'] == pytest.approx([.175, .18])
    corners = np.asarray(measured['rim_landmarks_m'])
    np.testing.assert_allclose(np.ptp(corners, axis=0), [.44, .3425, 0.])
    np.testing.assert_allclose(corners[:, 2], [.1775]*4)


def test_measured_carton_hint_gives_dimensions_without_projection():
    hint = agent.geometry_hint({'physical_carton': geometry.physical_carton()})
    assert '440 × 342.5 mm' in hint
    assert '175–180 mm' in hint
    assert 'Eckensatz' in hint
    assert agent.geometry_hint({}) == ''


def test_measured_rim_fits_a_lower_side_without_knowing_its_label():
    ctx, _, _ = fixture()
    measured = geometry.physical_carton()
    model = np.array(measured['rim_landmarks_m'])
    ctx.update(model_corners_m=model.tolist(), physical_carton=measured)
    points = model.copy()
    points[:, :2] -= [.35, .22]
    points[:, 2] = [.18, .175, .175, .18]
    transform = np.array(ctx['T_camera_table'], dtype=float)
    uv = cv2.projectPoints(points, cv2.Rodrigues(transform[:3, :3])[0], transform[:3, 3],
                           np.array(ctx['K'], dtype=float), np.zeros(5))[0].reshape(-1, 2)
    corners = np.rint((uv/ctx['image_size']*1000)[:, ::-1]).astype(int).tolist()
    result = geometry.evaluate(ctx, corners)
    assert result['success']
    heights = result['fitted_rim_heights_m']
    assert sorted(heights) == pytest.approx([.175, .175, .18, .18])
    assert any(heights[i] == heights[(i+1) % 4] == .175 for i in range(4))


def test_retry_tiles_map_native_pixels_back_to_the_detail_frame(tmp_path):
    ctx, corners, _ = fixture()
    image = tmp_path/'image.png'
    cv2.imwrite(str(image), np.zeros((1200, 1600, 3), np.uint8))
    windows, crops = agent.detail_tiles(image, ctx, corners)
    assert len(crops) == 8
    mapped = agent.tile_corners(windows, [[500, 500]]*4, ctx['image_window'])
    np.testing.assert_array_equal(mapped, corners)
    wide, _ = agent.detail_tiles(image, ctx, corners, wide=True)
    for small, large in zip(windows, wide, strict=True):
        assert large[0] <= small[0] < small[2] <= large[2]
        assert large[1] <= small[1] < small[3] <= large[3]
        assert large[3] - large[1] > 2 * (small[3] - small[1])



def test_mesh_landmarks_preserve_the_real_unequal_corner_height():
    p = Path(__file__).resolve().parents[2]/'uwa_cell_description/assets/carton_avocado_v1/asset.json'
    points = geometry.mesh_landmarks(p)
    assert points.shape == (4, 3)
    assert .003 < np.ptp(points[:, 2]) < .005


@pytest.mark.parametrize('answer', [dict(action='submit', measurement_id='x', path='/tmp/x'),
    dict(action='execute', command='move'), dict(action='check_geometry', rim_corners_2d=[[0, 0]]*4)])
def test_geometry_actions_cannot_request_files_or_commands(answer):
    with pytest.raises(ValueError):
        agent.parse_action(json.dumps(answer))


def test_model_must_call_checker_before_submitting(tmp_path, monkeypatch):
    ctx, corners, _ = fixture()
    image = tmp_path/'image.png'
    cv2.imwrite(str(image), np.zeros((1200, 1600, 3), np.uint8))
    bad = [list(c) for c in corners]
    bad[1][1] += 55
    replies = iter([dict(action='submit', measurement_id='geometry-1'),
                    dict(action='locate_box',box_2d=[0,0,1000,1000]),
                    dict(action='check_geometry', rim_corners_2d=bad),
                    dict(action='check_geometry', rim_corners_2d=corners),
                    dict(action='uncertain', reason='must not need extra round')])
    prompts = []

    class Client:
        def __init__(self, process): self.text=[]; self.used_tools=False
        async def request(self, method, params):
            if method=='initialize': return {'agentCapabilities': {'promptCapabilities': {'image': True}}}
            if method=='session/new':
                assert params['mcpServers']==[]
                return {'sessionId':'geometry'}
            if method=='session/set_config_option': return {'configOptions':[
                {'id':'model','currentValue':agent.MODEL},{'id':'thought_level','currentValue':agent.EFFORT}]}
            prompts.append(params['prompt'])
            self.text.append(json.dumps(next(replies)))
            return {'stopReason':'end_turn'}
    async def spawn(*args, **kwargs):
        async def communicate(): pass
        return SimpleNamespace(stdin=SimpleNamespace(close=lambda:None),communicate=communicate)
    monkeypatch.setattr(agent.asyncio,'create_subprocess_exec',spawn)
    result=asyncio.run(agent.observe(image,ctx,tmp_path,client_factory=Client))
    assert result['measurement_id']=='geometry-2'
    assert 'Submit must reference' in prompts[1][0]['text']
    assert 'check_geometry' in prompts[3][0]['text']
    assert len(prompts) == 4
    assert prompts[3][1] == prompts[2][1]
    assert 'projected_rim_corners_2d' not in prompts[3][0]['text']
    audit=json.loads((tmp_path/'hydrogen-geometry.json').read_text())
    assert audit['auto_submitted'] is True and audit['selected_measurement_id'] == 'geometry-2'
    assert all('raw_response' in r for r in audit['rounds'])


@pytest.mark.parametrize('mode', ['rgbd', 'rgbd_hq'])
def test_depth_uses_its_own_projection_and_local_table_plane(tmp_path,monkeypatch,mode):
    import carton_depth_geometry as depth_tool
    from types import ModuleType
    old=ModuleType('register_carton_from_oak')
    old.right_board_observation=lambda image:(np.empty((0,3)),np.empty((0,2)))
    def no_board(*args): raise ValueError('Board occluded')
    old.validate_visible_board_projection=no_board
    monkeypatch.setitem(sys.modules,'register_carton_from_oak',old)
    ctx,corners,_=fixture();ctx.update(device_id='1479883285',focus=107,floor_z_m=.003,T_camera_board=np.eye(4).tolist())
    measured=geometry.evaluate(ctx,corners);Tct=np.asarray(ctx['T_camera_table']);Tco=Tct@np.asarray(measured['T_table_object'])
    polygon=depth_tool.projected_polygon([[x,y,.003] for x,y in [(.3*.404,.3*.342),(.7*.404,.3*.342),(.7*.404,.7*.342),(.3*.404,.7*.342)]],Tco,np.asarray(ctx['K'],float))
    depth=np.full((1200,1600),2000,np.uint16);mask=np.zeros(depth.shape,np.uint8)
    cv2.fillConvexPoly(mask,polygon,255);depth[mask>0]=1997
    depth[450:455,650:655]=0  # Invalid stereo remains invalid, no filling.
    cv2.imwrite(str(tmp_path/'rgb.png'),np.zeros((1200,1600,3),np.uint8));cv2.imwrite(str(tmp_path/'depth.png'),depth)
    stamp='2026-11-26T06:00:00+00:00'
    metadata=dict(success=True,kind='rgbd',mode=mode,device_id=ctx['device_id'],requested_focus=107,started_at=stamp,
        projection=dict(K=ctx['K'],depth_K=ctx['K'],D=[0]*5,size=[1600,1200],coordinate_frame='CAM_A undistorted optical: X right, Y down, Z forward'),
        pairs=[dict(index=0,actual_focus=107,rgb_path='rgb.png',depth_path='depth.png')])
    if mode=='rgbd_hq':
        metadata['hq']=dict(metadata['pairs'].pop(),sample_kind='static_rgb_stereo_hdr')
    (tmp_path/'metadata.json').write_text(json.dumps(metadata));(tmp_path/'native.json').write_text(json.dumps(dict(started_at=stamp)))
    result=depth_tool.check_depth(tmp_path,ctx,measured,tmp_path/'native.json')
    assert result['status']=='measured' and not result['depth_used_for_pose']
    assert result['relative_floor_height_median_mm']==pytest.approx(3,abs=.05)
    assert result['per_frame'][0]['sample_kind']==('static_rgb_stereo_hdr' if mode=='rgbd_hq' else 'single_aligned_frame')
    assert result['camera_reference_check']['status']=='unavailable'
    metadata['projection']['depth_K']=[[1,0,0],[0,1,0],[0,0,1]]
    (tmp_path/'metadata.json').write_text(json.dumps(metadata))
    with pytest.raises(ValueError,match='projection'):
        depth_tool.check_depth(tmp_path,ctx,measured,tmp_path/'native.json')


def test_live_geometry_mode_does_not_invoke_print_matching(tmp_path,monkeypatch):
    import run_carton_program as runner
    called=[]
    monkeypatch.setattr(runner,'offline_tool',lambda script,*args,**kwargs:called.append(script) or [script,*args])
    monkeypatch.setattr(runner,'logged_command',lambda *args,**kwargs:'')
    def forbidden(*args,**kwargs): raise AssertionError('Print fitting must not be called')
    monkeypatch.setattr(runner,'register_attempt',forbidden)
    config=dict(localization_method='mesh_landmarks',intrinsics=tmp_path/'K',camera_session=tmp_path/'session')
    result=runner.register_current_carton(config,runner.Progress(tmp_path),tmp_path,tmp_path/'image',tmp_path/'meta')
    assert result==tmp_path/'registration-geometry/object-pose.json'
    assert called==['register_carton_geometry.py']
    runner.refine_cross_view(config,None,None,{})


def test_staged_geometry_requires_its_own_sources_and_camera_session(tmp_path):
    import run_carton_cycle as cycle
    args=SimpleNamespace(image=tmp_path/'image',metadata=tmp_path/'metadata',intrinsics=tmp_path/'K',camera_session=tmp_path/'session')
    paths=cycle.registration_source_paths(args,dict(localization_method='mesh_landmarks',depth_evidence=True,
                                                   physical_carton=geometry.physical_carton()))
    names={p.name for p in paths}
    assert {'register_carton_geometry.py','carton_geometry.py','carton_geometry_agent.py',
            'carton_depth_geometry.py','PROMPT_CARTON_GEOMETRY.md','carton.dae','asset.json',
            'physical_dimensions.json'}<=names
    assert 'register_carton_from_oak.py' not in names and 'reference.npz' not in names
    args.camera_session=None
    with pytest.raises(ValueError,match='original camera session'):
        cycle.registration_source_paths(args,dict(localization_method='mesh_landmarks'))
    with pytest.raises(ValueError,match='Unknown'):
        cycle.registration_source_paths(args,dict(localization_method='invented'))


def test_legacy_staged_texture_binding_keeps_its_reference_checks(tmp_path):
    import run_carton_cycle as cycle
    args=SimpleNamespace(image=tmp_path/'image',metadata=tmp_path/'metadata',intrinsics=tmp_path/'K',camera_session=None)
    names={p.name for p in cycle.registration_source_paths(args,{})}
    assert {'register_carton_from_oak.py','reference.npz'}<=names


def _mock_acp(replies, prompts):
    class Client:
        def __init__(self, _process):
            self.text = []
            self.used_tools = False

        async def request(self, method, params):
            if method == 'initialize':
                return {'agentCapabilities': {'promptCapabilities': {'image': True}}}
            if method == 'session/new':
                return {'sessionId': 'geometry'}
            if method == 'session/set_config_option':
                return {'configOptions': [
                    {'id': 'model', 'currentValue': agent.MODEL},
                    {'id': 'thought_level', 'currentValue': agent.EFFORT},
                ]}
            prompts.append(params['prompt'])
            self.text.append(json.dumps(next(replies)))
            return {'stopReason': 'end_turn'}

    return Client


def test_observe_stops_immediately_after_third_failed_check_without_extra_round(tmp_path, monkeypatch):
    ctx, corners, _ = fixture()
    image = tmp_path / 'image.png'
    cv2.imwrite(str(image), np.zeros((1200, 1600, 3), np.uint8))
    bad = [list(c) for c in corners]
    bad[1][1] += 55
    prompts = []
    replies = iter([
        dict(action='locate_box', box_2d=[0, 0, 1000, 1000]),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='uncertain', reason='must never be requested'),
    ])

    async def spawn(*args, **kwargs):
        async def communicate():
            pass

        return SimpleNamespace(stdin=SimpleNamespace(close=lambda: None), communicate=communicate, returncode=0)

    monkeypatch.setattr(agent.asyncio, 'create_subprocess_exec', spawn)
    out = tmp_path / 'exhausted'
    out.mkdir()
    with pytest.raises(RuntimeError, match='Three geometry calls exhausted'):
        asyncio.run(agent.observe(image, ctx, out, client_factory=_mock_acp(replies, prompts)))
    assert len(prompts) == 4
    audit = json.loads((out / 'hydrogen-geometry.json').read_text())
    assert len(audit['rounds']) == 4 and not audit.get('stopped_early_peer_accepted')


def test_observe_caps_at_two_failed_checks_only_when_peer_flag_exists(tmp_path, monkeypatch):
    ctx, corners, _ = fixture()
    image = tmp_path / 'image.png'
    cv2.imwrite(str(image), np.zeros((1200, 1600, 3), np.uint8))
    bad = [list(c) for c in corners]
    bad[1][1] += 55
    flag = tmp_path / 'peer-accepted'
    flag.write_text('oak_usb\n')
    prompts = []
    replies = iter([
        dict(action='locate_box', box_2d=[0, 0, 1000, 1000]),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=corners),
    ])

    async def spawn(*args, **kwargs):
        async def communicate():
            pass

        return SimpleNamespace(stdin=SimpleNamespace(close=lambda: None), communicate=communicate, returncode=0)

    monkeypatch.setattr(agent.asyncio, 'create_subprocess_exec', spawn)
    out = tmp_path / 'peer_early'
    out.mkdir()
    with pytest.raises(RuntimeError, match='peer camera already accepted'):
        asyncio.run(agent.observe(image, ctx, out, client_factory=_mock_acp(replies, prompts), peer_accepted_flag=flag))
    assert len(prompts) == 3
    audit = json.loads((out / 'hydrogen-geometry.json').read_text())
    assert audit.get('stopped_early_peer_accepted') is True

    # Without the peer flag present, the 3rd check still runs and succeeds.
    flag.unlink()
    prompts2 = []
    replies2 = iter([
        dict(action='locate_box', box_2d=[0, 0, 1000, 1000]),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=bad),
        dict(action='check_geometry', rim_corners_2d=corners),
    ])
    out2 = tmp_path / 'no_peer_flag'
    out2.mkdir()
    result = asyncio.run(agent.observe(image, ctx, out2, client_factory=_mock_acp(replies2, prompts2), peer_accepted_flag=flag))
    assert result['measurement_id'] == 'geometry-3' and len(prompts2) == 4


def test_propose_carton_roi_handles_blank_and_synthetic_cardboard():
    from PIL import Image

    ctx = dict(image_size=[1600, 1200], image_window=[0, 0, 1600, 1200])
    blank = Image.fromarray(np.full((1200, 1600, 3), 230, np.uint8))
    assert geometry.propose_carton_roi(blank, ctx) is None

    # Synthetic white table with central brown cardboard + green print + black rim edges.
    canvas = np.full((1200, 1600, 3), 225, np.uint8)
    canvas[420:720, 560:940] = (145, 110, 75)   # RGB brown cardboard (BGR -> Hue ~15)
    canvas[620:720, 560:940] = (235, 235, 235)  # printed white wall
    canvas[640:700, 620:880] = (55, 145, 50)    # RGB green logo
    cv2.rectangle(canvas, (560, 420), (940, 720), (35, 35, 35), 4)
    roi = geometry.propose_carton_roi(Image.fromarray(canvas), ctx)
    assert roi is not None
    x0, y0, x1, y1 = roi
    assert x0 <= 560 and y0 <= 420 and x1 >= 940 and y1 >= 720


def test_refine_corners_local_snaps_near_miss_to_real_image_corner():
    from PIL import Image

    ctx, corners, _ = fixture()
    canvas = np.full((1200, 1600, 3), 220, np.uint8)
    px = geometry.native_pixels(ctx, corners).astype(int)
    cv2.fillPoly(canvas, [px], (135, 100, 70))
    cv2.polylines(canvas, [px], True, (25, 25, 25), 3)
    pil_img = Image.fromarray(canvas)

    near_miss = [list(c) for c in corners]
    near_miss[0][1] = min(1000, near_miss[0][1] + 8)  # ~12.8px (inside radius_px=14, >10mm max error)
    raw_res = geometry.evaluate(ctx, near_miss)
    assert not raw_res['success'] and 10.0 < raw_res['max_corner_error_mm'] <= 18.0

    snapped, snapped_res, info = geometry.refine_corners_local(pil_img, ctx, near_miss, raw_res)
    assert info is not None and info['applied'] is True
    assert snapped_res['success'] is True and snapped_res['max_corner_error_mm'] <= 10.0

    # Far-off proposal (>18mm) must NOT trigger local snapping.
    far_off = [list(c) for c in corners]
    far_off[0][1] = min(1000, far_off[0][1] + 25)
    far_res = geometry.evaluate(ctx, far_off)
    unchanged, unchanged_res, far_info = geometry.refine_corners_local(pil_img, ctx, far_off, far_res)
    assert unchanged == far_off and far_info is None and unchanged_res is far_res

    # Blank image with no corners: leave raw corners untouched with applied=False.
    blank_res_c, blank_res, blank_info = geometry.refine_corners_local(
        Image.fromarray(np.full((1200, 1600, 3), 220, np.uint8)), ctx, near_miss, raw_res
    )
    assert blank_res_c == near_miss and blank_res is raw_res and blank_info['applied'] is False


def test_observe_skips_locate_box_with_local_roi_and_falls_back_on_uncertain(tmp_path, monkeypatch):
    ctx, corners, _ = fixture()
    image = tmp_path / 'image.png'
    cv2.imwrite(str(image), np.zeros((1200, 1600, 3), np.uint8))

    monkeypatch.setattr(agent, 'propose_carton_roi', lambda _img, _ctx: [0, 0, 1600, 1200])

    async def spawn(*args, **kwargs):
        async def communicate():
            pass

        return SimpleNamespace(stdin=SimpleNamespace(close=lambda: None), communicate=communicate, returncode=0)

    monkeypatch.setattr(agent.asyncio, 'create_subprocess_exec', spawn)

    # 1) Direct first-round check_geometry succeeds without locate_box.
    prompts = []
    replies = iter([dict(action='check_geometry', rim_corners_2d=corners)])
    out1 = tmp_path / 'direct'
    out1.mkdir()
    result = asyncio.run(agent.observe(image, dict(ctx), out1, client_factory=_mock_acp(replies, prompts)))
    assert result['measurement_id'] == 'geometry-1' and len(prompts) == 1
    audit1 = json.loads((out1 / 'hydrogen-geometry.json').read_text())
    assert audit1['local_roi_window'] == [0, 0, 1600, 1200] and not audit1.get('local_roi_fallback')

    # 2) If Gemini replies uncertain on the local ROI, fall back cleanly to overview + locate_box.
    prompts2 = []
    replies2 = iter([
        dict(action='uncertain', reason='corner clipped'),
        dict(action='locate_box', box_2d=[0, 0, 1000, 1000]),
        dict(action='check_geometry', rim_corners_2d=corners),
    ])
    out2 = tmp_path / 'fallback'
    out2.mkdir()
    result2 = asyncio.run(agent.observe(image, dict(ctx), out2, client_factory=_mock_acp(replies2, prompts2)))
    assert result2['measurement_id'] == 'geometry-1' and len(prompts2) == 3
    audit2 = json.loads((out2 / 'hydrogen-geometry.json').read_text())
    assert audit2.get('local_roi_fallback') is True
