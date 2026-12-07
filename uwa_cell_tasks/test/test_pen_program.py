"""Pen geometry, fallback contract and library/review isolation; no camera or robot calls."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

REPO=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(REPO/'tools'))
import pen_grasp_vision as vision
import run_pen_program as runner
from uwa_cell_tasks.motion_review import ReviewStore,TASK

spec=importlib.util.spec_from_file_location('pen_library',REPO/'scripts/skill_library_server.py')
library=importlib.util.module_from_spec(spec);spec.loader.exec_module(library)
DEFINITION=json.loads((REPO/'config/pen_programs/pen-left-rear-v1.json').read_text())


def synthetic():
    optics=dict(device_id='18443010314F3B1300',focus=112,image_size=[4056,3040],K=[[3000,0,2028],[0,3000,1520],[0,0,1]],D=[0]*5)
    # Camera looks down at the upright pen; the side is visible at an oblique angle.
    Twc=np.eye(4);Twc[:3,:3]=Rotation.from_euler('xyz',[150,0,15],degrees=True).as_matrix();Twc[:3,3]=[0,-.5,1.6]
    Two=np.eye(4);Two[:3,:3]=Rotation.from_euler('z',.4).as_matrix();Two[:3,3]=[0,0,.5]
    Tco=np.linalg.inv(Twc)@Two
    points=vision.marker_points(DEFINITION,1,3)
    pixels=cv2.projectPoints(points,cv2.Rodrigues(Tco[:3,:3])[0],Tco[:3,3],np.array(optics['K'],float),np.zeros(5))[0].reshape(-1,2)
    return optics,Twc,Two,pixels


def test_two_perpendicular_markers_recover_metric_pose_and_code_rotations(monkeypatch):
    optics,Twc,Two,pixels=synthetic()
    monkeypatch.setattr(vision,'detect',lambda *a:({97:pixels[:4],96:pixels[4:]},{'ids':[97,96]}))
    pose,_=vision.locate(np.zeros((3040,4056,3),np.uint8),optics,Twc,DEFINITION)
    assert np.allclose(pose['T_world_adapter'],Two,atol=1e-7)
    assert pose['quarter_turns']==[1,3] and pose['reprojection_rms_px']<1e-6


def test_no_pose_from_missing_marker_or_unconfirmed_mount(monkeypatch):
    optics,Twc,_,pixels=synthetic()
    monkeypatch.setattr(vision,'detect',lambda *a:({97:pixels[:4]},{}))
    with pytest.raises(ValueError,match='Both pen markers'):vision.locate(None,optics,Twc,DEFINITION)
    definition=copy.deepcopy(DEFINITION);definition['mount']['centered_confirmed']=False
    with pytest.raises(ValueError,match='mounting'):vision.locate(None,optics,Twc,definition)


def test_bad_two_marker_geometry_cannot_be_accepted(monkeypatch):
    optics,Twc,_,pixels=synthetic();pixels[4:]+=np.array([0,100])
    monkeypatch.setattr(vision,'detect',lambda *a:({97:pixels[:4],96:pixels[4:]},{}))
    with pytest.raises(ValueError):vision.locate(np.zeros((3040,4056,3),np.uint8),optics,Twc,DEFINITION)


def test_duplicate_ids_rejected_in_native_image(monkeypatch):
    detector=Mock();detector.detectMarkers.return_value=([np.zeros((1,4,2)),np.ones((1,4,2))],np.array([[97],[97]]),[])
    monkeypatch.setattr(cv2.aruco,'ArucoDetector',lambda *a:detector)
    with pytest.raises(ValueError,match='Duplicate'):vision.detect(np.zeros((3040,4056,3),np.uint8),DEFINITION)


@pytest.mark.parametrize('raw',[ '{"status":"found","box_2d":[800,100,400,200]}',
    '{"status":"found","box_2d":[100,100,200,200],"metric_pose":[1,2,3]}',
    '{"status":"absent","box_2d":null}' ])
def test_gemini_cannot_supply_robot_pose_or_invalid_box(raw):
    with pytest.raises(ValueError):vision.parse_roi(raw)


def test_gemini_roi_is_raw_sensor_orientation():
    assert vision.parse_roi('{"status":"found","box_2d":[100,200,300,400]}')==[751,244,1683,972]


def test_fallback_only_guides_native_opencv_remeasurement(tmp_path,monkeypatch):
    image=tmp_path/'native.png';image.write_bytes(b'original-image')
    monkeypatch.setattr(cv2,'imread',lambda _:np.zeros((3040,4056,3),np.uint8))
    monkeypatch.setattr(cv2,'imwrite',lambda *a:True)
    calls=[]
    def measure(im,optics,frame,definition,roi=None):
        calls.append(roi)
        if roi is None:raise ValueError('Occluded in full-frame pass')
        return dict(status='POSE_CANDIDATE'),im
    async def fallback(im,out,reason):return [10,20,100,200]
    monkeypatch.setattr(vision,'locate',measure)
    result=vision.perceive(image,{},np.eye(4),DEFINITION,tmp_path/'result',fallback=fallback)
    assert calls==[None,[10,20,100,200]]
    assert result['image_sha256']==hashlib.sha256(b'original-image').hexdigest()
    assert result['attempts'][-1]['method']=='gemini_roi_opencv_remeasurement'


def test_library_pen_uses_own_availability_not_carton_reference(tmp_path,monkeypatch):
    monkeypatch.setattr(library,'pen_availability',lambda enabled:dict(live_available=enabled,inspect_available=True,live_blocker=None))
    runs=library.Runs(tmp_path,live_config=tmp_path/'live.json')
    monkeypatch.setattr(runs,'camera_status',lambda:dict(calibrate_available=False,live_blocker='OAK4 expired'))
    card=next(p for p in runs.catalog()['programs'] if p['id']==runner.PROGRAM)
    assert card['live_available'] and card['arms']==['Left rear']
    popen=Mock(return_value=Mock(pid=123))
    monkeypatch.setattr(library.subprocess,'Popen',popen);monkeypatch.setattr(library,'Thread',Mock());monkeypatch.setattr(library,'process_stamp',lambda _: 'test')
    runs.start(runner.PROGRAM,'live')
    assert popen.call_args.args[0][1]==str(REPO/'tools/run_pen_program.py')


def test_mock_library_cannot_start_real_pen_movement(tmp_path,monkeypatch):
    monkeypatch.setattr(library,'pen_availability',lambda enabled:dict(live_available=enabled,inspect_available=True,live_blocker='N100 required'))
    with pytest.raises(ValueError,match='N100'):library.Runs(tmp_path).start(runner.PROGRAM,'live')


def test_pen_review_is_separate_from_carton_trust_and_explicit(tmp_path):
    store=ReviewStore(tmp_path);store.area('new',True);store.settings(task=TASK,trust=100)
    meta=dict(task='pen_holder_grasp',stage='motion',risk='high',reason='First pen task',components=['a'*64],
              speed_percent=store.status()['settings']['speed_percent'],arms=['left_rear'],duration_s=1,summary='Pen')
    identifier=store.submit('pen/motion',meta,dict(groups=[]))
    assert not store.claim(identifier)  # Carton trust never authorizes a new pen contact.
    row=store.status()['pending'][0];store.decide(identifier,row['sha256'],'approve')
    assert store.claim(identifier)
    store.begin_component(identifier,'a'*64)
    with pytest.raises(ValueError):store.begin_component(identifier,'a'*64)
    store.finish(identifier,True)
    assert store.status(task='pen_holder_grasp')['settings']['trust']==0


def test_sequence_cannot_target_another_arm_or_skip_lift(tmp_path,monkeypatch):
    import execute_pen_grasp as execute
    sequence=dict(kind='pen_holder_grasp',arm='right_rear',command_velocity_limit_rad_s=.1,
        segments=[dict(phase=n,arm='left_rear') for n in ('approach','entry','lift')])
    file=tmp_path/'sequence.json';file.write_text(json.dumps(sequence))
    with pytest.raises(ValueError,match='left-rear'):execute.load_sequence(tmp_path,execute.sha(file))
    sequence['arm']='left_rear';sequence['segments'].pop();file.write_text(json.dumps(sequence))
    with pytest.raises(ValueError,match='left-rear'):execute.load_sequence(tmp_path,execute.sha(file))
    with pytest.raises(ValueError,match='changed'):execute.load_sequence(tmp_path,'0'*64)


@pytest.mark.parametrize('phase,failed_operation',[
    ('approach',None),('approach','activate'),('approach','open'),('contact',None),('contact','close'),('contact','empty')])
def test_reviewed_execution_order_and_failed_gripper_stops_sequence(tmp_path,monkeypatch,phase,failed_operation):
    import execute_pen_grasp as execute
    from contextlib import contextmanager
    from types import SimpleNamespace
    from uwa_cell_motion import minimal_execution
    from uwa_cell_tasks import minimal_reviewed_execution
    events=[]
    start={'j':0.}
    cfg={};plan=lambda n:dict(config=cfg,inventory='fixture',hardware_binding='binding',mesh_sha256={},request=dict(start=start),
                            trajectory=dict(duration_s=1.,points=[],label=n))
    plans=[plan(n) for n in ('approach','entry','lift')]
    sequence=dict(arm='left_rear',scene_session='session',command_velocity_limit_rad_s=.1,tcp_limit_m_s=.25/3,
        start=start,robot_description='<robot/>',total_duration_s=3.,qualification='fixture',definition=DEFINITION,
        segments=[dict(phase=n,sha256=str(i)*64) for i,n in enumerate(('approach','entry','lift'))])
    monkeypatch.setattr(execute,'require_domain',lambda _:None)
    monkeypatch.setattr(execute,'load_sequence',lambda *a:(sequence,plans))
    monkeypatch.setattr(execute,'minimal_enabled',lambda:True)
    monkeypatch.setattr(execute,'motion_context',lambda:__import__('contextlib').nullcontext())
    monkeypatch.setattr(execute,'HardwareProblem',lambda *a:SimpleNamespace(binding='binding',spheres=SimpleNamespace(geometry=SimpleNamespace(assets={})),cfg={}))
    client=Mock(owned=set());client.connect.side_effect=lambda:events.append('connect')
    client.protection_status=dict(paused=False,generation=3,arms=dict(left_rear=dict(
        confirmed=True,paused=False,generation=3,factor=1.)))
    monkeypatch.setattr(minimal_execution,'MinimalHardwareClient',lambda *a:client)
    store=Mock();store.status.return_value=dict(area_released=True,session_id='session',settings=dict(speed_percent=100/3))
    store.begin_component.side_effect=lambda *a:events.append('bound-dispatch')
    monkeypatch.setattr(execute,'ReviewStore',lambda:store)
    @contextmanager
    def approval(s,operation,meta,preview):
        events.append('approved-'+meta['stage'])
        assert meta['risk']=='high' and meta['arms']==['left_rear']
        yield 'review'
    monkeypatch.setattr(execute,'approval',approval)
    class Gripper:
        def __init__(self,arm):assert arm=='left_rear'
        def __enter__(self):return self
        def __exit__(self,*a):pass
        def command(self,operation,feedback):
            events.append(operation)
            feedback(dict(registers=dict(ACT=1,STA=3,FLT=0,FOR=255,SPE=255)))
            if failed_operation==operation:raise RuntimeError(operation+' failed')
            return dict(success=True,contact_detected=failed_operation!='empty')
        def activate(self,feedback=None):return self.command('activate',feedback)
        def open(self,feedback=None,**kw):return self.command('open',feedback)
        def close_gripper(self,**kw):
            return self.command('close',kw['feedback'])
    monkeypatch.setattr(execute,'GripperClient',Gripper)
    monkeypatch.setattr(execute,'follow_frozen',lambda c,p,r:events.append(p['trajectory']['label']))
    monkeypatch.setattr(execute,'photo_packet',lambda *a:dict(original_sha256='f'*64))
    monkeypatch.setattr(minimal_reviewed_execution,'_start_matches',lambda *a:events.append('start-match'))
    out=tmp_path/'execution';out.mkdir()
    if phase=='contact':
        (out/'workflow.json').write_text(json.dumps(dict(success=True,phase='WAITING_VISUAL_REVIEW',sequence_sha256='s'*64,
            entry_finished_unix=0.,arm_commands=[],finger_commands=[])))
    args=SimpleNamespace(plans=tmp_path,output=out,phase=phase,sequence_sha256='s'*64,entry=tmp_path/'entry')
    if failed_operation=='empty':
        with pytest.raises(RuntimeError,match='no object contact; no lift sent'):execute.run(args)
        report=json.loads((out/'workflow.json').read_text())
        assert report['phase']=='NO_OBJECT_CONTACT' and report['success'] is False
        assert events.count('close')==1 and 'lift' not in events and 'open' not in events
    elif failed_operation:
        with pytest.raises(RuntimeError,match=failed_operation+' failed'):execute.run(args)
        report=json.loads((out/'workflow.json').read_text())
        assert report['phase']=='GRIPPER_'+failed_operation.upper()+'_FAILED'
        assert report['success'] is False
        failed=report['finger_commands'][-1]
        assert failed['operation']==failed_operation and failed['phase']=='FAILED'
        assert failed['last_feedback']['registers']['FOR']==255
        assert events.count(failed_operation)==1
        assert 'entry' not in events and 'lift' not in events
        if failed_operation=='activate':assert 'open' not in events
        if failed_operation=='close':assert 'open' not in events
    else:
        execute.run(args)
        if phase=='approach':
            assert events.index('approved-motion')<events.index('approach')<events.index('activate')<events.index('open')<events.index('entry')
            assert 'close' not in events and 'lift' not in events
        else:assert events.index('approved-contact')<events.index('start-match')<events.index('close')<events.index('lift')


def test_plan_only_stops_before_any_execution_upload_or_review(tmp_path,monkeypatch):
    from uwa_cell_control import n100_usb_camera
    camera_file=tmp_path/'camera.json';camera_file.write_text('{}')
    session=tmp_path/'session.json';session.write_text('{}')
    monkeypatch.setattr(runner,'config',lambda:(DEFINITION,dict(camera_session=session,intrinsics=camera_file,focus=112)))
    observation=tmp_path/'observation';observation.mkdir();(observation/'snapshot.json').write_text('{"area_session":"test"}')
    monkeypatch.setattr(runner,'observe',lambda *a:observation)
    camera=Mock();monkeypatch.setattr(n100_usb_camera,'N100UsbCamera',lambda *a:camera)
    monkeypatch.setattr(runner,'wait_camera',lambda *a:None)
    monkeypatch.setattr(runner,'capture',lambda *a:tmp_path/'initial-photo')
    monkeypatch.setattr(runner,'offline_tool',lambda *a:['planner'])
    monkeypatch.setattr(runner,'n100',lambda *a:['review-status'])
    def command(cmd,*a,**kw):
        if cmd==['review-status']:return '{"settings":{"speed_percent":33.333333333333336}}'
        assert cmd[0]=='planner' and '--snapshot' in cmd and '--context' in cmd
        plans=tmp_path/'plans';plans.mkdir();(plans/'sequence.json').write_text('{"total_duration_s":12,"qualification":"fixture"}')
        return ''
    monkeypatch.setattr(runner,'logged_command',command)
    monkeypatch.setattr(runner,'upload',Mock(side_effect=AssertionError('Plan-only must not stage execution')))
    monkeypatch.setattr(runner,'remote_review',Mock(side_effect=AssertionError('Plan-only must not request motion or close')))
    result=runner.run('plan',runner.Progress(tmp_path))
    assert result['duration_s']==12 and result['arm']=='left_rear'
    assert 'no robot or gripper commands' in result['motion'].lower()
    camera.stop.assert_called_once()


def test_remote_preflight_error_is_preserved_without_redispatch(tmp_path,monkeypatch):
    from unittest.mock import MagicMock
    (tmp_path/'execution-helpers.json').write_text('{}')
    process=MagicMock()
    process.__enter__.return_value=process
    process.stdout=['Traceback (most recent call last):\n',
                    'ValueError: Work area changed since planning; capture and plan again\n']
    process.wait.return_value=1
    popen=Mock(return_value=process)
    monkeypatch.setattr(runner.subprocess,'Popen',popen)
    monkeypatch.setattr(runner,'n100',lambda *a:['fixture'])
    monkeypatch.setattr(runner,'download',lambda *a:None)  # Existing empty remote output directory.
    with pytest.raises(RuntimeError,match='Work area changed since planning'):
        runner.remote_review(runner.Progress(tmp_path),'fixture','approach','s'*64)
    popen.assert_called_once()


def test_symmetric_grasp_candidates_compare_short_rotation_before_path_search():
    from types import SimpleNamespace
    from scipy.spatial.transform import Rotation
    import prepare_pen_grasp as compiler
    names=compiler.joint_names('left_rear')
    initial=np.array([0.,-1.8,1.9,-1.6,-1.57,-1.44])
    start=dict(zip(names,initial))
    adapter=np.eye(4);adapter[:3,:3]=Rotation.from_euler('z',98,degrees=True).as_matrix()
    calls=[]
    def ik(arm,state,pose):
        calls.append(pose)
        goal=initial.copy();goal[-1]+=np.radians(175 if len(calls)==1 else -5)
        return [goal]
    candidates,errors=compiler.grasp_candidates(SimpleNamespace(ik=ik),start,adapter,DEFINITION,np.eye(4))
    assert len(calls)==2 and not errors
    assert candidates[0]['symmetry_sign']==-1
    assert candidates[0]['wrist_3_delta_deg']==pytest.approx(-5)
    assert candidates[1]['wrist_3_delta_deg']==pytest.approx(175)


def test_left_board_reference_uses_current_image_without_changing_right_session(tmp_path):
    import prepare_pen_grasp as compiler
    import yaml
    cfg=yaml.safe_load((REPO/'uwa_cell_description/config/hardware_charuco_pro_v1.yaml').read_text())['charuco']
    board=cv2.aruco.CharucoBoard((10,7),.05,.036,cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250),np.arange(35,dtype=np.int32))
    board.setLegacyPattern(cfg.get('legacy_pattern',False))
    optics=dict(image_size=[4056,3040],K=[[3000,0,2028],[0,3000,1520],[0,0,1]],D=[0]*5)
    tc=np.eye(4);tc[:3,:3]=Rotation.from_euler('xyz',[.1,.2,.05]).as_matrix();tc[:3,3]=[-.14,-.1,1.3]
    corners=np.array([[0,0,0],[.50,0,0],[.50,.35,0],[0,.35,0]],float)
    uv=cv2.projectPoints(corners,cv2.Rodrigues(tc[:3,:3])[0],tc[:3,3],np.array(optics['K'],float),np.zeros(5))[0].reshape(-1,2)
    warp=cv2.getPerspectiveTransform(np.array([[0,0],[1999,0],[1999,1399],[0,1399]],np.float32),uv.astype(np.float32))
    image=tmp_path/'pen.png'
    cv2.imwrite(str(image),cv2.warpPerspective(board.generateImage((2000,1400)),warp,(4056,3040),borderValue=255))
    xml='<robot name="fixture"><link name="world"/>'
    for side,x in [('left',-.9),('right',0.)]:
        xml+=f'<link name="{side}_charuco"/><joint name="{side}" type="fixed"><parent link="world"/><child link="{side}_charuco"/><origin xyz="{x} 0 .9"/></joint>'
    xml+='</robot>'
    twl=np.eye(4);twl[:3,3]=[-.9,0,.9];expected=twl@np.linalg.inv(tc)
    wrong=expected.copy();wrong[0,3]+=.04
    twr=np.eye(4);twr[:3,3]=[0,0,.9]
    session=dict(T_camera_board=(np.linalg.inv(wrong)@twr).tolist());original=copy.deepcopy(session)
    frame,audit=compiler.camera_frame(xml,session,image,optics,dict(reference_board='left'),tmp_path)
    assert np.linalg.norm(frame[:3,3]-expected[:3,3])<.005
    assert audit['camera_translation_from_right_session_m'][0]==pytest.approx(-.04,abs=.005)
    assert audit['board']=='left_table_board' and session==original
    cv2.imwrite(str(image),np.full((3040,4056),255,np.uint8))
    with pytest.raises(ValueError,match='checked left-table board fit'):
        compiler.camera_frame(xml,session,image,optics,dict(reference_board='left'),tmp_path)


def test_pen_dispatch_waits_for_existing_resume_ack_and_ramp(monkeypatch):
    import execute_pen_grasp as execute
    from types import SimpleNamespace
    monkeypatch.setattr(execute,'minimal_enabled',lambda:True)
    def status(generation,confirmed,paused,factor):
        return dict(paused=False,generation=10,arms=dict(left_rear=dict(
            generation=generation,confirmed=confirmed,paused=paused,factor=factor)))
    client=SimpleNamespace(protection_status=status(9,False,True,0.))
    updates=iter([status(10,True,False,.5),status(10,True,False,1.)])
    spins=[]
    def spin_once(timeout_sec):
        spins.append(timeout_sec);client.protection_status=next(updates)
    client.spin_once=spin_once
    report={};save=Mock()
    execute.await_pen_controller(client,report,save)
    assert spins==[.05,.05] and save.call_count==1
    assert report['controller_before_dispatch']['arm']['factor']==1.
    assert report['controller_before_dispatch']['arm']['generation']==10
    # Already enabled: no delay and no additional read/service/stop request.
    execute.await_pen_controller(client,report,save)
    assert spins==[.05,.05] and save.call_count==1


@pytest.mark.parametrize('status',[None,{},dict(paused=True),
    dict(paused=False,generation=1,arms={})])
def test_pen_resume_admission_does_not_guess_missing_confirmation(status):
    import execute_pen_grasp as execute
    assert not execute.pen_controller_ready(status)


def test_controller_resume_wait_is_not_presented_as_another_motion_review(tmp_path,monkeypatch):
    from unittest.mock import MagicMock
    (tmp_path/'execution-helpers.json').write_text('{}')
    process=MagicMock();process.__enter__.return_value=process
    process.stdout=['WAITING_CONTROLLER_RESUME\n','CONTROLLER_RESUME_CONFIRMED\n'];process.wait.return_value=0
    popen=Mock(return_value=process)
    monkeypatch.setattr(runner.subprocess,'Popen',popen)
    monkeypatch.setattr(runner,'n100',lambda *a:['fixture'])
    def download(*args):
        (tmp_path/'execution').mkdir()
        (tmp_path/'execution/workflow.json').write_text('{"success":true}')
    monkeypatch.setattr(runner,'download',download)
    progress=Mock(output=tmp_path)
    runner.remote_review(progress,'fixture','approach','s'*64)
    assert [c.args[0] for c in progress.update.call_args_list]==['pen_positioning','pen_positioning']
    assert 'no new motion review' in progress.update.call_args_list[0].args[1]
    popen.assert_called_once()


def test_pen_plan_runs_observe_and_capture_in_parallel_without_extra_speed_ssh(tmp_path, monkeypatch):
    import threading
    from uwa_cell_control import n100_usb_camera
    camera_file=tmp_path/'camera.json';camera_file.write_text('{}')
    session=tmp_path/'session.json';session.write_text('{}')
    monkeypatch.setattr(runner,'config',lambda:(DEFINITION,dict(camera_session=session,intrinsics=camera_file,focus=112)))
    observation=tmp_path/'observation';observation.mkdir()
    (observation/'snapshot.json').write_text('{"area_session":"test","speed_percent":33.333333333333336}')
    barrier=threading.Barrier(2,timeout=2.)
    def par_observe(*a):
        barrier.wait()
        return observation
    def par_wait(*a):
        barrier.wait()
    monkeypatch.setattr(runner,'observe',par_observe)
    camera=Mock();monkeypatch.setattr(n100_usb_camera,'N100UsbCamera',lambda *a:camera)
    monkeypatch.setattr(runner,'wait_camera',par_wait)
    monkeypatch.setattr(runner,'capture',lambda *a:tmp_path/'initial-photo')
    monkeypatch.setattr(runner,'offline_tool',lambda *a:['planner'])
    monkeypatch.setattr(runner,'n100',Mock(side_effect=AssertionError('Must not issue extra review-status SSH call')))
    def command(cmd,*a,**kw):
        assert cmd[0]=='planner'
        plans=tmp_path/'plans';plans.mkdir();(plans/'sequence.json').write_text('{"total_duration_s":12,"qualification":"fixture"}')
        return ''
    monkeypatch.setattr(runner,'logged_command',command)
    result=runner.run('plan',runner.Progress(tmp_path))
    assert result['duration_s']==12
    camera.stop.assert_called_once()
