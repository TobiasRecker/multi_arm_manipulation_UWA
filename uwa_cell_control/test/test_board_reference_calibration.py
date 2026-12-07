"""Fixed-optics automatic-board acquisition, without hardware or simulation."""
from copy import deepcopy
import hashlib
from pathlib import Path

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from uwa_cell_gazebo.configuration import load_layout, nominal_layout_path
from uwa_cell_description.calibration_profile import rigid
from uwa_cell_control import board_reference_calibration as reference

REPO = Path(__file__).resolve().parents[2]
DEFINITION = REPO/'uwa_cell_description/config/hardware_charuco_pro_v1.yaml'


def test_prepared_layout_roundtrip_preserves_robot_optics_and_does_not_use_oak(tmp_path):
    pre_pro=tmp_path/'pre_pro_layout.yaml'
    pre_pro.write_text(yaml.safe_dump({
        'base_layout':str(nominal_layout_path()),
        'calibration_profile':str((REPO/'uwa_cell_description/config/calibration/hardware_20261118_base_fixed_v1/profile.json').resolve()),
    }))
    original=load_layout(pre_pro)
    path=reference.prepare(original,DEFINITION,tmp_path/'prepared')
    prepared=load_layout(path)
    assert prepared['charuco']['dictionary']=='DICT_5X5_250'
    assert prepared['charuco']['squares_x']==10 and prepared['charuco']['squares_y']==7
    assert prepared['charuco']['boards']['left']['center_xyz']==[-.075,0.,.003]
    assert prepared['calibration']==original['calibration']
    assert prepared['robots']==original['robots']
    assert 'external_camera_pair' not in prepared and 'calibration_profile' not in prepared
    assert reference.motion_limits(prepared)==(.1,.2)
    assert reference.motion_limits(original)==(.05,.1)
    assert original['charuco']['dictionary']=='DICT_4X4_100'
    with pytest.raises(FileExistsError):reference.prepare(original,DEFINITION,tmp_path/'prepared')


@pytest.mark.parametrize('rid',['left_rear','right_rear'])
def test_first_view_fits_large_board_and_measured_principal_point(tmp_path,rid):
    from uwa_cell_control.hardware_charuco import first_camera_target
    path=reference.prepare(load_layout(),DEFINITION,tmp_path/'prepared')
    layout=load_layout(path)
    target=first_camera_target(layout,rid,np.eye(4))
    camera=layout['calibration']['robots'][rid]['camera']
    table=layout['robots'][rid]['table'];center=np.asarray(layout['charuco']['boards'][table]['center_xyz'])
    bounds=np.array([[-.2,-.275,0],[.2,-.275,0],[.2,.275,0],[-.2,.275,0]])+center
    points=np.ascontiguousarray((np.c_[bounds,np.ones(4)]@np.linalg.inv(target).T)[:,:3])
    pixels=cv2.projectPoints(points,np.zeros(3),np.zeros(3),np.asarray(camera['camera_matrix']),
                             np.asarray(camera['distortion']))[0].reshape(-1,2)
    width,height=camera['image_size']
    assert np.all(pixels>[12,12]) and np.all(pixels<[width-12,height-12])
    midpoint=(np.linalg.inv(target)@np.r_[center,1])[:3]
    uv=cv2.projectPoints(midpoint[None],np.zeros(3),np.zeros(3),np.asarray(camera['camera_matrix']),
                         np.asarray(camera['distortion']))[0].reshape(2)
    np.testing.assert_allclose(uv,[width/2,height/2],atol=.01)


def synthetic_records():
    layout=load_layout()
    rid='right_rear'; optics=layout['calibration']['robots'][rid]['camera']
    tool_camera=rigid(layout['calibration']['robots'][rid]['fit']['T_tool0_camera'])
    board=np.eye(4);board[:3,:3]=Rotation.from_euler('xyz',[.1,.2,-.2]).as_matrix()
    board[:3,3]=[.1,.15,.4]
    objects=np.array([[i*.05,j*.05,0.] for j in range(1,7) for i in range(1,10)])
    records=[]
    for index in range(41):
        camera_board=np.eye(4)
        camera_board[:3,:3]=Rotation.from_euler('xyz',[
            .25*np.sin(index),.2*np.cos(index*.7),.15*np.sin(index*.3)]).as_matrix()
        camera_board[:3,3]=[-.25+.025*np.sin(index),-.175+.02*np.cos(index),.9+.1*np.sin(index*.2)]
        base_camera=board@np.linalg.inv(camera_board)
        tool=base_camera@np.linalg.inv(tool_camera)
        pixels=cv2.projectPoints(objects,cv2.Rodrigues(camera_board[:3,:3])[0],camera_board[:3,3],
            np.asarray(optics['camera_matrix']),np.asarray(optics['distortion']))[0].reshape(-1,2)
        records.append(dict(sample_id=f'sample_{index:03d}',robot_id=rid,accepted=True,
            role='validation' if index%5==4 else 'fit',object_points=objects.tolist(),
            image_points=pixels.tolist(),T_base_tool0=tool.tolist(),
            camera_settings=dict(focusAuto=False,focus=optics['focus']),
            image_size=optics['image_size'],pixel_sha256=hashlib.sha256(str(index).encode()).hexdigest()))
    layout['board_reference_acquisition']=dict(purpose='fixed_optics_board_reference',
        board_definition_sha256=hashlib.sha256(DEFINITION.read_bytes()).hexdigest())
    return dict(robot_id=rid,layout=layout),records,board


def test_fixed_optics_fit_recovers_only_new_board_without_oak_or_nominal_board_prior():
    metadata,records,wanted=synthetic_records()
    before=deepcopy(metadata)
    result=reference.fit_reference(metadata,records)
    assert result['passed'] and not result['activated'] and not result['external_camera_used']
    assert not result['intrinsics_modified'] and not result['handeye_modified']
    fit=result['robots']['right_rear']
    np.testing.assert_allclose(fit['T_base_board'],wanted,atol=1e-7)
    assert fit['T_tool0_camera']==metadata['layout']['calibration']['robots']['right_rear']['fit']['T_tool0_camera']
    assert metadata==before and fit['validation_count']==8
    metadata['layout']['calibration']['overview_camera']={'untrusted_pose':'settled over the weekend'}
    again=reference.fit_reference(metadata,records)
    np.testing.assert_allclose(again['robots']['right_rear']['T_base_board'],wanted,atol=1e-7)


def test_held_out_images_never_fit_board_and_fail_existing_validation_when_wrong():
    metadata,records,_=synthetic_records()
    first=reference.fit_reference(metadata,records)
    for record in records:
        if record['role']=='validation':
            record['image_points']=(np.asarray(record['image_points'])+[15.,0.]).tolist()
    second=reference.fit_reference(metadata,records)
    np.testing.assert_allclose(first['robots']['right_rear']['T_base_board'],
                               second['robots']['right_rear']['T_base_board'],atol=1e-10)
    assert not second['passed'] and not second['activated']


@pytest.mark.parametrize('change',[dict(focusAuto=True),dict(focus=999)])
def test_fixed_optics_rejects_changed_focus(change):
    metadata,records,_=synthetic_records()
    records[0]['camera_settings'].update(change)
    with pytest.raises(ValueError,match='fixed focus'):reference.fit_reference(metadata,records)


@pytest.mark.parametrize('recalibrated_wrist',[False,True])
def test_candidate_preserves_adopted_base_pair_and_is_never_automatically_active(recalibrated_wrist):
    metadata,records,_=synthetic_records()
    right=reference.fit_reference(metadata,records)
    left=deepcopy(right)
    left['robots']['left_rear']=left['robots'].pop('right_rear')
    adopted=REPO/'uwa_cell_description/config/calibration/hardware_20261118_base_fixed_v1/base_bindings.json'
    if recalibrated_wrist:
        right.update(purpose='wrist_recalibrated_board_reference',intrinsics_modified=True,handeye_modified=True)
        with pytest.raises(ValueError,match='separately passed optics'):
            reference.binding_candidate({'left':left,'right':right},adopted,DEFINITION)
        right['wrist_recalibration']=dict(intrinsics_passed=True,handeye_passed=True,held_out_roles_preserved=True)
    candidate=reference.binding_candidate({'left':left,'right':right},adopted,DEFINITION)
    assert candidate['status']=='candidate_not_activated' and not candidate['activated']
    assert ('right_rear' in candidate['wrist_optics_candidates']) is recalibrated_wrist
    import json
    old=json.loads(adopted.read_text())['robots']
    for side in ('left','right'):
        front,rear=side+'_front',side+'_rear'
        expected=rigid(old[front]['T_base_board'])@np.linalg.inv(rigid(old[rear]['T_base_board']))
        new=candidate['robots']
        actual=rigid(new[front]['T_base_board'])@np.linalg.inv(rigid(new[rear]['T_base_board']))
        np.testing.assert_allclose(actual,expected,atol=1e-12)
    right['board_definition_sha256']='different'
    with pytest.raises(ValueError,match='PRO definition'):
        reference.binding_candidate({'left':left,'right':right},adopted,DEFINITION)


def test_offline_planning_reads_n100_snapshot_without_opening_a_hardware_client(tmp_path):
    import json
    from types import SimpleNamespace
    from uwa_cell_control.handeye_hardware import read_state
    from uwa_cell_gazebo.configuration import ROBOT_IDS,joint_names
    state={j:.2 for rid in ROBOT_IDS for j in joint_names(rid)}
    snapshot=tmp_path/'snapshot.json'
    snapshot.write_text(json.dumps(dict(execution_mode='hardware',start=state)))
    observer,readings=read_state(None,{rid:{} for rid in ROBOT_IDS},SimpleNamespace(state_file=snapshot))
    assert observer is None and set(readings)==set(ROBOT_IDS)
    assert readings['left_rear']['positions']==[.2]*6
    state.pop(joint_names('left_front')[0])
    snapshot.write_text(json.dumps(dict(execution_mode='hardware',start=state)))
    with pytest.raises(ValueError,match='complete finite'):read_state(
        None,{rid:{} for rid in ROBOT_IDS},SimpleNamespace(state_file=snapshot))
