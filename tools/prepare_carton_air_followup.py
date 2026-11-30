#!/usr/bin/env python3
"""Bind a planned new grasp to cached canonical air paths before any approach.

File preparation and an isolated titanpc job only. No robot/gripper commands.
The old completed grasp remains historical; the new start is explicitly future.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time
from urllib.parse import unquote,urlsplit

import numpy as np

REPO=Path(__file__).resolve().parents[1]
WS=REPO.parents[1]
BASE=WS/'setup/tasks/carton-air-demo-20261126'
TEMPLATE=BASE/'input-cache01'


def read(path):return json.loads(Path(path).read_text())
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def stage_reference(path, destination):
    from carton_air_cache import Archive

    archive=Archive(path)
    if archive.manifest.get('version')!=2:
        raise ValueError('A portable sealed air reference is required for the catalog')
    destination.mkdir(parents=True)
    for name in archive.manifest['files']:
        source=archive.verified(name)
        target=destination/source.relative_to(archive.path.parent)
        target.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(source,target)
    shutil.copyfile(archive.path,destination/'reference.json')
    if archive.path.parent.name=='air-followup':
        write(destination/'reference-source.json',dict(run_id=archive.path.parent.parent.name))


def reference_label(path):
    if path is None or not path.is_file():
        return None
    label=dict(path=path.name,sha256=sha(path))
    source=path.with_name('reference-source.json')
    if source.is_file():
        label['run_id']=read(source)['run_id']
    elif path.parent.name=='air-followup':
        label['run_id']=path.parent.parent.name
    return label


def prepare(plan,output,*,exact_reuse=False,references=()):
    from uwa_cell_tasks.reviewed_carton import START_TOLERANCE
    plan=Path(plan).resolve();output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    workflow=read(plan/'workflow.json');lift=read(plan/'weigh-plan/proof.json')
    evidence=read(plan/'high-plan/evidence.json');program_path=Path(workflow['program']['path'])
    definition=read(program_path)
    reference_grip=definition.get('program_id')=='carton-supported-simulation-v1'
    if (workflow.get('phase')!='OFFLINE_APPROACH_PREPARED' or workflow.get('success')is not True
            or workflow.get('execute')is not False or lift.get('success')is not True
            or lift.get('height_m')!=.020 or (not exact_reuse and not reference_grip)
            or sha(program_path)!=workflow['program']['sha256']):
        raise ValueError('A complete checked future grasp approach and weighing lift is required')
    for entry in evidence['inputs'].values():
        if sha(entry['path'])!=entry['sha256']:raise ValueError('Bound grasp input changed')
    pose_path=Path(evidence['inputs']['object_pose']['path']);pose=read(pose_path)
    transforms=pose['world_object_by_arm'];world=np.asarray(transforms['right_front'])
    if not all(np.allclose(world,t,atol=1e-8,rtol=0)for t in transforms.values()):
        raise ValueError('One common two-camera carton registration is required')
    scene_path=Path(evidence['inputs']['contact_scene']['path']);scene=read(scene_path)
    original=read(TEMPLATE/'input.json')
    def geometry(shapes):return [{k:v for k,v in s.items()if k!='uri'}for s in shapes]
    if geometry(scene['shapes'])!=geometry(original['object_shapes']):
        raise ValueError('New grasp and cached air sequence use different carton geometry')
    for shape in scene['shapes']:
        url=urlsplit(shape['uri'])
        if url.scheme!='file' or url.netloc or sha(Path(unquote(url.path)))!=shape['sha256']:
            raise ValueError('New grasp skin source changed')
    review=read(plan/'weigh-plan/review.json')
    if review['model_signature']!=original['model_signature']:
        raise ValueError('New grasp and cached hardware model differ')
    if reference_grip and definition['contact_design']['object_to_tool0']!=original['reference_group']['object_to_tcp']:
        raise ValueError('New contact transforms differ from the qualified simulation grips')
    end=lift['end'];data=copy.deepcopy(original)
    future=world.copy();future[2,3]+=.020
    if exact_reuse:
        from scipy.spatial.transform import Rotation
        from uwa_cell_gazebo.charuco_views import Chain
        from prepare_carton_air_demo import HOLDERS, bundle_description

        # These are the already audited post-lift joint targets, including the
        # idle arms. The new connectors establish the old working posture.
        if set(end)!=set(data['start']) or not np.isfinite(list(end.values())).all():
            raise ValueError('The checked weighing endpoint lacks the complete four-arm state')
        if not (np.isclose(review['joint_limit_rad_s'],.1,rtol=0,atol=1e-12) and
                np.isclose(review['tcp_limit_m_s'],1/12,rtol=0,atol=1e-12)):
            raise ValueError('The current task caps differ from the qualified air-demo caps')
        for name, digest in lift.get('inputs',{}).items():
            if sha(name)!=digest:
                raise ValueError('Bound weighing evidence changed')
        description=bundle_description(TEMPLATE,'original.urdf')
        actual={arm:Chain(description,'world',arm+'_tool0').forward(end) for arm in HOLDERS}
        offsets=data['reference_group']['object_to_tcp'] if reference_grip else {
            arm:(np.linalg.inv(future)@pose).tolist() for arm,pose in actual.items()}
        for arm, measured in actual.items():
            wanted=future@offsets[arm]
            position=np.linalg.norm(measured[:3,3]-wanted[:3,3])
            orientation=Rotation.from_matrix(measured[:3,:3]@wanted[:3,:3].T).magnitude()
            if position>1e-4 or orientation>1e-3:
                raise ValueError(arm+': reviewed weighing endpoint differs from the intended grasp')
        data.update(start=end,offsets=offsets,nominal_jaws=lift['nominal_contact_joints'],
                    planned_contact_model=lift.get('contact_model','outer_hull_nominal_pads'))
    else:
        for arm in ('left_front','left_rear'):
            for joint in data['names'][arm][:6]:
                if abs(end[joint]-data['start'][joint])>START_TOLERANCE:
                    raise ValueError(arm+': idle start changed; cached approach is not reusable')
        for arm in ('right_front','right_rear'):
            for joint in data['names'][arm][:6]:data['start'][joint]=end[joint]
    data['pose']=future.tolist();data['planned_grip_end']=end
    data['planned_grasp_binding']=dict(workflow_sha256=sha(plan/'workflow.json'),
        lift_sha256=sha(plan/'weigh-plan/proof.json'),pose_sha256=sha(pose_path),
        scene_sha256=sha(scene_path),program_sha256=sha(program_path),plan=str(plan))
    bundle=output/'input';shutil.copytree(TEMPLATE,bundle)
    write(bundle/'input.json',data)
    for name in ('prepare_carton_air_demo.py','prepare_carton_air_followup.py',
                 'carton_air_cache.py','task_obstacles.py'):
        shutil.copyfile(REPO/'tools'/name,bundle/name)
    shutil.copyfile(REPO/'tools/qualify_carton_air_demo.py',bundle/'qualify.py')
    rejected=[]
    for index, path in enumerate(references[:3], 1):
        try:
            stage_reference(path,bundle/'references'/f'{index:02d}')
        except (ValueError,KeyError,OSError,TypeError) as error:
            rejected.append(dict(reference=dict(path=Path(path).name),error=str(error)))
    if rejected:
        write(bundle/'reference-rejections.json',rejected)
    write(output/'binding.json',dict(planned_only=True,robot_commands_sent=False,
        start_kind='PLANNED_AFTER_NEW_GRASP_NOT_CURRENT',binding=data['planned_grasp_binding']))
    return bundle


def compute(bundle,output,job,*,exact_reuse=False):
    from run_carton_program import logged_command
    command=['python3',WS/'setup/titanpc/compute.py']
    logged_command([*command,'host-status'],output/'compute-host.log',30)
    action=['bash','/input/qualified-sequence.bash']
    if exact_reuse:
        action=['python3','/input/prepare_carton_air_followup.py','--run-bundle','/input',
                '--output','/output','--exact-reuse']
    logged_command([*command,'submit','--image','planning.sif','--cpus','4','--memory-gib','8',
        '--seconds','1200','cpu',job,bundle,'--',*action],output/'submit.log',240)
    deadline=time.monotonic()+1200
    while True:
        raw=logged_command([*command,'status',job],output/'status.log',30,separate_stdout=True)
        # compute.py reports the state JSON alongside the systemd status text.
        status=None
        for line in raw.splitlines():
            try:value=json.loads(line)
            except ValueError:continue
            if isinstance(value,dict)and 'state'in value:status=value['state']
        if status is None:
            # The CLI's state.json is pretty printed; decode the first JSON object.
            start=raw.find('{')
            if start>=0:
                try:status=json.JSONDecoder().raw_decode(raw[start:])[0].get('state')
                except ValueError:pass
        if status in ('DONE','FAILED','CANCELLED','TIMED_OUT'):
            break
        if time.monotonic()>deadline:raise TimeoutError('Offline followup qualification did not finish')
        time.sleep(3.)
    logged_command([*command,'fetch',job,output/'result'],output/'fetch.log',240)
    result=output/'result/output'
    if status!='DONE':
        rejection=result/'reuse-attempts.json'
        reason=read(rejection)['error'] if rejection.is_file() else status
        raise ValueError('Future air connectors rejected: '+str(reason))
    return receipt(output,bundle,job,exact_reuse=exact_reuse)


def receipt(output,bundle,job,*,exact_reuse):
    result=output/'result/output';proof_path=result/'qualified/proof.json';proof=read(proof_path)
    if proof.get('success')is not True:
        raise ValueError('Future air connectors rejected: '+str(proof.get('error')))
    record=dict(success=True,executable=False,robot_commands_sent=False,
        proof_sha256=sha(proof_path),binding_sha256=sha(output/'binding.json'),
        phases=len(proof['phases']),total_duration_s=proof['total_duration_s'],job=job)
    if exact_reuse:
        report=read(result/'reuse-attempts.json')
        groups=[]
        for phase in proof['phases']:
            reuse=phase.get('reused_qualification',{})
            row=dict(id=phase['id'],status='reused_exact' if reuse.get('exact') else 'newly_checked',
                     duration_s=phase['duration_s'])
            if reuse.get('exact'):
                row['source_sha256']=reuse['record_sha256']
                row['proof_source']='historical_offline' if reuse.get('archived_checker') else 'current_offline'
            groups.append(row)
        record['trajectory_reuse']=dict(reference=report['reference'],groups=groups,
            reused_groups=sum(group['status']=='reused_exact' for group in groups),total_groups=len(groups),
            reused_duration_s=sum(group['duration_s']for group in groups if group['status']=='reused_exact'),
            total_duration_s=proof['total_duration_s'],qualification_elapsed_s=proof['qualification_elapsed_s'],
            planning_elapsed_s=report['planning_elapsed_s'],total_elapsed_s=report['total_elapsed_s'],
            rejected_references=report['rejected'],
            archived_checker=proof.get('archived_checker_inherited',False),
            inherited_archival_groups=sum(group.get('proof_source')=='historical_offline' for group in groups),
            inherited_current_groups=sum(group.get('proof_source')=='current_offline' for group in groups),
            newly_checked_groups=sum(group['status']=='newly_checked' for group in groups))
        if bundle.is_relative_to(output) and not proof.get('archived_checker_inherited'):
            from carton_air_cache import seal

            manifest=output/'air-reference.json'
            seal(result,bundle,manifest)
            record['reference_manifest']=dict(path=manifest.name,sha256=sha(manifest))
    temporary=output/'.qualified.json.tmp'
    write(temporary,record)
    temporary.replace(output/'qualified.json')
    return proof


def run_sequence(bundle,output,*,reference_paths=(),replay=False):
    """Try the few known complete references, then qualify the entire new draft."""
    import os

    started=time.monotonic();tools=Path(__file__).resolve().parent
    output.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,ROS_DOMAIN_ID='74',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
             OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    if tools==bundle:
        env['PYTHONPATH']=str(bundle/'python')+':'+env.get('PYTHONPATH','')
    compiler=tools/'prepare_carton_air_demo.py'
    qualifier=tools/'qualify_carton_air_demo.py'
    if not qualifier.is_file():qualifier=tools/'qualify.py'
    known=[*reference_paths[:3],*sorted((bundle/'references').glob('*/reference.json')),bundle/'reuse-manifest.json']
    staged_rejections=bundle/'reference-rejections.json'
    rejected=read(staged_rejections) if staged_rejections.is_file() else []
    planning_elapsed=0.
    for index,reference in enumerate([*known,None],1):
        label=reference_label(reference)
        attempt=output/'attempts'/f'{index:02d}';attempt.mkdir(parents=True)
        draft=attempt/'draft';qualified=attempt/'qualified'
        draft_command=[sys.executable,compiler,'draft','--bundle',bundle,'--output',draft,'--samples','129','--exact-reuse']
        draft_command.extend(['--regrasp-reference-branch','--simulation-grasps','--historical-reference']
                             if replay else ['--planned-grasp'])
        if reference:
            draft_command.extend(['--reuse-qualified',reference])
        qualify_command=[sys.executable,qualifier,'--bundle',bundle,'--draft',draft/'result.json','--output',qualified]
        log=attempt/'qualification.log'
        with log.open('w') as stream:
            began=time.monotonic()
            code=subprocess.run(draft_command,env=env,stdout=stream,stderr=subprocess.STDOUT).returncode
            planning_elapsed+=time.monotonic()-began
            if code==0:
                code=subprocess.run(qualify_command,env=env,stdout=stream,stderr=subprocess.STDOUT).returncode
        if code==0:
            shutil.copytree(draft,output/'draft')
            shutil.copytree(qualified,output/'qualified')
            write(output/'reuse-attempts.json',dict(reference=label,rejected=rejected,
                planning_elapsed_s=planning_elapsed,total_elapsed_s=time.monotonic()-started))
            return 0
        candidates=[qualified/'proof.json',draft/'result.json']
        reason=next((data['error'] for file in candidates if file.is_file() and (data:=read(file)).get('error')),None)
        if not reason:
            messages=log.read_text().splitlines()
            reason=messages[-1] if messages else f'Offline planner exited with code {code}'
        rejected.append(dict(reference=label,error=reason,log=str(log.relative_to(output))))
    write(output/'reuse-attempts.json',dict(error=rejected[-1]['error'],rejected=rejected,
        planning_elapsed_s=planning_elapsed,total_elapsed_s=time.monotonic()-started))
    return 1


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    source=parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--plan',type=Path)
    source.add_argument('--replay-bundle',type=Path,nargs='?',const=TEMPLATE)
    source.add_argument('--run-bundle',type=Path,help=argparse.SUPPRESS)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--job')
    parser.add_argument('--exact-reuse',action='store_true')
    parser.add_argument('--local-replay',action='store_true')
    parser.add_argument('--reference-manifest',type=Path,action='append',default=[])
    args=parser.parse_args();output=args.output.resolve()
    if args.run_bundle:
        raise SystemExit(run_sequence(args.run_bundle.resolve(),output))
    if args.replay_bundle:
        bundle=args.replay_bundle.resolve()
        output.mkdir(parents=True,exist_ok=False)
        write(output/'binding.json',dict(planned_only=True,robot_commands_sent=False,
            start_kind='HISTORICAL_OFFLINE_FIXTURE',fixture_sha256=sha(bundle/'input.json')))
    else:
        if not (args.job or args.local_replay):parser.error('--job is required for titanpc')
        bundle=prepare(args.plan,output,exact_reuse=args.exact_reuse or args.local_replay,references=args.reference_manifest)
    if args.local_replay or args.replay_bundle:
        result=output/'result/output'
        code=run_sequence(bundle,result,reference_paths=args.reference_manifest if args.replay_bundle else (),
                          replay=bool(args.replay_bundle))
        if code:
            raise SystemExit(read(result/'reuse-attempts.json')['error'])
        receipt(output,bundle,args.job,exact_reuse=True)
    else:
        compute(bundle,output,args.job,exact_reuse=args.exact_reuse)
