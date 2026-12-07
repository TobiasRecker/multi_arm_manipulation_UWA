#!/usr/bin/env python3
"""Explicit unloaded open-jaw entry, ending held; NEVER closes fingers or lifts."""
import argparse,copy,hashlib,json,sys,time
from pathlib import Path
import numpy as np
REPO=Path(__file__).resolve().parents[1];sys.path.insert(0,str(REPO/'uwa_cell_tasks'))
from uwa_cell_motion.common import joint_names,dump
from uwa_cell_motion.hardware_model import HardwareProblem
from uwa_cell_motion.hardware_state import signature
from uwa_cell_motion.carton_paths import evaluate
from run_carton_pregrasp import reviewed_command
from uwa_cell_tasks.reviewed_carton import add_review_arguments,check_boundaries,check_review_arguments
from prepare_carton_open_entry import open_model


def timed_primitive(segment,actual_start,velocity=.1,acceleration=.2):
    q0=np.array(segment['positions'][0]);correction=np.array(actual_start)-q0
    if np.max(abs(correction))>.01:raise ValueError('Entry start changed; replan rather than reposition')
    def values(u):
        u=np.asarray(u);h=10*u**3-15*u**4+6*u**5;hp=30*u**2-60*u**3+30*u**4;hpp=60*u-180*u**2+120*u**3
        return (evaluate(segment,u)+(1-h)[...,None]*correction,
                evaluate(segment,u,1)-hp[...,None]*correction,
                evaluate(segment,u,2)-hpp[...,None]*correction)
    _,v,a=values(np.linspace(0,1,8193));duration=max(float(abs(v).max())/velocity,np.sqrt(float(abs(a).max())/acceleration))
    if duration<1e-6:raise ValueError('Zero entry primitive; omit instead of adding a wait')
    times=np.linspace(0,duration,max(2,int(np.ceil(duration/.02))+1));q,v,a=values(times/duration)
    return dict(duration_s=duration,waypoints=values(np.linspace(0,1,257))[0].tolist(),points=[dict(time=float(t),positions=x.tolist(),velocities=y.tolist(),accelerations=z.tolist())for t,x,y,z in zip(times,q,v/duration,a/duration**2)])


def reviewed_entry_parts(plan_segments,arms,command_velocity,acceleration_limit):
    """Time reviewed ALIGN/ENTRY primitives, omitting zero-displacement ALIGN segments."""
    result={}
    for arm in arms:
        segments=[s for s in plan_segments if s['arm']==arm]
        if [s['name'] for s in segments]!=['ALIGN','ENTRY']:
            raise ValueError('Reviewed entry requires ALIGN and ENTRY for each arm')
        align,entry=segments
        align_pos=np.asarray(align['primitive']['positions'],float)
        align_start=align_pos[0]
        if align_pos.shape[0]>=2 and float(np.max(np.abs(align_pos-align_start)))<=1e-9:
            if not np.allclose(align_start,entry['primitive']['positions'][0],atol=1e-9,rtol=0):
                raise ValueError('Entry primitive junction changed')
            result[arm]=[timed_primitive(entry['primitive'],align_start,command_velocity,acceleration_limit)]
        else:
            result[arm]=[timed_primitive(s['primitive'],s['primitive']['positions'][0],
                                         command_velocity,acceleration_limit)
                         for s in segments]
    return result


def timed_sequence(segments,actual_start):
    """Deliver the checked ALIGN/ENTRY primitives as one action per arm.

    Preserve each time law and its zero velocity/acceleration junction. This
    avoids recompiling/reconnecting a second follow() while already owning
    the active controller. No extra hold, reset or time dilation is inserted.
    """
    points=[];waypoints=[];duration=0.;start=actual_start
    for index,segment in enumerate(segments):
        if index and not np.allclose(start,segment['positions'][0],atol=1e-10,rtol=0):
            raise ValueError('Entry primitive junction changed')
        part=timed_primitive(segment,start)
        for point in part['points'][1 if index else 0:]:
            points.append(dict(point,time=point['time']+duration))
        waypoints.extend(part['waypoints'][1 if index else 0:])
        duration+=part['duration_s'];start=part['points'][-1]['positions']
    return dict(duration_s=duration,waypoints=waypoints,points=points)


class EntryProblem(HardwareProblem):
    def check(self,request,q,*,margin=True):
        return super().check(request,q,margin=margin) and self.current_open.check(self.state(request,q))[0]
    def time_parameterize(self,request,path):
        arm=self.current_arm;segment=self.current_primitive;start=[request['start'][j]for j in joint_names(arm)]
        segments=segment if isinstance(segment,list) else [segment]
        if np.max(abs(np.array(request['target'])-segments[-1]['positions'][-1]))>1e-8:raise ValueError('Entry endpoint mismatch')
        trajectory=timed_sequence(segments,start)
        for q in trajectory['waypoints']:
            if not self.check(request,q):raise ValueError('Measured-start entry recheck failed')
        return trajectory


def main(argv=None, *, base_problem=None, open_collision=None):
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--plan',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--inventory',type=Path,default=REPO/'config/hardware_inventory.yaml');ap.add_argument('--execute',action='store_true');ap.add_argument('--reset-unloaded',action='store_true');ap.add_argument('--start-ros-programs',action='store_true')
    ap.add_argument('--command-velocity',type=float,default=.1)
    add_review_arguments(ap);args=ap.parse_args(argv);check_review_arguments(ap,args)
    if not (args.prepare_reviewed or args.reviewed) and (args.command_velocity!=.1 or args.tcp_speed_m_s is not None):
        ap.error('Configurable speed envelopes require the reviewed entry')
    plan=json.loads(args.plan.read_text())
    if plan.get('success') is not True or plan.get('executable') is not False:
        raise ValueError('Successful offline entry plan required')
    evidence_path=next(Path(p)for p in plan['inputs']if p.endswith('/evidence.json'));e=json.loads(evidence_path.read_text());binding=json.loads(Path(e['inputs']['object_pose']['path']).read_text());scene=json.loads(Path(e['inputs']['contact_scene']['path']).read_text());out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    model_started=time.monotonic()
    if args.execute and args.reviewed:
        from uwa_cell_tasks.minimal_reviewed_execution import lightweight_reviewed_problem, run_bundle as minimal_run_bundle
        if plan.get('motion_kind') is not None:
            raise ValueError('Reviewed entry supports the open approach to the stationary carton')
        p, bundle = lightweight_reviewed_problem(
            args.reviewed, args.reviewed_sha256, 'entry', args.plan, e['configuration'], args.inventory, REPO/'tools')
        if p.signature != plan['base_signature']:
            raise ValueError('Entry model signature changed')
        report=dict(hardware_signature=signature(p,'hardware'),model_signature=p.signature,success=False,phase='OFFLINE',arm_commands=[],finger_commands=[],loaded_motion=False,command_velocity_rad_s=.1,segments=[],plan=str(args.plan.resolve()),plan_sha256=hashlib.sha256(args.plan.read_bytes()).hexdigest())
        report['model_scene_build_s']=time.monotonic()-model_started
        arms=['right_front','right_rear']
        check_boundaries(bundle,plan['segments'][0]['request']['start'],plan['final_positions'],arms)
        return minimal_run_bundle(p,bundle,args,out,report,end_phase='BOTH_OPEN_AT_WALL_HELD_NO_CLOSE')
    if base_problem is not None:
        p=copy.copy(base_problem)
        model=open_collision if open_collision is not None else open_model(p,binding,scene,'right_front',out/'open-right_front')
    else:
        p=EntryProblem(out/'model',e['configuration'],args.inventory)
        model=open_model(p,binding,scene,'right_front',out/'open-right_front')
    if p.signature!=plan['base_signature']:raise ValueError('Entry model signature changed')
    models={a:model for a in ('right_front','right_rear')}
    report=dict(hardware_signature=signature(p,'hardware'),model_signature=p.signature,success=False,phase='OFFLINE',arm_commands=[],finger_commands=[],loaded_motion=False,command_velocity_rad_s=.1,segments=[],plan=str(args.plan.resolve()),plan_sha256=hashlib.sha256(args.plan.read_bytes()).hexdigest())
    report['model_scene_build_s']=time.monotonic()-model_started
    def save():dump(out/'result.json',report)
    if args.prepare_reviewed or args.reviewed or args.execute:
        if plan.get('motion_kind') is not None:
            raise ValueError('Reviewed entry supports the open approach to the stationary carton')
        arms=['right_front','right_rear']
        def parts():
            return reviewed_entry_parts(plan['segments'],arms,args.command_velocity,p.cfg['acceleration_limit_rad_s2'])
        return reviewed_command(args,'entry',p,args.plan,plan['segments'][0]['request']['start'],plan['final_positions'],arms,
                                parts,out,report,binding,scene,'BOTH_OPEN_AT_WALL_HELD_NO_CLOSE',model)
    for s in plan['segments']:
        p.current_arm=s['arm'];p.current_open=models[s['arm']];p.current_primitive=s['primitive'];p.time_parameterize(s['request'],[])
    report.update(success=True,phase='OFFLINE_ENTRY_RECHECKED');save();return 0


if __name__=='__main__':raise SystemExit(main())
