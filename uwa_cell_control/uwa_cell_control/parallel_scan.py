"""Hash-bound multi-arm scan runner using the shared minimal protection runtime."""
import argparse
from collections import deque
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from uwa_cell_description.configuration import ROBOT_IDS, joint_names, load_layout, default_layout_path
from .parking import digest, make_model
from .park_arm import JointObserver


def path_deviation(q, start, target):
    q, start, target = np.asarray(q), np.asarray(start), np.asarray(target)
    delta=target-start
    u=float(np.dot(q-start,delta)/np.dot(delta,delta)) if np.dot(delta,delta)>1e-15 else 0.
    nominal=start+np.clip(u,0.,1.)*delta
    return float(np.max(abs(q-nominal)))


def collision_signature(description):
    root=ET.fromstring(description)
    def value(element):
        return [element.tag,sorted(element.attrib.items()),[value(c) for c in element]]
    return digest(dict(joints=[value(j) for j in root.findall('joint')],
                       collision=[(link.get('name'),[value(c) for c in link.findall('collision')])
                                  for link in root.findall('link')]))


def load_checked(plan_path, analysis_path, tracking=None):
    from .scan_separation import validated_steps
    plan_path,analysis_path=Path(plan_path),Path(analysis_path)
    plan=json.loads(plan_path.read_text());analysis=json.loads(analysis_path.read_text())
    if hashlib.sha256(plan_path.read_bytes()).hexdigest()!=analysis['source_plan_sha256']:
        raise ValueError('Separation proof does not belong to this exact plan')
    description=(plan_path.parent/'cell.urdf').read_text()
    snapshot=Path(plan['snapshot'])
    if not snapshot.is_file() or digest(json.loads(snapshot.read_text()))!=plan['snapshot_sha256']:
        raise ValueError('Original measured snapshot changed or is missing; regenerate the plan')
    if hashlib.sha256(description.encode()).hexdigest()!=analysis['source_urdf_sha256']:
        raise ValueError('Collision model differs from separation proof')
    if analysis.get('required_interarm_clearance_m',0)<.04:
        raise ValueError('Parallel scan requires at least 40mm modeled inter-arm clearance')
    if tracking is not None and analysis.get('joint_tracking_corridor_rad',0)<tracking:
        raise ValueError('Separation proof lacks the monitored tracking corridor')
    for phase in ('initial','extra'):
        if analysis['phases'][phase]['all_four_phase_independent_separation_proven'] is not True:
            raise ValueError(phase+': not all four arms have a separation proof')
    for path,expected in analysis['mesh_sha256'].items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=expected:
            raise ValueError('Collision mesh changed since proof')
    validated_steps(plan,{rid:joint_names(rid) for rid in ROBOT_IDS})
    for step in plan['steps']:
        for point in step['points']:
            if max(abs(np.asarray(point['velocities'])))>.150001 or max(abs(np.asarray(point['accelerations'])))>.200001:
                raise ValueError('Scan trajectory exceeds 0.15rad/s or 0.20rad/s²')
    # One initial view and the same number of extra views per robot.
    initial=[i for i,s in enumerate(plan['steps']) if s['purpose']=='common_object_initial_view']
    extras={rid:[i for i,s in enumerate(plan['steps']) if s['arm']==rid and s['purpose']=='additional_object_view'] for rid in ROBOT_IDS}
    if len({len(chain) for chain in extras.values()})!=1 or not all(extras.values()):
        raise ValueError('Four-arm execution requires equal nonzero extra-view counts')
    rounds=[initial]+[[extras[rid][k] for rid in ROBOT_IDS] for k in range(len(next(iter(extras.values()))))]
    return plan,analysis,description,rounds


def validated_scan(plan_path, analysis_path):
    """Check a saved scan plan against its proof and the shared speed ceiling.

    A lightweight companion to :func:`load_checked`: the analysis must belong
    to this exact plan file and no controller point may exceed the current
    0.15 rad/s joint or 0.20 rad/s² acceleration ceiling.
    """
    plan_path, analysis_path = Path(plan_path), Path(analysis_path)
    plan = json.loads(plan_path.read_text())
    analysis = json.loads(analysis_path.read_text())
    if hashlib.sha256(plan_path.read_bytes()).hexdigest() != analysis.get('source_plan_sha256'):
        raise ValueError('Separation proof does not belong to this exact plan')
    for step in plan.get('steps', ()):
        for point in step.get('points', ()):
            if (max(abs(np.asarray(point['velocities']))) > .150001
                    or max(abs(np.asarray(point['accelerations']))) > .200001):
                raise ValueError('Scan trajectory exceeds 0.15rad/s or 0.20rad/s²')
    return plan, analysis


class ScanCancelled(RuntimeError):
    """An explicit operator cancellation, separate from controller failures."""


class MinimalParallelMotion:
    """Keep the proved scan paths, using the single shared protection runtime."""
    protection_backend = 'minimal'

    def status(self, phase, **details):
        from std_msgs.msg import String
        record = dict(phase=phase, recorded_at=datetime.now(timezone.utc).isoformat(),
                      protection_backend='minimal', **details)
        (self.output / 'runtime.json').write_text(json.dumps(record, indent=2) + '\n')
        with (self.output / 'events.jsonl').open('a') as stream:
            stream.write(json.dumps(record) + '\n')
        self.status_publisher.publish(String(data=json.dumps(record)))
        print(json.dumps(record), flush=True)

    def __init__(self, node, profiles, output, *, workspace=None, mock=False,
                 require_gui=True, tracking=.005, problem=None, client_factory=None):
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from uwa_cell_motion.minimal_execution import MinimalHardwareClient, ROOT
        self.profiles, self.mock = profiles, mock
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.expected, self.owned, self.handles = {}, set(), {}
        self.stop_requested = False
        self.paused = self.resume_requested = False  # Image-review workflow only.
        self._closing = self._connected = False
        self._model_directory = None
        if problem is None:
            from uwa_cell_motion.common import config
            from uwa_cell_motion.hardware_model import HardwareProblem
            workspace = Path(workspace or Path.home()/'UWA_ws')
            repository = workspace/'src/multi_arm_manipulation_UWA'
            self._model_directory = tempfile.TemporaryDirectory(prefix='uwa-minimal-scan-')
            problem = HardwareProblem(self._model_directory.name,
                config(repository/'uwa_cell_motion/config/hardware_carton_supported_trend.yaml'),
                repository/'config/hardware_inventory.yaml')
        if digest(problem.profiles) != digest(profiles):
            raise ValueError('Scan and shared protection client use different robot profiles')
        owner = self
        if client_factory is None:
            class ScanClient(MinimalHardwareClient):
                def spin_once(self, timeout_sec=.01):
                    super().spin_once(timeout_sec=timeout_sec)
                    if owner.stop_requested and not owner._closing:
                        raise ScanCancelled('Operator canceled the scan')
            client_factory = ScanClient
        self.client = client_factory(problem, 'mock' if mock else 'hardware', list(profiles))
        self.node = self.client
        self.status_publisher = self.node.create_publisher(String, '/uwa_object_scan/status', 10)
        self._pause_client = self.node.create_client(Trigger, ROOT+'/pause_all')

        def stop(request, response):
            self.stop_requested = True
            if self._pause_client.service_is_ready():
                self._pause_client.call_async(Trigger.Request())
            response.success = True
            response.message = 'Scan cancellation received; shared all-arm software pause requested'
            return response

        def resume(request, response):
            response.success = self.paused and not self.stop_requested
            if response.success:
                self.resume_requested = True
            response.message = 'Image review continued' if response.success else 'No image review is waiting'
            return response

        self.stop_service = self.node.create_service(Trigger, '/uwa_object_scan/stop', stop)
        self.resume_service = self.node.create_service(Trigger, '/uwa_object_scan/resume', resume)

    def spin(self, timeout=.02):
        self.client.spin_once(timeout_sec=timeout)

    def status_ignored(self, phase, **details):
        pass

    def guard(self):
        if self.stop_requested:
            raise ScanCancelled('Operator canceled the scan')
        self.client.health()  # Shared status callbacks only, no second live guard.

    def wait_ready(self, expected, timeout=20.):
        self.expected = {rid: np.asarray(expected[rid]) for rid in self.profiles}
        if not self._connected:
            self.client.connect()
            self._connected = True
        self.guard()

    def batch(self, steps):
        self.guard()
        # One admission check for the exact already-checked source path. There
        # are no position/corridor tests once the goals have been dispatched.
        for step in steps:
            names = self.profiles[step['arm']]['joint_names']
            measured = [self.client.positions[name] for name in names]
            if np.max(abs(np.asarray(measured)-step['points'][0]['positions'])) > .01:
                raise ValueError(step['arm']+': batch start differs from checked path; replan')
        trajectories = {step['arm']: dict(joint_names=self.profiles[step['arm']]['joint_names'],
                                         points=step['points'], duration_s=step['points'][-1]['time'])
                        for step in steps}
        self.owned = set(trajectories)
        self.client.follow_group(trajectories,
            duration_s=max(value['duration_s'] for value in trajectories.values()))
        self.handles = dict(self.client.handles)
        self.owned.clear()
        self.expected.update({step['arm']: np.asarray(step['target']) for step in steps})

    def deactivate(self):
        # Successful JTC completion holds its final reference. No controller
        # switch or forced stop is part of camera acquisition or cleanup.
        return []

    def abort(self):
        self.stop_requested = True
        self._closing = True
        try:
            result = self.client.stop()
            self.status('PAUSE_REQUESTED', standstill_confirmed=False,
                        message='Scan canceled; shared software pause requested', stop_result=result)
        except Exception as error:
            self.status('STOP_UNCONFIRMED', standstill_confirmed=False, error=str(error))

    def close(self):
        self._closing = True
        self.client.destroy_node()
        if self._model_directory is not None:
            self._model_directory.cleanup()


def scan_runner(node, profiles, output, *, workspace, require_gui=True):
    return MinimalParallelMotion(node, profiles, output, workspace=workspace)


def round_start_positions(plan, rounds, number):
    if not 1 <= number <= len(rounds):
        raise ValueError('Start round outside the checked scan')
    selected = [plan['steps'][index] for index in rounds[number-1]]
    expected = {step['arm']: step['points'][0]['positions'] for step in selected}
    if set(expected) != set(ROBOT_IDS) or len(selected) != len(ROBOT_IDS):
        raise ValueError('A resume round must contain exactly all four original arm paths')
    return expected


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan',type=Path,required=True);parser.add_argument('--analysis',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--workspace',type=Path,default=Path.home()/'UWA_ws')
    parser.add_argument('--check-only',action='store_true')
    parser.add_argument('--recheck-paths',action='store_true',help='Force full-cell MoveIt path recheck during --check-only')
    parser.add_argument('--legacy-capture',action='store_true',help='Use legacy per-round cold camera capture without pipelining')
    parser.add_argument('--start-round',type=int,default=1,help='Explicit restart from a checked round; never blend to its start')
    parser.add_argument('--pause-after-initial',action='store_true',help='Hold after first photographs for image review')
    args=parser.parse_args()
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from match_ur_hardware.profiles import load_profiles,MOTION
    from match_ur_hardware.operations import controller_list
    from .scan_camera_worker import CameraProcess
    args.output.mkdir(parents=True,exist_ok=False)
    lock=(args.workspace/'setup/digitization/.four_arm_scan.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    os.environ['ROS_DOMAIN_ID']='66';os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('uwa_parallel_object_scan')
    profiles=load_profiles(args.workspace/'src/multi_arm_manipulation_UWA/config/hardware_inventory.yaml')
    runner=scan_runner(node,profiles,args.output,workspace=args.workspace,require_gui=not args.check_only)
    minimal=getattr(runner,'protection_backend',None)=='minimal'
    def stop(signum,frame):runner.stop_requested=True
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    rig=None
    try:
        plan,proof,description,rounds=load_checked(args.plan,args.analysis,tracking=None if minimal else .005)
        if plan.get('inventory_fingerprint')!=digest(profiles):
            raise RuntimeError('Robot inventory differs from the planned physical identities')
        expected=round_start_positions(plan,rounds,args.start_round)
        runner.status('PREPARING',message='Checking exact source paths, live robot states and separation proof')
        runner.wait_ready(expected)
        if args.check_only:
            with tempfile.TemporaryDirectory(prefix='uwa-parallel-scan-recheck-') as directory:
                model,layout=make_model(load_layout(default_layout_path()),profiles,directory)
                if collision_signature(model.description)!=collision_signature(description):
                    raise RuntimeError('Current collision model differs from proved source model')
                if args.recheck_paths or not plan.get('paths_checked'):
                    from .object_scan_plan import target_geometry,add_object_collision
                    target=target_geometry(layout,model.description,plan['design'])
                    add_object_collision(model,target,plan['design']['collision_padding_m'])
                    for step in plan['steps']:
                        for point in step['points']:
                            state=dict(step['start'],**dict(zip(joint_names(step['arm']),point['positions'])))
                            if not model.check(state)[0]:raise RuntimeError('Fresh full-cell source-path check failed')
                runner.wait_ready(expected)
            del model
        (args.output/'source_manifest.json').write_text(json.dumps(dict(plan=str(args.plan.resolve()),
            protection_backend='minimal' if minimal else 'legacy',
            inventory_fingerprint=digest(profiles),
            plan_sha256=hashlib.sha256(args.plan.read_bytes()).hexdigest(),analysis=str(args.analysis.resolve()),
            analysis_sha256=hashlib.sha256(args.analysis.read_bytes()).hexdigest(),rounds=rounds,start_round=args.start_round),indent=2)+'\n')
        if args.check_only:
            runner.status('CHECKED',motion_sent=False,rounds=len(rounds));return
        continuous = not args.legacy_capture
        rig=CameraProcess(args.workspace,args.output,continuous=continuous)
        def wait_camera(token):
            while not rig.ready(token):
                runner.spin(.02);runner.guard()
                if rig.child.poll() is not None and not rig.ready(token):
                    raise RuntimeError('Camera worker exited; see camera_ipc/worker.log')
            return rig.result(token)
        def wait_acquired(token):
            while not rig.acquired(token):
                runner.spin(.02);runner.guard()
                if rig.child.poll() is not None and not rig.acquired(token):
                    raise RuntimeError('Camera worker exited; see camera_ipc/worker.log')
        wait_camera(rig.submit('focus'))
        pending_capture = None
        for index,indices in enumerate(rounds[args.start_round-1:],start=args.start_round-1):
            runner.wait_ready(runner.expected)
            steps=[plan['steps'][i] for i in indices]
            runner.status('MOVING',round=index+1,total_rounds=len(rounds),arms=[s['arm'] for s in steps])
            runner.batch(steps)
            errors=runner.deactivate()
            if errors:raise RuntimeError('Controller deactivation failed: '+str(errors))
            if pending_capture is not None:
                prev_idx, prev_token = pending_capture
                prev_report = wait_camera(prev_token)
                if not prev_report.get('any_captured') and not prev_report.get('all_captured'):
                    raise RuntimeError('Photo set failed: '+prev_report.get('error','see manifest'))
                runner.status('CAPTURED',round=prev_idx+1,total_rounds=len(rounds),
                              directory=prev_report['directory'],partial=prev_report.get('partial_capture',False))
                pending_capture = None
            runner.status('CAPTURING',round=index+1,total_rounds=len(rounds),message=(
                'Controller goals completed; parallel native photographs' if continuous else
                'All four arms settled; native five-camera photographs'))
            payload = dict(skip_static=(index > args.start_round - 1 and continuous),
                           allow_partial=continuous)
            token = rig.submit('capture', payload if continuous else None)
            if index==0 and args.pause_after_initial:
                report=wait_camera(token)
                if not report.get('any_captured') and not report.get('all_captured'):
                    raise RuntimeError('Photo set failed; no next movement: '+report.get('error','see manifest'))
                runner.status('CAPTURED',round=index+1,total_rounds=len(rounds),directory=report['directory'])
                runner.paused=True;runner.resume_requested=False
                runner.status('PAUSED',round=1,total_rounds=len(rounds),directory=report['directory'],
                              message=('Initial photographs saved. Review images, then Continue.' if minimal else
                                       'Initial photographs saved. Review images, then Continue. All motion controllers inactive.'))
                while not runner.resume_requested:runner.spin(.02);runner.guard()
                runner.paused=False
            elif continuous:
                wait_acquired(token)
                runner.status('FRAMES_ACQUIRED',round=index+1,total_rounds=len(rounds),
                              message='Exposure confirmed; saving images in background while moving to next pose')
                pending_capture = (index, token)
            else:
                report=wait_camera(token)
                if not report['all_captured'] or (not minimal and not report.get('stationary_set_confirmed')):
                    raise RuntimeError('Photo set failed; no next movement: '+report.get('error','see manifest'))
                runner.status('CAPTURED',round=index+1,total_rounds=len(rounds),directory=report['directory'])
        if pending_capture is not None:
            prev_idx, prev_token = pending_capture
            prev_report = wait_camera(prev_token)
            if not prev_report.get('any_captured') and not prev_report.get('all_captured'):
                raise RuntimeError('Photo set failed: '+prev_report.get('error','see manifest'))
            runner.status('CAPTURED',round=prev_idx+1,total_rounds=len(rounds),
                          directory=prev_report['directory'],partial=prev_report.get('partial_capture',False))
        runner.status('COMPLETE',rounds=len(rounds),photo_session=str(rig.session),automatic_return=False)
    except BaseException as error:
        if minimal:
            if runner.stop_requested or isinstance(error,KeyboardInterrupt):runner.abort()
        elif runner.owned or runner.handles:runner.abort()
        runner.status('FAILED',error=str(error),automatic_return=False)
        raise
    finally:
        # A native photo transaction must finish its restoration even after STOP.
        if rig is not None:
            try:rig.close(spin=lambda:runner.spin(.02))
            except Exception as e:runner.status('RESTORE_FAILED',error=str(e))
        runner.close();node.destroy_node();rclpy.shutdown();lock.close()


if __name__=='__main__':main()
