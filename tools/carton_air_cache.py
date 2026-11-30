"""Reuse sealed middle paths with literal or legacy winding-equivalent commands.

This is finite offline evidence reuse. It neither subscribes to robot data nor
changes the protection runtime. New acquisition/return connectors are excluded.
"""
import copy
import hashlib
from importlib.util import find_spec
import json
import math
from pathlib import Path

import numpy as np
from scipy.interpolate import BPoly

CHANGED={'park_left_rear','lift','align_reference','restore_current_pose','set_down'}
# This November proof predates the checker fingerprint. It is the single
# historical offline fixture admitted by content identity.
ARCHIVED_PROOF_SHA256='400a135e8371a6efbd0fa938d32cd2da6ebb4ca528003bcf16e52de3fba5f826'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read(path):return json.loads(Path(path).read_text())


def qualification_identity():
    from uwa_cell_tasks.reviewed_carton import checker_identity

    related=('prepare_carton_air_demo','task_obstacles','uwa_cell_motion.object_transport',
             'uwa_cell_tasks.timing','uwa_cell_calibration.model')
    files={name:sha(find_spec(name).origin)for name in related}
    qualifier=find_spec('qualify_carton_air_demo') or find_spec('qualify')
    files.update(compiler=sha(qualifier.origin),reuse=sha(__file__),
                 controller=checker_identity()['sha256'])
    return hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest()


def same_joint_state(left, right, tolerance=1e-12):
    """Allow spline round-off between nominal states, never a winding change."""
    return left.keys() == right.keys() and all(
        math.isfinite(q) and math.isfinite(right[j]) and abs(q-right[j]) <= tolerance
        for j, q in left.items())


class Archive:
    def __init__(self, path):
        self.path = Path(path).resolve()
        self.manifest = read(self.path)

    def resolve(self, name):
        name = Path(name)
        if name.is_relative_to('/input'):
            name = name.relative_to('/input')
        if name.is_absolute() and self.manifest.get('version', 1) == 1:
            return name
        path = (self.path.parent / name).resolve()
        if not path.is_relative_to(self.path.parent):
            raise ValueError('Air qualification file escapes its archive')
        return path

    def verified(self, name):
        path = self.resolve(name)
        if sha(path) != self.manifest['files'].get(str(name)):
            raise ValueError('Cached evidence changed: ' + str(name))
        return path

    def controller(self, identifier):
        return self.verified(Path(self.manifest['root']) / 'qualified' / (identifier + '.json'))


def seal(root,bundle,output):
    root=Path(root).resolve();bundle=Path(bundle).resolve();output=Path(output).resolve()
    proof=read(root/'qualified/proof.json');draft=read(root/'draft/result.json')
    if (not proof.get('success') or not draft.get('success') or not 62 <= len(proof['phases']) <= 63
            or not proof.get('checker') or proof.get('archived_checker_inherited')):
        raise ValueError('A complete successful air-demo qualification is required')
    paths=[root/'qualified/proof.json',root/'draft/result.json',bundle/'input.json',
           bundle/'hardware.urdf',bundle/'hardware.srdf',bundle/'original.urdf',bundle/'reference.urdf']
    for phase in proof['phases']:
        identifier=phase['id']
        path=root/'qualified'/(identifier+'.json')
        if sha(path)!=proof['controller_files'].get(identifier):
            raise ValueError('The sealed controller file differs from its qualification: '+identifier)
        paths.append(path)
    paths += sorted((bundle/'assets').glob('*'))
    # Portable manifests sit above the two trees they bind.
    relative = lambda path: str(path.relative_to(output.parent))
    manifest=dict(version=2,root=relative(root),bundle=relative(bundle),files={relative(p):sha(p)for p in paths})
    output.write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest


class Cache:
    def __init__(self,manifest_path,data,bundle,*,exact=False,allow_historical=False):
        self.archive=Archive(manifest_path);self.path=self.archive.path;self.manifest=self.archive.manifest
        self.exact=exact
        if self.manifest.get('version') not in (1,2):raise ValueError('Unknown evidence cache version')
        for name in self.manifest['files']:
            self.archive.verified(name)
        root_name=Path(self.manifest['root']);bundle_name=Path(self.manifest['bundle'])
        self.root=self.archive.resolve(root_name);oldbundle=self.archive.resolve(bundle_name)
        input_path=self.archive.verified(bundle_name/'input.json')
        draft_path=self.archive.verified(root_name/'draft/result.json')
        proof_path=self.archive.verified(root_name/'qualified/proof.json')
        old=read(input_path);self.draft=read(draft_path);self.proof=read(proof_path)
        source=self.proof.get('source_binding',{})
        if (source.get('input_sha256',self.proof['sources'].get('/input/input.json'))!=sha(input_path)
                or source.get('draft_sha256',self.proof['sources'].get('/output/draft/result.json'))!=sha(draft_path)):
            raise ValueError('Cached source and completed qualification do not agree')
        if exact:
            checker=self.proof.get('checker')
            if checker is not None and checker!=qualification_identity():
                raise ValueError('Air qualification checker or controller interpolation changed')
            if checker is None and (not allow_historical or self.manifest['version']!=1 or
                    sha(proof_path)!=ARCHIVED_PROOF_SHA256):
                raise ValueError('Air qualification does not identify its checker')
            self.legacy_checker=checker is None or self.proof.get('archived_checker_inherited',False)
            if self.legacy_checker and not allow_historical:
                raise ValueError('The air qualification inherits historical offline evidence')
        for name in ('hardware.urdf','hardware.srdf','original.urdf','reference.urdf'):
            if sha(self.archive.verified(bundle_name/name))!=sha(Path(bundle)/name):
                raise ValueError('Cached hardware/reference model differs: '+name)
        oldassets={p.name:sha(p)for p in (oldbundle/'assets').glob('*')}
        newassets={p.name:sha(p)for p in (Path(bundle)/'assets').glob('*')}
        if oldassets!=newassets:raise ValueError('Cached collision mesh contents differ')
        for key in ('config','names','reference_initial','reference_group','phases',
                    'object_boxes','object_shapes','dimensions_m','task_obstacles','model_identity'):
            if old.get(key)!=data.get(key):raise ValueError('Cached task geometry differs: '+key)
        contact_model=data.get('planned_contact_model','physical_skin_and_outer_hull') if exact else 'physical_skin_and_outer_hull'
        if (not self.proof.get('success') or not self.draft.get('success')
                or self.draft.get('work_offset_m')!=[0.,0.,0.]
                or self.draft.get('opposite_roll_deg')!=0. or self.draft.get('opposite_offset_m')!=[0.,0.,0.]
                or self.draft.get('opposite_direct')
                or self.draft.get('opposite_pose_center_xyz_rpy_deg') is not None
                or self.draft.get('contact_model')!=contact_model):
            raise ValueError('The complete canonical air qualification and contact model must agree')
        self.phases={p['id']:p for p in self.draft['phases']}
        self.summaries={p['id']:p for p in self.proof['phases']}
        self.shift=None

    def bind_contact(self,offsets,jaws):
        for arm,offset in offsets.items():
            if not np.allclose(offset,self.draft['proposed_offsets'][arm],atol=0. if self.exact else 1e-12,rtol=0):
                raise ValueError('Cached rigid grasp differs')
        if jaws!=self.draft['nominal_jaws']:raise ValueError('Cached nominal contact geometry differs')

    def record(self, identifier):
        path=self.archive.controller(identifier)
        if self.manifest['version']==2 and sha(path)!=self.proof['controller_files'].get(identifier):
            raise ValueError('Cached controller file differs from its qualification: '+identifier)
        return read(path)

    def coarse(self,identifier,state,bounds):
        if identifier in CHANGED or identifier=='align_worker_reference':return None
        result=copy.deepcopy(self.phases[identifier]);first=result['samples'][0]['positions']
        if getattr(self,'exact',False):
            path=self.archive.controller(identifier)
            record=self.record(identifier)
            if not same_joint_state(state,record['start']):
                raise ValueError(identifier+': cached controller requires its exact four-arm start')
            result['reuse_qualified']=dict(manifest_sha256=sha(self.path),manifest=str(self.path),
                record_sha256=sha(path),exact=True,archived_checker=self.legacy_checker)
            return result
        delta={j:float(state[j]-q)for j,q in first.items()}
        turns={j:int(round(v/(2*np.pi)))for j,v in delta.items()}
        if any(abs(delta[j]-2*np.pi*turns[j])>1e-7 for j in delta):
            raise ValueError(identifier+': changed cache junction is not an exact winding equivalence')
        if self.shift is None:self.shift={j:2*np.pi*n for j,n in turns.items()}
        if any(abs(self.shift[j]-delta[j])>1e-7 for j in delta):
            raise ValueError('Cached middle winding changed between phases')
        for row in result['samples']:
            for j in row['positions']:
                row['positions'][j]+=self.shift[j]
                if j in bounds and not bounds[j][0]<=row['positions'][j]<=bounds[j][1]:
                    raise ValueError('Equivalent cached path exceeds a joint limit')
        result['reuse_qualified']=dict(manifest_sha256=sha(self.path),manifest=str(self.path),
            record_sha256=sha(self.root/'qualified'/(identifier+'.json')),winding_shift_rad=self.shift)
        return result


def controller_record(phase,previous,bounds):
    reuse=phase['reuse_qualified'];manifest=Path(reuse['manifest'])
    if sha(manifest)!=reuse['manifest_sha256']:raise ValueError('Cache manifest changed')
    try:path=Archive(manifest).controller(phase['id'])
    except ValueError as error:raise ValueError('Cached controller path changed') from error
    if sha(path)!=reuse['record_sha256']:
        raise ValueError('Cached controller path changed')
    record=read(path)
    if reuse.get('exact'):
        if not same_joint_state(previous,record['start']):
            raise ValueError('Cached controller requires its exact four-arm start')
    else:
        shift=reuse['winding_shift_rad']
        for j,q in record['start'].items():
            if abs(q+shift[j]-previous[j])>1e-7:raise ValueError('Cached controller junction changed')
        record['start']=dict(previous)
        record['end']={j:q+shift[j]for j,q in record['end'].items()}
    for trajectory in record['trajectories'].values():
        joints=trajectory['joint_names']
        if reuse.get('exact'):
            for point, state in ((trajectory['points'][0],record['start']),
                                 (trajectory['points'][-1],record['end'])):
                if (not same_joint_state(dict(zip(joints,point['positions'],strict=True)),
                                         {j:state[j]for j in joints}) or
                        any(not math.isfinite(v) or abs(v)>1e-10 for field in ('velocities','accelerations')
                            for v in point[field])):
                    raise ValueError('Cached controller endpoints are not the qualified stops')
        else:
            for point in trajectory['points']:
                point['positions']=[q+shift[j]for j,q in zip(joints,point['positions'],strict=True)]
        curve=BPoly.from_derivatives([r['time']for r in trajectory['points']],
            [[r[k]for k in ('positions','velocities','accelerations')]for r in trajectory['points']])
        # Bernstein control points bound every interpolated position, not only knots.
        for k,j in enumerate(joints):
            if curve.c[:,:,k].min()<bounds[j][0] or curve.c[:,:,k].max()>bounds[j][1]:
                raise ValueError('Equivalent controller polynomial exceeds joint bounds')
    record['reused_qualification']=reuse
    return record
