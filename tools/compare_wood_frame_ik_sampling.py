#!/usr/bin/env python3
"""Compare fixed and adaptive IK on the archived wood-frame carry and feed."""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from match_cooperative_handling.rigid_object import interpolate, pose_error
from uwa_cell_motion.adaptive_ik import AdaptiveIKSamples, sample_adaptive_ik
from uwa_cell_tasks.contact_drawing import controller_spline
from uwa_cell_tasks.core import configuration, digest, verify, write_json
from uwa_cell_tasks.wood_frame import HOLDERS, MODEL_STATUS, WoodModel
from uwa_cell_tasks.workpiece_paths import point_segment_distance


REPO = Path(__file__).resolve().parents[1]
FIXED_KNOTS = {'carry': 25, 'axial_feed_front_post_upper': 19}


def sha256(raw):
    return hashlib.sha256(raw).hexdigest()


def load_recording(directory):
    plan = verify(json.loads((directory / 'plan.json').read_text()))
    if plan['status'] != MODEL_STATUS or plan['audit']['status'] != 'PASS':
        raise ValueError('Expected a completed offline wood-frame plan')
    description = (directory / 'description.urdf').read_bytes()
    if sha256(description) != plan['description_sha256']:
        raise ValueError('The archived description differs from the audited plan')
    raw_layout = (directory / 'model/layout.yaml').read_bytes()
    layout = yaml.safe_load(raw_layout)
    for board in layout['charuco']['boards'].values():
        # The renderer adds generated visual mesh paths after the layout is sealed.
        board.pop('mesh_file', None)
    if digest(layout) != plan['layout_sha256']:
        raise ValueError('The archived layout differs from the audited plan')
    return plan, description.decode(), layout, sha256(raw_layout)


def model_scene(scene):
    return dict(scene,
                beam=dict(scene['beam'], **{name: np.asarray(scene['beam'][name])
                                            for name in ('start_pose', 'target_pose')}),
                posts=[dict(post, pose=np.asarray(post['pose'])) for post in scene['posts']],
                screws=[dict(screw, entry_m=np.asarray(screw['entry_m']),
                             direction=np.asarray(screw['direction'])) for screw in scene['screws']])


def tool_jacobian(chain, names, state):
    jacobian = np.empty((6, len(names)))
    step = 1e-6
    for index, name in enumerate(names):
        before = chain.forward(dict(state, **{name: state[name] - step}))
        after = chain.forward(dict(state, **{name: state[name] + step}))
        jacobian[:3, index] = (after[:3, 3] - before[:3, 3]) / (2 * step)
        change = Rotation.from_matrix(after[:3, :3] @ before[:3, :3].T)
        jacobian[3:, index] = change.as_rotvec() / (2 * step)
    return jacobian


class RecordedWoodPhase:
    def __init__(self, model, phase, object_to_tcp):
        self.model = model
        self.phase = phase
        self.carrying = phase['kind'] == 'carry'
        self.active = HOLDERS if self.carrying else (model.worker,)
        self.columns = [column for arm in self.active for column in model.slices[arm]]
        self.finger = phase['gripper_positions'][0]
        if not np.allclose(phase['gripper_positions'], self.finger, rtol=0, atol=1e-12):
            raise ValueError('The comparison requires a fixed measured grip throughout each phase')
        self.begin, self.end = np.asarray(phase['positions'])[[0, -1]]
        self.start = self.begin[self.columns]
        self.offsets = {arm: np.asarray(object_to_tcp[arm]) for arm in HOLDERS}
        self.inverse = {arm: np.linalg.inv(value) for arm, value in self.offsets.items()}
        if self.carrying:
            self.start_pose, self.end_pose = np.asarray(phase['beam_poses'])[[0, -1]]
            self.screw = None
        else:
            self.start_pose, self.end_pose = [model.chains[model.worker].forward(model.state(row, self.finger))
                                              for row in (self.begin, self.end)]
            self.screw = next(screw for screw in model.scene['screws'] if screw['id'] == phase['screw_id'])
        self.translation = self.end_pose[:3, 3] - self.start_pose[:3, 3]
        self.rotation = Rotation.from_matrix(self.end_pose[:3, :3] @ self.start_pose[:3, :3].T).as_rotvec()

    def row(self, progress, joints):
        # The free worker's original carry path is affine in object progress.
        row = self.begin + progress * (self.end - self.begin)
        row[self.columns] = joints
        return row

    def targets(self, progress):
        pose = interpolate(self.start_pose, self.end_pose, progress)
        if self.carrying:
            return [pose @ self.offsets[arm] for arm in self.active], pose
        return [pose], pose

    def solve(self, progress, seed):
        row = self.row(progress, seed)
        targets, _ = self.targets(progress)
        for arm, target in zip(self.active, targets, strict=True):
            self.model.solve(arm, target, row)
        return row[self.columns]

    def tangent(self, progress, joints):
        state = self.model.state(self.row(progress, joints), self.finger)
        targets, center = self.targets(progress)
        derivatives = []
        for arm, target in zip(self.active, targets, strict=True):
            names = [self.model.names[index] for index in self.model.slices[arm]]
            jacobian = tool_jacobian(self.model.chains[arm], names, state)
            point_rate = self.translation + np.cross(self.rotation, target[:3, 3] - center[:3, 3])
            try:
                derivatives.extend(np.linalg.solve(jacobian, np.r_[point_rate, self.rotation]))
            except np.linalg.LinAlgError:
                return None
        return np.asarray(derivatives)

    def interpolation_errors(self, progress, joints):
        state = self.model.state(self.row(progress, joints), self.finger)
        targets, _ = self.targets(progress)
        residuals = []
        for arm, target in zip(self.active, targets, strict=True):
            actual = self.model.chains[arm].forward(state)
            if not self.carrying:
                actual, target = actual @ self.model.tip, target @ self.model.tip
            residuals.append(pose_error(actual, target))
        return np.max(residuals, axis=0)

    def accepts_interpolation(self, left, q_left, right, q_right):
        return np.all(self.interpolation_errors((left + right) / 2, (q_left + q_right) / 2)
                      <= [.0001, .001])

    def fixed(self, count):
        progress = np.linspace(0., 1., count)
        joints = [self.start]
        for point in progress[1:]:
            joints.append(self.solve(point, joints[-1]))
        return AdaptiveIKSamples(progress, np.asarray(joints), count - 1, 0)

    def audit(self, samples, limits):
        rows = [self.row(s, q) for s, q in zip(samples.progress, samples.joints, strict=True)]
        endpoint = max(np.max(np.abs(rows[0] - self.begin)), np.max(np.abs(rows[-1] - self.end)))
        if endpoint > 1e-5:
            raise ValueError(f'{self.phase["id"]}: endpoint differs by {endpoint:.4g} rad')
        rows[0], rows[-1] = self.begin.copy(), self.end.copy()
        times, _, spline, _ = controller_spline(np.asarray(rows).tolist(), samples.progress, limits, self.phase['id'])
        checks = np.sort(np.r_[times, (times[:-1] + times[1:]) / 2])
        closure = np.zeros(2)
        max_path_error, overlap = 0., 0.
        prev_time, prev_move = 0., False
        model = self.model
        tip_start = (self.start_pose @ model.tip)[:3, 3]
        tip_end = (self.end_pose @ model.tip)[:3, 3]
        for t in checks:
            row = spline(t)
            state = model.state(row, self.finger)
            held = [model.chains[a].forward(state) @ self.inverse[a] for a in HOLDERS]
            np.maximum(closure, pose_error(*held), out=closure)
            beam = held[0] if self.carrying else model.scene['beam']['target_pose']
            reason = model.clear(beam, row, self.finger, gripping=True, seated=not self.carrying,
                                 screw=self.screw, margin=True)
            if reason:
                raise ValueError(f'{self.phase["id"]} at {t:.3f} s: {reason}')
            if self.carrying:
                point, first, last = beam[:3, 3], self.start_pose[:3, 3], self.end_pose[:3, 3]
                speed = spline(t, nu=1)
                moving = all(np.max(np.abs(speed[model.slices[a]])) > 1e-4 for a in (*HOLDERS, model.worker))
                overlap += (t - prev_time) if prev_move and moving else 0.
                prev_time, prev_move = t, moving
            else:
                point = (model.chains[model.worker].forward(state) @ model.tip)[:3, 3]
                first, last = tip_start, tip_end
            max_path_error = max(max_path_error, float(point_segment_distance(point, first, last)))
        if closure[0] > .002 or closure[1] > np.deg2rad(1):
            raise ValueError(f'{self.phase["id"]}: exceeds original rigid-grasp tolerance')
        if self.carrying and overlap <= .01:
            raise ValueError('The three active arms no longer overlap during the carry')
        return dict(duration_s=float(times[-1]), model_checks=len(checks),
                    max_closure_m=float(closure[0]), max_closure_rad=float(closure[1]),
                    max_path_deviation_m=max_path_error, endpoint_error_rad=float(endpoint),
                    three_arm_overlap_s=float(overlap))


def compare(phase, count, limits):
    results = {}
    for name in ('fixed', 'adaptive'):
        start = perf_counter()
        samples = (phase.fixed(count) if name == 'fixed' else
                   sample_adaptive_ik(phase.start, phase.solve, phase.tangent, phase.accepts_interpolation))
        results[name] = dict(ik_wall_s=perf_counter()-start, knots=len(samples.progress),
                             ik_requests=samples.ik_calls, rejected_steps=samples.rejected_steps,
                             arm_ik_calls=len(phase.active)*samples.ik_calls)
        start = perf_counter()
        results[name].update(phase.audit(samples, limits), model_audit_wall_s=perf_counter()-start)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path, help='wood-frame plan archive directory')
    parser.add_argument('--output', type=Path, required=True, help='diagnostics JSON path')
    args = parser.parse_args()
    plan, description, layout, layout_file_hash = load_recording(args.reference)
    cfg_path = REPO / 'uwa_cell_tasks/config/carton_drawing_fast.yaml'
    cfg = configuration(cfg_path)
    limits = tuple(cfg[key] for key in ('joint_velocity_rad_s', 'joint_acceleration_rad_s2', 'joint_jerk_rad_s3'))
    phases = {phase['id']: phase for phase in plan['phases']}
    scene = model_scene(plan['scene'])
    report = dict(plan_sha256=plan['sha256'], description_sha256=plan['description_sha256'],
                  layout_sha256=plan['layout_sha256'], archived_layout_file_sha256=layout_file_hash,
                  planning_profile_sha256=sha256(cfg_path.read_bytes()), joint_limits=list(limits),
                  neighbor_margin_m=.04, model_only=True, phases={})
    with TemporaryDirectory(prefix='wood-frame-ik-audit-') as directory:
        model = WoodModel(Path(directory), description, layout, scene)
        if list(model.names) != plan['joint_names']:
            raise ValueError('Archived joint order does not match the regenerated model')
        for name, count in FIXED_KNOTS.items():
            phase = RecordedWoodPhase(model, phases[name], plan['grasp']['object_to_tcp'])
            report['phases'][name] = compare(phase, count, limits)
    write_json(args.output, report)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
