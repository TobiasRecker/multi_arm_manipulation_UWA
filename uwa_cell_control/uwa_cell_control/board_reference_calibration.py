"""Reuse automatic wrist acquisition with fixed optics to locate new boards.

No external-camera pose, device access, robot command or automatic activation.
The prepared board positions are planning estimates, never fit constraints.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import yaml

from uwa_cell_calibration.storage import atomic_json, validate_result
from uwa_cell_description.calibration_profile import rigid
from .board_photo_evaluation import mean_pose, pose_from_observation, project


def prepare(layout, definition, output, *, left_center=(-.075, 0.), right_center=(.075, 0.)):
    """Freeze the old robot model and change only the board acquisition target."""
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    definition = Path(definition).resolve()
    hardware = yaml.safe_load(definition.read_text())
    frozen = deepcopy(layout)
    frozen.pop('calibration_profile', None)  # Already materialized; never apply twice.
    frozen.pop('external_camera_pair', None)
    target = frozen['charuco']
    for key in ('dictionary', 'squares_x', 'squares_y', 'square_length',
                'marker_length', 'margin', 'thickness', 'pixels_per_square'):
        target[key] = hardware['charuco'][key]
    target['view_height'] = .75  # Larger target needs more image coverage, not slower motion.
    target['view_offset'] = .45  # Keep the camera closer to its own base, with more board distance.
    for side, xy in (('left', left_center), ('right', right_center)):
        xy = np.asarray(xy, float)
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError('Planning centre must contain two finite metre coordinates')
        target['boards'][side].update(
            center_xyz=[*xy.tolist(), hardware['installation']['printed_surface_above_table_m']],
            yaw=float(np.pi / 2), marker_start=hardware['charuco']['boards'][side]['marker_start'])
    frozen['board_reference_acquisition'] = dict(
        purpose='fixed_optics_board_reference', board_definition=str(definition),
        board_definition_sha256=hashlib.sha256(definition.read_bytes()).hexdigest(),
        board_pose_source='Approximate tabletop placement for planning only; not an OAK pose or calibration',
        velocity_limit_rad_s=.1, acceleration_limit_rad_s2=.2,
        external_camera_used=False, automatic_activation=False)
    for rid in ('left_rear', 'right_rear'):
        arm = frozen.get('calibration', {}).get('robots', {}).get(rid, {})
        if not arm.get('camera') or not arm.get('fit', {}).get('T_tool0_camera'):
            raise ValueError(rid + ': existing individual intrinsics and hand-eye required')
    path = output / 'layout.yaml'
    path.write_text(yaml.safe_dump(frozen, sort_keys=False))
    atomic_json(output/'acquisition-profile.json',dict(
        layout=str(path),layout_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        purpose='fixed_optics_board_reference',initial_capture_role='fit',additional_views=40,
        total_views=41,fit_views=33,validation_views=8,
        velocity_limit_rad_s=.1,acceleration_limit_rad_s2=.2,
        external_camera_used=False,activated=False,
        planning_centres_are_measured=False,
        cameras={rid:dict(focus=frozen['calibration']['robots'][rid]['camera']['focus'],
            image_size=frozen['calibration']['robots'][rid]['camera']['image_size'],
            capture_source='http_vga') for rid in ('left_rear','right_rear')}))
    return path


def motion_limits(layout):
    profile = layout.get('board_reference_acquisition')
    if profile is None:
        return .05, .10  # Historical acquisition default, unchanged.
    if (profile.get('purpose') != 'fixed_optics_board_reference'
            or profile.get('velocity_limit_rad_s') != .1
            or profile.get('acceleration_limit_rad_s2') != .2):
        raise ValueError('Prepared PRO acquisition limits changed')
    return .1, .2


def fit_reference(metadata, records):
    """Fit only T_base_newboard; validation images never enter the objective."""
    layout = metadata['layout']
    mode = layout.get('board_reference_acquisition', {})
    if mode.get('purpose') != 'fixed_optics_board_reference':
        raise ValueError('Expected a prepared fixed-optics board-reference session')
    rid = metadata['robot_id']
    arm = layout['calibration']['robots'][rid]
    camera = arm['camera']
    optics = dict(K=np.asarray(camera['camera_matrix'], float), D=np.asarray(camera['distortion'], float))
    tool_camera = rigid(arm['fit']['T_tool0_camera'])
    accepted = [r for r in records if r.get('accepted') is True]
    train = [r for r in accepted if r['role'] == 'fit']
    checks = [r for r in accepted if r['role'] == 'validation']
    if len(train) < 12 or len(checks) < 6 or not 30 <= len(accepted) <= 80:
        raise ValueError('Reuse the reviewed series: at least 30 views, 12 fit and 6 independent check views')
    if len({r['pixel_sha256'] for r in accepted}) != len(accepted):
        raise ValueError('Repeated image payloads are not independent views')
    expected_source = metadata.get('capture_source', {'kind': 'http_vga'})
    per_view = []
    for r in accepted:
        if (r.get('robot_id') != rid or r['image_size'] != camera['image_size']
                or r['camera_settings']['focusAuto'] is not False
                or r['camera_settings']['focus'] != camera['focus']
                or r.get('capture_source', {'kind': 'http_vga'}) != expected_source
                or r['role'] not in ('fit', 'validation')):
            raise ValueError('Observation robot, native format, fixed focus or image source differs from adopted optics')
        observed, rms = pose_from_observation(r, optics)
        base_camera = rigid(r['T_base_tool0']) @ tool_camera
        per_view.append((r, base_camera, base_camera @ observed, rms))
    initial = mean_pose([pose for r, _, pose, _ in per_view if r['role'] == 'fit'])

    def matrix(v):
        value = np.eye(4)
        value[:3, :3] = Rotation.from_rotvec(v[:3]).as_matrix()
        value[:3, 3] = v[3:]
        return value

    def residual(v):
        board = matrix(v)
        errors = []
        for r, base_camera, _, _ in per_view:
            if r['role'] == 'fit':
                objects = np.asarray(r['object_points'], float)
                pose = np.linalg.inv(base_camera) @ board
                if np.min((objects @ pose[:3, :3].T + pose[:3, 3])[:, 2]) <= 0:
                    raise ValueError('Board solution behind the camera')
                errors.extend((project(objects, pose, optics) - np.asarray(r['image_points'])).ravel())
        return np.asarray(errors)

    seed = np.r_[Rotation.from_matrix(initial[:3, :3]).as_rotvec(), initial[:3, 3]]
    fit = least_squares(residual, seed, xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=200)
    if not fit.success or not np.isfinite(fit.x).all():
        raise ValueError('Fixed-optics board fit did not converge')
    board = matrix(fit.x)
    errors, distances, angles, evidence = [], [], [], []
    for r, base_camera, individual, image_rms in per_view:
        rms = float(np.sqrt(np.mean(np.sum((project(np.asarray(r['object_points']),
            np.linalg.inv(base_camera) @ board, optics) - np.asarray(r['image_points'])) ** 2, axis=1))))
        evidence.append(dict(sample_id=r['sample_id'], role=r['role'],
                             individual_pnp_rms_px=image_rms, fixed_board_reprojection_rms_px=rms))
        if r['role'] == 'validation':
            errors.append(rms)
            distances.append(np.linalg.norm(individual[:3, 3] - board[:3, 3]))
            angles.append(np.degrees(Rotation.from_matrix(individual[:3, :3] @ board[:3, :3].T).magnitude()))
    quality = dict(median_reprojection_rms_px=float(np.median(errors)),
                   board_translation_rms_m=float(np.sqrt(np.mean(np.square(distances)))),
                   board_rotation_rms_deg=float(np.sqrt(np.mean(np.square(angles)))))
    result = dict(schema_version=1, mode='hardware', passed=True, activated=False,
        purpose='fixed_optics_board_reference', absolute_accuracy_validated=False,
        external_camera_used=False, board_definition_sha256=mode['board_definition_sha256'],
        source_profile_id=layout['calibration']['profile_id'],
        adopted_optics_sha256=hashlib.sha256(json.dumps(
            dict(camera=camera,T_tool0_camera=arm['fit']['T_tool0_camera']),
            sort_keys=True,separators=(',',':')).encode()).hexdigest(),
        intrinsics_modified=False, handeye_modified=False, base_geometry_modified=False,
        robots={rid: dict(passed=True, fit_count=len(train), validation_count=len(checks),
            excluded_samples=[], T_tool0_camera=arm['fit']['T_tool0_camera'], T_base_board=board.tolist(),
            validation=quality, observations=evidence)})
    try:
        validate_result(result)  # Existing count, rigidity and 1px/5mm/0.5deg limits.
    except ValueError as error:
        result['passed'] = False
        result['robots'][rid]['passed'] = False
        result['profile_validation_error'] = str(error)
    return result


def binding_candidate(results, adopted_path, definition):
    """Transfer both measured rear-board poses through the adopted base pairs."""
    definition=Path(definition)
    board_hash=hashlib.sha256(definition.read_bytes()).hexdigest()
    adopted_path=Path(adopted_path)
    adopted=json.loads(adopted_path.read_text())
    if adopted.get('status')!='fixed_user_accepted':
        raise ValueError('The existing physical base pairs must remain adopted')
    poses={};optics_updates={}
    for side in ('left','right'):
        rid=side+'_rear';result=results[side]
        validate_result(result)
        if (result.get('purpose') not in ('fixed_optics_board_reference','wrist_recalibrated_board_reference')
                or result.get('board_definition_sha256')!=board_hash
                or set(result['robots'])!={rid}):
            raise ValueError('Each result must match the PRO definition and its own rear arm')
        if result['purpose']=='wrist_recalibrated_board_reference':
            evidence=result.get('wrist_recalibration',{})
            if (evidence.get('intrinsics_passed') is not True or evidence.get('handeye_passed') is not True
                    or evidence.get('held_out_roles_preserved') is not True
                    or not result.get('intrinsics_modified') or not result.get('handeye_modified')):
                raise ValueError('Recalibrated wrist reference needs separately passed optics and held-out evidence')
            optics_updates[rid]=deepcopy(evidence)
        measured=rigid(result['robots'][rid]['T_base_board'])
        old_rear=rigid(adopted['robots'][rid]['T_base_board'])
        for arm in (side+'_front',rid):
            old=rigid(adopted['robots'][arm]['T_base_board'])
            poses[arm]=dict(board_id=side+'_table_board',parent_frame=arm+'_base_link',
                T_base_board=(old@np.linalg.inv(old_rear)@measured).tolist(),
                method='New rear-board fit transferred through unchanged adopted base-pair relation')
    return dict(schema_version=1,status='candidate_not_activated',
        board_generation='uwa_charuco_professional_v1',board_definition_sha256=board_hash,
        adopted_physical_base_reference=str(adopted_path.resolve()),
        adopted_reference_sha256=hashlib.sha256(adopted_path.read_bytes()).hexdigest(),
        robots=poses,source_results_sha256={side:hashlib.sha256(json.dumps(result,
            sort_keys=True,separators=(',',':')).encode()).hexdigest() for side,result in results.items()},
        wrist_optics_candidates=optics_updates,
        physical_base_bindings_changed=False,external_camera_used=False,activated=False)
