"""Use the preferred accepted carton pose; check it against the independent second view."""

import argparse
import asyncio
import json
from pathlib import Path
import shutil
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from carton_camera_session import read_json, sha256, validate_session, write_session
import carton_hydrogen

CENTER_LIMIT_M = .030
ANGLE_LIMIT_DEG = 3.
ASSET = Path(__file__).resolve().parents[1]/'uwa_cell_description/assets/carton_avocado_v1/asset.json'
PROJECTION_IMAGES = ('verification-image.jpg', 'verification-overlay.jpg')


def carton_dimensions(*bindings):
    geometry = bindings[0].get('physical_carton') if bindings else None
    if any(binding.get('physical_carton') != geometry for binding in bindings[1:]):
        raise ValueError('Camera poses use different measured carton geometry.')
    return geometry['dimensions_m'] if geometry else read_json(ASSET)['dimensions_m']


def transform(value):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-9, rtol=0)
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-7, rtol=0)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-7, rtol=0)):
        raise ValueError('Invalid rigid camera/object transform.')
    return matrix


class PoseDisagreement(ValueError):
    def __init__(self, message, comparison):
        super().__init__(message)
        self.comparison = comparison


def half_turn(dimensions):
    """Relabel opposite upright carton corners around the same physical centre."""
    dimensions = np.asarray(dimensions, dtype=float)
    if dimensions.shape != (3,) or not np.isfinite(dimensions).all() or np.any(dimensions <= 0):
        raise ValueError('Three positive finite carton dimensions required.')
    symmetry = np.diag([-1., -1., 1., 1.])
    symmetry[:2, 3] = dimensions[:2]
    return symmetry


def compare_poses(first, second, dimensions=None):
    first, second = transform(first), transform(second)
    raw_angle = float(np.rad2deg(Rotation.from_matrix(first[:3, :3].T @ second[:3, :3]).magnitude()))
    raw_distance = float(np.linalg.norm(first[:3, 3]-second[:3, 3]))
    symmetry_degrees = 0
    anchor = np.zeros(3)
    if dimensions is not None:
        symmetry = half_turn(dimensions)
        alternative = second @ symmetry
        angle = float(np.rad2deg(Rotation.from_matrix(first[:3, :3].T @ alternative[:3, :3]).magnitude()))
        if angle < raw_angle:
            second = alternative
            symmetry_degrees = 180
        anchor[:2] = np.asarray(dimensions)[:2]/2
    centre_first = first[:3, :3] @ anchor + first[:3, 3]
    centre_second = second[:3, :3] @ anchor + second[:3, 3]
    comparison = dict(position_difference_m=float(np.linalg.norm(centre_first-centre_second)),
        angle_difference_deg=float(np.rad2deg(Rotation.from_matrix(first[:3, :3].T @ second[:3, :3]).magnitude())),
        position_reference='carton_base_centre' if dimensions is not None else 'object_origin',
        second_pose_relabelled_deg=symmetry_degrees,
        raw_frame_position_difference_m=raw_distance, raw_frame_angle_difference_deg=raw_angle)
    return first, second, anchor, comparison


def select_pose(poses, verification=None, *, dimensions=None):
    """All input poses already passed the unchanged single-camera fit criteria."""
    if not poses:
        raise ValueError('Neither camera produced an accepted current carton pose.')
    if len(poses) == 1:
        check = verification or {'status': 'unavailable'}
        if check['status'] == 'contradicted':
            raise ValueError('The second view visibly contradicts the accepted carton pose.')
        if check['status'] not in {'confirmed', 'occluded', 'uncertain', 'unavailable'}:
            raise ValueError('Invalid second-view verification status.')
        return transform(poses[0]), dict(mode='single_confirmed' if check['status'] == 'confirmed' else 'single_view',
                                         verification=check)
    if len(poses) != 2:
        raise ValueError('Expected one or two independent camera fits.')
    first, second, anchor, comparison = compare_poses(*poses, dimensions)
    distance, angle = comparison['position_difference_m'], comparison['angle_difference_deg']
    # User24November: OAK4 remains metric primary; accept centre discrepancy up to30mm.
    # User25November: accept up to3degrees; roundoff at the exact boundary only.
    if distance > CENTER_LIMIT_M or angle > ANGLE_LIMIT_DEG + 1e-12:
        suffix = ' after 180-degree symmetry alignment' if dimensions is not None else ''
        raise PoseDisagreement(f'Camera poses disagree{suffix}: {distance*1000:.3f} mm / {angle:.3f} deg '
                               f'(limits centre <=30 mm / angle <={ANGLE_LIMIT_DEG:g} deg).', comparison)
    return first.copy(), dict(mode='primary_checked', **comparison,
                        centre_limit_m=CENTER_LIMIT_M, angle_limit_deg=ANGLE_LIMIT_DEG,
                        symmetry_policy='upright_half_turn' if dimensions is not None else 'labelled_frame',
                        weights=[1., 0.], absolute_accuracy_validated=False)


def symmetry_diagnostic(first, second, dimensions):
    """Keep the residual at the aligned corner as an additional diagnostic."""
    symmetry = half_turn(dimensions)
    equivalent = transform(second) @ symmetry
    first = transform(first)
    return dict(interpretation='Equivalent half-turn frame; remaining metric disagreement is not waived',
        position_reference='aligned_object_origin',
        position_difference_m=float(np.linalg.norm(equivalent[:3, 3]-first[:3, 3])),
        angle_difference_deg=float(np.rad2deg(Rotation.from_matrix(
            first[:3, :3].T@equivalent[:3, :3]).magnitude())))


def accepted_binding(path, description):
    from uwa_cell_tasks.hardware_registration import validate_per_arm_binding

    proof = read_json(path.parent/'registration.json')
    binding = read_json(path)
    if proof.get('success') is not True or Path(proof['object_pose']).resolve() != path.resolve():
        raise ValueError('An independent successful image registration is required for each metric pose.')
    validate_per_arm_binding(description, binding)
    for source, digest in binding['source_inputs'].items():
        if sha256(Path(source)) != digest:
            raise ValueError('Carton fit source changed: '+source)
    return binding


def second_view_projection(view, world_pose, description, *, dimensions=None, now=None):
    import cv2
    from uwa_cell_gazebo.charuco_views import Chain
    from hardware_board_reference import right_board_camera_by_arm

    session = validate_session(read_json(Path(view['session'])), Path(view['intrinsics']),
                               photo=read_json(Path(view['metadata'])), now=now)
    optics = session['optics']
    base_camera = right_board_camera_by_arm(session['T_camera_board'])['right_front']
    world_camera = Chain(description, 'world', 'right_front_base_link').forward({}) @ base_camera
    camera_object = np.linalg.inv(world_camera) @ transform(world_pose)
    if dimensions is None:
        dimensions = carton_dimensions()
    length, width, height = dimensions
    points = np.array([[x, y, z] for z in (0, height) for y in (0, width) for x in (0, length)])
    if ((camera_object[:3, :3] @ points.T).T + camera_object[:3, 3])[:, 2].min() <= 0:
        return camera_object, optics, None
    pixels = cv2.projectPoints(points, cv2.Rodrigues(camera_object[:3, :3])[0], camera_object[:3, 3],
                               np.asarray(optics['K']), np.asarray(optics['D']))[0].reshape(-1, 2)
    return camera_object, optics, pixels


async def projected_verification(view, world_pose, description, output, *, dimensions=None):
    import cv2

    if dimensions is None:
        dimensions = carton_dimensions()
    camera_object, optics, pixels = second_view_projection(view, world_pose, description, dimensions=dimensions)
    if pixels is None:
        return dict(status='unavailable', reason='Predicted carton is behind the second camera.')
    native_width, native_height = optics['image_size']
    low = np.floor(pixels.min(axis=0)-100).astype(int)
    high = np.ceil(pixels.max(axis=0)+100).astype(int)
    x0, y0 = np.maximum(low, [0, 0])
    x1, y1 = np.minimum(high, [native_width, native_height])
    if x1 <= x0 or y1 <= y0:
        return dict(status='unavailable', reason='Predicted carton is outside the second image.')
    image = cv2.imread(view['image'])
    if image is None or list(image.shape[1::-1]) != optics['image_size']:
        raise ValueError('Invalid second-view image.')
    viewport = tuple(map(int, (x0, y0, x1, y1)))
    # Import only here, within the normal ROS offline environment.
    from register_carton_from_oak import carton_overlay
    plain = carton_overlay(image, None, None, None, dimensions, viewport=viewport)
    overlay = carton_overlay(image, camera_object, np.asarray(optics['K']), np.asarray(optics['D']),
                              dimensions, viewport=viewport)
    evidence = []
    for name, frame in zip(PROJECTION_IMAGES, (plain, overlay), strict=True):
        encoded, data = cv2.imencode('.jpg', frame)
        if not encoded:
            raise OSError('Could not encode the projected second-view images.')
        evidence.append(data.tobytes())
        (output/name).write_bytes(evidence[-1])
    answer = await carton_hydrogen.inspect_projected_carton(*evidence, output)
    return dict(answer, viewport=list(viewport), model=carton_hydrogen.MODEL, effort=carton_hydrogen.EFFORT)


def projection_inputs(description, metric_camera, pose, second_camera, view):
    files = dict(description=description, metric_pose=Path(pose),
                 **{key: Path(view[key]) for key in ('image', 'metadata', 'intrinsics', 'session')})
    return dict(metric_camera=metric_camera, second_camera=second_camera,
                sources={key: dict(path=str(path.resolve()), sha256=sha256(path))
                         for key, path in files.items()})


async def save_projected_verification(manifest, output):
    """Run the ordinary image check early, without selecting or publishing a pose."""
    if manifest.get('gemini_enabled') is not True:
        raise ValueError('Projected verification requires the enabled second-view image check.')
    description_path = Path(manifest['description'])
    description = description_path.read_text()
    views = manifest['views']
    (metric_camera,) = (name for name, view in views.items() if view.get('pose'))
    (second_camera,) = (name for name in views if name != metric_camera)
    metric = views[metric_camera]
    view = views[second_camera]
    if metric.get('session'):
        validate_session(read_json(Path(metric['session'])), Path(metric['intrinsics']),
                         photo=read_json(Path(metric['metadata'])))
    binding = accepted_binding(Path(metric['pose']), description)
    inputs = projection_inputs(description_path, metric_camera, metric['pose'], second_camera, view)
    output.mkdir()
    check = await projected_verification(view, binding['T_world_object_candidate'], description, output,
                                         dimensions=carton_dimensions(binding))
    images = {name: sha256(output/name) for name in PROJECTION_IMAGES if (output/name).is_file()}
    write_session(output/'projection.json', dict(inputs=inputs, verification=check, images=images))


def load_projected_verification(source, expected_inputs, output):
    cached = read_json(source/'projection.json')
    if cached['inputs'] != expected_inputs:
        raise ValueError('Speculative second-view inputs differ from the selected current fit.')
    check = cached['verification']
    if (check['status'] not in {'confirmed', 'occluded', 'uncertain', 'contradicted', 'unavailable'}
            or not isinstance(check['reason'], str) or not check['reason'].strip()):
        raise ValueError('Invalid speculative second-view result.')
    names = set(PROJECTION_IMAGES) if check['status'] != 'unavailable' else set()
    if set(cached['images']) != names:
        raise ValueError('Speculative second-view image evidence is incomplete.')
    for name in names:
        if sha256(source/name) != cached['images'][name]:
            raise ValueError('Speculative second-view image changed.')
    for name in names:
        shutil.copyfile(source/name, output/name)
    return check


def combine(manifest, output, *, prechecked=None):
    output.mkdir()
    description_path = Path(manifest['description'])
    description = description_path.read_text()
    views = manifest['views']
    for view in views.values():
        if view.get('pose') and view.get('session'):
            validate_session(read_json(Path(view['session'])), Path(view['intrinsics']),
                             photo=read_json(Path(view['metadata'])))
    accepted = [(name, accepted_binding(Path(view['pose']), description)) for name, view in views.items() if view.get('pose')]
    # Do not let manifest insertion order choose a different metric primary.
    accepted.sort(key=lambda item: item[0] != 'oak4')
    dimensions = carton_dimensions(*(binding for _, binding in accepted))
    verification = None
    used_precheck = False
    if len(accepted) == 1:
        metric_camera, binding = accepted[0]
        world_pose = binding['T_world_object_candidate']
        for name, view in views.items():
            if name != metric_camera and view.get('image') and view.get('session'):
                if manifest.get('gemini_enabled') is not True:
                    verification = dict(status='unavailable', reason='Additional Gemini image transfer awaits explicit authorization.')
                else:
                    if prechecked is not None:
                        try:
                            validate_session(read_json(Path(view['session'])), Path(view['intrinsics']),
                                             photo=read_json(Path(view['metadata'])))
                            inputs = projection_inputs(description_path, metric_camera, views[metric_camera]['pose'], name, view)
                            verification = load_projected_verification(prechecked, inputs, output)
                            used_precheck = True
                            continue
                        except (ValueError, OSError, KeyError, TypeError) as error:
                            print(f'Speculative verification unusable: {error}', file=sys.stderr)
                    try:
                        verification = asyncio.run(projected_verification(
                            view, world_pose, description, output, dimensions=dimensions))
                    except (ValueError, OSError, RuntimeError, TimeoutError) as error:
                        verification = dict(status='unavailable', reason=str(error))
    report = dict(views=views, verification=verification, success=False, absolute_accuracy_validated=False)
    if used_precheck:
        report['verification_origin'] = 'speculative'
    try:
        if not accepted:
            labels = {'oak4': 'OAK4', 'oak_usb': 'OAK Pro'}
            failures = []
            for name, view in views.items():
                reason = view.get('fit_rejected') or view.get('unavailable')
                if reason == carton_hydrogen.INDIVIDUAL_QUOTA_REACHED:
                    raise ValueError(reason)
                if reason:
                    failures.append(f'{labels.get(name, name)} · {reason}')
            if failures:
                raise ValueError('No accepted carton pose. ' + ' · '.join(failures))
        pose, decision = select_pose([b['T_world_object_candidate'] for _, b in accepted], verification,
                                     dimensions=dimensions)
        primary_name, binding = accepted[0]
        # Preserve every primary transform exactly, including both arm bindings.
        # The secondary observation contributes evidence, never a pose correction.
        for _, other in accepted:
            binding['source_inputs'].update(other['source_inputs'])
        # Bind failed-view pixels and the categorical decision as evidence too.
        for view in views.values():
            for key in ('image', 'metadata', 'intrinsics', 'session', 'pose'):
                if view.get(key):
                    path = Path(view[key]).resolve()
                    binding['source_inputs'][str(path)] = sha256(path)
        for path in [Path(__file__), Path(carton_hydrogen.__file__), ASSET, *sorted(output.glob('verification-*jpg'))]:
            binding['source_inputs'][str(path.resolve())] = sha256(path)
        binding['multiview'] = dict(decision, primary_camera=primary_name, accepted_cameras=[n for n, _ in accepted])
        report.update(success=True, **binding['multiview'])
        write_session(output/'decision.json', report)
        binding['source_inputs'][str((output/'decision.json').resolve())] = sha256(output/'decision.json')
        from uwa_cell_tasks.hardware_registration import validate_per_arm_binding
        validate_per_arm_binding(description, binding)
        write_session(output/'object-pose.json', binding)
        write_session(output/'registration.json', dict(report, object_pose=str(output/'object-pose.json'),
                                                       T_world_object=pose.tolist()))
        return dict(pose=str(output/'object-pose.json'), primary_camera=primary_name, **decision)
    except ValueError as error:
        if isinstance(error, PoseDisagreement):
            report['pose_comparison'] = error.comparison
        if len(accepted) == 2:
            report['rectangle_symmetry_diagnostic'] = symmetry_diagnostic(
                accepted[0][1]['T_world_object_candidate'], accepted[1][1]['T_world_object_candidate'], dimensions)
        write_session(output/'decision.json', dict(report, error=str(error)))
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--project-only', action='store_true')
    mode.add_argument('--prechecked', type=Path)
    args = parser.parse_args()
    manifest = read_json(args.manifest)
    if args.project_only:
        async def run_until_cancelled():
            loop = asyncio.get_running_loop()
            task = asyncio.current_task()

            def cancel():
                loop.remove_reader(sys.stdin)
                task.cancel()

            # The runner owns the pipe. EOF also cancels if the runner exits.
            loop.add_reader(sys.stdin, cancel)
            try:
                await save_projected_verification(manifest, args.output.resolve())
            finally:
                loop.remove_reader(sys.stdin)

        try:
            asyncio.run(run_until_cancelled())
        except asyncio.CancelledError:
            raise SystemExit(1) from None
    else:
        print(json.dumps(combine(manifest, args.output.resolve(), prechecked=args.prechecked)))
