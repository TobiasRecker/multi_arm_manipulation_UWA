#!/usr/bin/env python3
"""Build a review-only overview and two details from one native entry image."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile

from PIL import Image, ImageDraw, ImageFont


MAX_SIZE = (1920, 1440)
ARMS = ('right_front', 'right_rear')
LABELS = {'right_front': 'Right front', 'right_rear': 'Right rear'}
COLORS = {'right_front': '#fedb7d', 'right_rear': '#93dcff'}


def _read(path):
    return json.loads(Path(path).read_text())


def _final_positions(value):
    record = value if isinstance(value, dict) else _read(value)
    for key in ('entry_final_positions', 'final_positions', 'positions'):
        if key in record:
            return record[key]
    return record


def _projected_windows(image_size, image_name, metadata, camera_session, intrinsics,
                       entry_review, object_pose, positions):
    import cv2
    import numpy as np
    from uwa_cell_gazebo.charuco_views import Chain

    from carton_camera_session import timestamp, validate_session
    from carton_multiview import carton_dimensions, transform
    from hardware_board_reference import right_board_camera_by_arm

    photo = _read(metadata)
    standard = photo['standard']
    if (photo['success'] is not True or photo['mode'] != 'standard'
            or standard['path'] != image_name
            or (standard['width'], standard['height']) != image_size):
        raise ValueError('Entry photo and capture metadata differ.')
    # Validate at the capture time so the same evidence can be reviewed offline.
    session = validate_session(_read(camera_session), Path(intrinsics),
                               now=timestamp(photo['started_at']), photo=photo)
    camera = session['optics']
    if tuple(camera['image_size']) != image_size:
        raise ValueError('Entry resolution differs from the calibrated camera.')
    review = _read(entry_review)
    if review['phase'] != 'entry':
        raise ValueError('Expected the open-entry model.')
    description = Path(review['preview_urdf']).read_bytes()
    if sha256(description).hexdigest() != review['preview_urdf_sha256']:
        raise ValueError('Open-entry description changed.')
    description = description.decode()
    world_base = Chain(description, 'world', 'right_front_base_link').forward({})
    base_camera = right_board_camera_by_arm(session['T_camera_board'])['right_front']
    camera_world = np.linalg.inv(world_base @ base_camera)
    pose = _read(object_pose)
    world_carton = transform(pose['T_world_object_candidate'])
    carton_world = np.linalg.inv(world_carton)
    dimensions = np.asarray(carton_dimensions(pose), dtype=float)
    if dimensions.shape != (3,) or not np.isfinite(dimensions).all() or np.any(dimensions <= 0):
        raise ValueError('Invalid carton dimensions.')
    positions = _final_positions(positions)

    windows = {}
    for arm in ARMS:
        flange = Chain(description, 'world', f'{arm}_tool0')
        arm_positions = {}
        for name, kind, _, _ in flange.joints:
            if kind in ('continuous', 'revolute'):
                value = positions[name]
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError(f'Invalid final joint position for {name}.')
                arm_positions[name] = value
        if len(arm_positions) != 6:
            raise ValueError(f'Expected six measured arm joints for {arm}.')
        # The photo is taken at the confirmed fully open entry. Zero is the
        # model's open knuckle value, including the coupled finger joints.
        tips = [
            Chain(description, 'world', f'{arm}_robotiq_85_{side}_finger_tip_link').forward(arm_positions)
            for side in ('left', 'right')
        ]
        points = np.vstack([
            [tip[:3, 3], tip[:3, 3] + tip[:3, 2] * .05] for tip in tips
        ])
        midpoint = points.mean(axis=0)
        local = carton_world[:3, :3] @ midpoint + carton_world[:3, 3]
        distances = np.abs([local[0], local[0] - dimensions[0], local[1], local[1] - dimensions[1]])
        wall = int(np.argmin(distances))
        if distances[wall] > .12 or abs(local[2] - dimensions[2]) > .12:
            raise ValueError(f'{arm} is outside the expected carton contact region.')
        normal, tangent = wall // 2, 1 - wall // 2
        along_wall = np.clip(local[tangent] + np.array([-.065, .065]), 0, dimensions[tangent])
        patch = np.zeros((4, 3))
        patch[:, normal] = dimensions[normal] if wall % 2 else 0
        patch[:, tangent] = np.tile(along_wall, 2)
        patch[:, 2] = np.repeat([max(0, dimensions[2] - .055), dimensions[2]], 2)
        world_patch = patch @ world_carton[:3, :3].T + world_carton[:3, 3]
        world = np.vstack([points, world_patch])
        view = world @ camera_world[:3, :3].T + camera_world[:3, 3]
        if not np.isfinite(view).all() or np.any(view[:, 2] <= 0):
            raise ValueError(f'{arm} contact region is behind the camera.')
        try:
            pixels = cv2.projectPoints(view, np.zeros(3), np.zeros(3),
                                       np.asarray(camera['K']), np.asarray(camera['D']))[0].reshape(-1, 2)
        except cv2.error as error:
            raise ValueError('Cannot project the contact region with the calibrated optics.') from error
        if not np.isfinite(pixels).all() or np.any(pixels < 0) or np.any(pixels >= image_size):
            raise ValueError(f'{arm} contact region extends beyond the image.')
        low, high = pixels.min(axis=0), pixels.max(axis=0)
        margin = max(64, .3 * max(high - low))
        origin = np.maximum(np.floor(low - margin), 0).astype(int)
        end = np.minimum(np.ceil(high + margin), image_size).astype(int)
        if np.any(end - origin < 80) or (end[0] - origin[0]) > image_size[0] / 2:
            raise ValueError(f'{arm} contact detail cannot be framed reliably.')
        windows[arm] = tuple(map(int, (*origin, *end)))
    return windows


def _contact_sheet(source, windows):
    scale = min(1, 744 / source.width, 620 / source.height)
    overview = source.resize((round(source.width * scale), round(source.height * scale)),
                             Image.Resampling.LANCZOS, reducing_gap=3).convert('RGB')
    outline = ImageDraw.Draw(overview)
    scale_x, scale_y = overview.width / source.width, overview.height / source.height
    panels = [('Overview', '#f7f9fb', overview)]
    for arm, (left, top, right, bottom) in windows.items():
        detail = source.crop((left, top, right, bottom))
        detail.thumbnail((556, 620))
        panels.append((LABELS[arm], COLORS[arm], detail.convert('RGB')))
        outline.rectangle((left * scale_x, top * scale_y, right * scale_x, bottom * scale_y),
                          outline=COLORS[arm], width=3)

    margin, gap, heading = 12, 16, 36
    width = 2 * margin + sum(panel.width for _, _, panel in panels) + 2 * gap
    height = 2 * margin + heading + max(panel.height for _, _, panel in panels)
    sheet = Image.new('RGB', (width, height), '#171c24')
    draw = ImageDraw.Draw(sheet)
    font = ImageFont.load_default(size=23)
    x = margin
    for label, color, panel in panels:
        draw.text((x, margin), label, font=font, fill=color)
        sheet.paste(panel, (x, margin + heading))
        x += panel.width + gap
    return sheet


def prepare_contact_preview(image_path, output_path, *, metadata=None, camera_session=None,
                            intrinsics=None, entry_review=None, object_pose=None, positions=None):
    """Write an advisory display derived solely from the specified capture."""
    image_path, output_path = Path(image_path), Path(output_path)
    if output_path.resolve() == image_path.resolve():
        raise ValueError('Review output must differ from the native photo.')
    if metadata is not None and output_path.resolve() == Path(metadata).resolve():
        raise ValueError('Review output must differ from capture metadata.')
    reason = 'Missing calibrated projection inputs.'
    with Image.open(image_path) as source:
        windows = {}
        if all(value is not None for value in (metadata, camera_session, intrinsics, entry_review, object_pose, positions)):
            try:
                windows = _projected_windows(source.size, image_path.name, metadata, camera_session, intrinsics,
                                             entry_review, object_pose, positions)
            except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
                reason = str(error)
        if windows:
            picture = _contact_sheet(source, windows)
        else:
            source.thumbnail(MAX_SIZE)
            picture = source.convert('RGB')
    with NamedTemporaryFile(dir=output_path.parent, prefix='.entry-preview-', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            picture.save(stream, format='JPEG', quality=91)
            stream.close()
            temporary.replace(output_path)
        finally:
            temporary.unlink(missing_ok=True)
    if windows:
        return dict(mode='contact_crops', size=picture.size, windows=windows)
    return dict(mode='overview', size=picture.size, reason=reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('image', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    for name in ('metadata', 'camera-session', 'intrinsics', 'entry-review', 'object-pose', 'positions'):
        parser.add_argument('--' + name, type=Path)
    args = vars(parser.parse_args())
    print(json.dumps(prepare_contact_preview(args.pop('image'), args.pop('output'), **args)))


if __name__ == '__main__':
    main()
