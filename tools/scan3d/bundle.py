"""Build self-contained metric scan bundles from Object Scan sessions or digitization jobs."""
import hashlib
import json
from pathlib import Path
import shutil

import cv2
import numpy as np
import yaml


REPO = Path(__file__).resolve().parents[2]
WORKSPACE = REPO.parents[1]


def sha256(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def load_board_config(workspace=WORKSPACE):
    path = Path(workspace) / 'src/multi_arm_manipulation_UWA/uwa_cell_description/config/hardware_charuco_pro_v1.yaml'
    return yaml.safe_load(path.read_text(encoding='utf-8'))['charuco']


def load_native_optics(workspace=WORKSPACE):
    ws = Path(workspace)
    reg_path = ws / 'src/multi_arm_manipulation_UWA/config/digitization/native_optics.json'
    reg = json.loads(reg_path.read_text(encoding='utf-8'))
    optics = {}
    for arm, item in reg.get('robots', {}).items():
        data = json.loads((ws / item['file']).read_text(encoding='utf-8'))
        optics[f'wrist_{arm}'] = dict(
            K=data['camera_matrix'], D=data['distortion'], image_size=data['image_size'],
            focus=data.get('focus'), metric_eligible=bool(item.get('metric_default', True)),
        )
    oak_cand = ws / 'setup/calibration/oak_capture_proposal_20261118/calibration_candidate_v1/oak_focus107_intrinsics_candidate.json'
    if oak_cand.is_file():
        data = json.loads(oak_cand.read_text(encoding='utf-8'))
        optics['oak4'] = dict(K=data['K'], D=data['D'], image_size=data['image_size'], focus=107, metric_eligible=True)
    else:
        from uwa_cell_description.configuration import load_layout
        factory = load_layout()['calibration']['overview_camera']['factory']
        optics['oak4'] = dict(K=factory['camera_matrix_8000x6000'], D=factory['distortion'],
                              image_size=[8000, 6000], focus=107, metric_eligible=True)
    return optics


def _scale_K(K, from_size, to_size):
    sx = to_size[0] / float(from_size[0])
    sy = to_size[1] / float(from_size[1])
    scaled = np.array(K, dtype=float)
    scaled[0, 0] *= sx
    scaled[0, 2] *= sx
    scaled[1, 1] *= sy
    scaled[1, 2] *= sy
    return scaled.tolist()


def _board_tables_from_config(board_config):
    if 'boards' in board_config:
        count = board_config['squares_x'] * board_config['squares_y'] // 2
        tables = {}
        for table in ('right', 'left'):
            if table not in board_config['boards']:
                continue
            first = board_config['boards'][table]['marker_start']
            tables[table] = dict(
                dictionary=board_config['dictionary'],
                squares_x=board_config['squares_x'],
                squares_y=board_config['squares_y'],
                square_length=board_config['square_length'],
                marker_length=board_config['marker_length'],
                legacy_pattern=bool(board_config.get('legacy_pattern', False)),
                marker_ids=list(range(first, first + count)),
            )
        return tables
    tables = {}
    configs = [board_config] + list(board_config.get('alternate_boards', []))
    for cfg in configs:
        bid = cfg.get('board_id', '')
        table = 'left' if 'left' in bid else 'right'
        tables[table] = dict(
            dictionary=cfg['dictionary'],
            squares_x=cfg['squares_x'],
            squares_y=cfg['squares_y'],
            square_length=cfg['square_length'],
            marker_length=cfg['marker_length'],
            legacy_pattern=bool(cfg.get('legacy_pattern', False)),
            marker_ids=list(cfg['marker_ids']),
        )
    return tables


def detect_board_pose(image_path, K, D, board_config):
    """Detect left/right PRO or legacy ChArUco boards and return per-table T_camera_board & RMS."""
    image = cv2.imread(str(image_path))
    if image is None:
        return {}
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    poses = {}
    K_arr = np.asarray(K, dtype=float)
    D_arr = np.asarray(D, dtype=float)
    for table, cfg in _board_tables_from_config(board_config).items():
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['dictionary']))
        ids_list = np.asarray(cfg['marker_ids'], dtype=np.int32)
        board = cv2.aruco.CharucoBoard(
            (cfg['squares_x'], cfg['squares_y']),
            cfg['square_length'], cfg['marker_length'], dictionary, ids_list,
        )
        board.setLegacyPattern(cfg['legacy_pattern'])
        detector = cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), params)
        corners, ids, _, _ = detector.detectBoard(image)
        if ids is None or len(ids) < 12 or board.checkCharucoCornersCollinear(ids):
            continue
        obj_pts, img_pts = board.matchImagePoints(corners, ids)
        obj_pts = obj_pts.reshape(-1, 3).astype(np.float64)
        img_pts = img_pts.reshape(-1, 2).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K_arr, D_arr, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K_arr, D_arr)
        rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img_pts) ** 2, axis=1))))
        if rms > 8.0:
            continue
        T = np.eye(4, dtype=float)
        T[:3, :3] = cv2.Rodrigues(rvec)[0]
        T[:3, 3] = tvec.ravel()
        poses[table] = dict(
            T_camera_board=T.tolist(), rms_px=rms, corners=int(len(ids)),
            board_pixels=img_pts.tolist(),
        )
    return poses


def _anchor_poses_to_right(views_with_boards):
    """Anchor board observations to the primary observed table, bridging dual-table views."""
    n_right = sum(1 for item in views_with_boards if 'right' in item.get('_boards', {}))
    n_left = sum(1 for item in views_with_boards if 'left' in item.get('_boards', {}))
    primary = 'right' if n_right >= n_left else 'left'
    secondary = 'left' if primary == 'right' else 'right'

    bridges = []
    for item in views_with_boards:
        boards = item.get('_boards', {})
        if primary in boards and secondary in boards:
            score = boards[primary]['rms_px'] + boards[secondary]['rms_px']
            T_prim = np.array(boards[primary]['T_camera_board'], dtype=float)
            T_sec = np.array(boards[secondary]['T_camera_board'], dtype=float)
            bridges.append((score, np.linalg.inv(T_sec) @ T_prim))
    bridge = min(bridges, key=lambda b: b[0])[1] if bridges else None

    for item in views_with_boards:
        boards = item.pop('_boards', {})
        bp = []
        for b in boards.values():
            bp.extend(b.get('board_pixels', []))
        if bp:
            item['board_pixels'] = bp[:24]
        if primary in boards:
            T_cb = np.array(boards[primary]['T_camera_board'], dtype=float)
            item['T_camera_board'] = T_cb.tolist()
            item['T_board_camera'] = np.linalg.inv(T_cb).tolist()
            item['board_rms_px'] = boards[primary]['rms_px']
            item['board_source'] = primary
        elif secondary in boards and bridge is not None:
            T_cb = np.array(boards[secondary]['T_camera_board'], dtype=float) @ bridge
            item['T_camera_board'] = T_cb.tolist()
            item['T_board_camera'] = np.linalg.inv(T_cb).tolist()
            item['board_rms_px'] = boards[secondary]['rms_px']
            item['board_source'] = f'{secondary}_bridged_to_{primary}'


def _camera_intrinsics_for_scan_photo(camera, photo, img_path, meta_path, optics, im_size):
    w, h = im_size
    if meta_path and Path(meta_path).is_file():
        meta = json.loads(Path(meta_path).read_text(encoding='utf-8'))
    else:
        meta = {}
    if camera == 'oak4':
        if (w, h) == (1280, 960) and 'projection' in meta:
            return meta['projection']['K'], meta['projection'].get('D', [0.0] * 5)
        opt = optics['oak4']
        K = opt['K'] if [w, h] == opt['image_size'] else _scale_K(opt['K'], opt['image_size'], [w, h])
        return K, opt['D']
    if camera == 'oak_pro':
        proj = meta.get('projection') or meta.get('camera_metadata', {}).get('projection') or {}
        if 'K' in proj:
            K = proj['K']
            D = proj.get('D', [0.0] * 5)
            return K, D
        f = w * 0.76
        return [[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]], [0.0] * 5
    if camera in optics:
        opt = optics[camera]
        K = opt['K'] if [w, h] == opt['image_size'] else _scale_K(opt['K'], opt['image_size'], [w, h])
        return K, opt['D']
    f = float(max(w, h))
    return [[f, 0.0, w / 2.0], [0.0, f, h / 2.0], [0.0, 0.0, 1.0]], [0.0] * 5


LEGACY_BOARD_CONFIG = {
    'dictionary': 'DICT_4X4_100',
    'squares_x': 7,
    'squares_y': 5,
    'square_length': 0.04,
    'marker_length': 0.028,
    'board_id': 'right_table_board',
    'marker_ids': list(range(50, 67)),
    'alternate_boards': [{
        'dictionary': 'DICT_4X4_100',
        'squares_x': 7,
        'squares_y': 5,
        'square_length': 0.04,
        'marker_length': 0.028,
        'board_id': 'left_table_board',
        'marker_ids': list(range(0, 17)),
    }],
}


def build_bundle_from_scan_session(session_dir, session_data, output_dir, *, workspace=WORKSPACE, detect_boards=True):
    """Package an Object Scan session into a self-contained bundle for reconstruction."""
    session_dir = Path(session_dir).resolve()
    output_dir = Path(output_dir).resolve()
    images_dir = output_dir / 'images'
    images_dir.mkdir(parents=True, exist_ok=True)

    optics = load_native_optics(workspace)
    board_config = load_board_config(workspace) if detect_boards else None
    obs_by_cam = {}
    analysis = session_data.get('analysis') or {}
    for obs in analysis.get('observations', []):
        if obs.get('status') == 'found' and obs.get('box_2d'):
            obs_by_cam[obs['camera']] = obs['box_2d']

    views = []
    idx = 0
    for group in session_data.get('captures', []):
        pose_group = group.get('pose_group', 'pose_a')
        for photo in group.get('files', []):
            if 'image_path' not in photo:
                continue
            src = (session_dir / photo['image_path']).resolve()
            if not src.is_file():
                continue
            idx += 1
            cam = photo['camera']
            view_id = f'v{idx:03d}_{cam}'
            dst = images_dir / f'{view_id}{src.suffix.lower() or ".jpg"}'
            shutil.copy2(src, dst)
            im = cv2.imread(str(dst))
            if im is None:
                continue
            h, w = im.shape[:2]
            meta_rel = photo.get('metadata_path')
            meta_path = (session_dir / meta_rel).resolve() if meta_rel else None
            K, D = _camera_intrinsics_for_scan_photo(cam, photo, dst, meta_path, optics, (w, h))
            item = dict(
                view_id=view_id,
                camera=cam,
                pose_group=pose_group,
                image=f'images/{dst.name}',
                image_sha256=photo.get('image_sha256') or sha256(dst),
                width=w,
                height=h,
                K=K,
                D=D,
                display_rotation_deg=photo.get('display_rotation_deg', 0),
                box_2d=obs_by_cam.get(cam),
                _boards={},
            )
            if photo.get('rgbd_path'):
                rgbd_src = session_dir / photo['rgbd_path']
                meta_file = rgbd_src / 'metadata.json'
                if meta_file.is_file():
                    meta_json = json.loads(meta_file.read_text(encoding='utf-8'))
                    depth_rel = (meta_json.get('hq') or {}).get('depth_path')
                    if depth_rel and (rgbd_src / depth_rel).is_file():
                        depth_dst = images_dir / f'{view_id}_depth.png'
                        shutil.copy2(rgbd_src / depth_rel, depth_dst)
                        item['depth_mm'] = f'images/{depth_dst.name}'
            if board_config is not None:
                boards = detect_board_pose(dst, K, D, board_config)
                if not boards:
                    boards = detect_board_pose(dst, K, D, LEGACY_BOARD_CONFIG)
                item['_boards'] = boards
            views.append(item)

    for pg in ('pose_a', 'pose_b'):
        _anchor_poses_to_right([v for v in views if v['pose_group'] == pg])

    bundle = dict(
        schema=1,
        source_type='object_scan_session',
        object_id=session_data.get('id', 'object'),
        name=session_data.get('name', 'Scanned object'),
        description=session_data.get('description', ''),
        shape=session_data.get('shape', 'other'),
        dimensions_mm_hint=session_data.get('dimensions_mm'),
        views=views,
    )
    (output_dir / 'scan_bundle.json').write_text(json.dumps(bundle, indent=2) + '\n', encoding='utf-8')
    return bundle


def build_bundle_from_digitization_job(job_dir, output_dir, *, workspace=WORKSPACE):
    """Package a digitization_job directory into a self-contained scan_bundle.json."""
    job_dir = Path(job_dir).resolve()
    output_dir = Path(output_dir).resolve()
    images_dir = output_dir / 'images'
    images_dir.mkdir(parents=True, exist_ok=True)

    job = json.loads((job_dir / 'job.json').read_text(encoding='utf-8'))
    dataset = json.loads((job_dir / 'dataset.json').read_text(encoding='utf-8'))
    cam_models_path = job_dir / 'prepared/camera_models.json'
    prepared = json.loads(cam_models_path.read_text(encoding='utf-8')) if cam_models_path.is_file() else {}
    optics = load_native_optics(workspace)
    board_config = load_board_config(workspace) if not prepared else None

    views = []
    for row in dataset.get('rounds', []):
        rnum = row['round']
        for entry in row.get('images', []):
            cam = entry['camera']
            key = f'r{rnum}_{cam}'
            src = Path(entry['image'])
            if not src.is_file():
                continue
            dst = images_dir / f'{key}{src.suffix.lower() or ".jpg"}'
            shutil.copy2(src, dst)
            im = cv2.imread(str(dst))
            if im is None:
                continue
            h, w = im.shape[:2]
            if key in prepared:
                model = prepared[key]
                K, D = model['K'], model['D']
                T_cb = np.array(model['T_camera_board'], dtype=float)
                item = dict(
                    view_id=key,
                    camera=cam if cam == 'oak4' else (cam if cam == 'oak_usb' else f'wrist_{cam}'),
                    pose_group='pose_a',
                    image=f'images/{dst.name}',
                    image_sha256=entry['sha256'],
                    width=w,
                    height=h,
                    K=K,
                    D=D,
                    metric_eligible=bool(model.get('metric_eligible', True)),
                    T_camera_board=T_cb.tolist(),
                    T_board_camera=np.linalg.inv(T_cb).tolist(),
                    board_rms_px=model.get('board_rms_px'),
                    board_source=model.get('pose_source'),
                )
            else:
                norm_cam = cam if cam in ('oak4', 'oak_usb') else f'wrist_{cam}'
                opt_key = 'oak4' if cam == 'oak4' else norm_cam
                opt = optics.get(opt_key, {})
                K = opt.get('K', [[float(w), 0.0, w / 2.0], [0.0, float(w), h / 2.0], [0.0, 0.0, 1.0]])
                D = opt.get('D', [0.0] * 5)
                item = dict(
                    view_id=key, camera=norm_cam, pose_group='pose_a',
                    image=f'images/{dst.name}', image_sha256=entry['sha256'],
                    width=w, height=h, K=K, D=D, _boards=detect_board_pose(dst, K, D, board_config),
                )
            views.append(item)

    if not prepared:
        _anchor_poses_to_right(views)

    spec = job['spec']
    bundle = dict(
        schema=1,
        source_type='digitization_job',
        object_id=spec['object_id'],
        name=spec['object_id'],
        description=f"Digitization job {spec['object_id']} ({spec['family']})",
        shape='box' if spec['family'] in ('box_shell', 'plate_l') else 'other',
        dimensions_mm_hint=[round(v * 1000.0, 2) for v in spec['user_rough_dimensions_m']],
        views=views,
    )
    (output_dir / 'scan_bundle.json').write_text(json.dumps(bundle, indent=2) + '\n', encoding='utf-8')
    return bundle


def _remap_path(path_str, path_remaps):
    p = Path(path_str)
    if p.is_file():
        return p
    for old_prefix, new_prefix in (path_remaps or {}).items():
        if str(path_str).startswith(old_prefix):
            cand = Path(new_prefix) / str(path_str)[len(old_prefix):].lstrip('/')
            if cand.is_file():
                return cand
    return p


def build_bundle_from_scan_dataset(dataset_json, output_dir, *, path_remaps=None,
                                   dedupe_static_oak=True, workspace=WORKSPACE,
                                   object_id='scanned_object', shape='other',
                                   dimensions_mm_hint=None):
    """Package a multi-round scan_dataset.json (including legacy 40 mm boards) into scan_bundle.json."""
    dataset_json = Path(dataset_json).resolve()
    output_dir = Path(output_dir).resolve()
    images_dir = output_dir / 'images'
    images_dir.mkdir(parents=True, exist_ok=True)
    data = json.loads(dataset_json.read_text(encoding='utf-8'))
    optics = load_native_optics(workspace)
    default_board = load_board_config(workspace)

    views = []
    seen_oak = False
    for row in data.get('rounds', []):
        rnum = row['round']
        manifest_path = _remap_path(row['manifest'], path_remaps)
        manifest = json.loads(manifest_path.read_text(encoding='utf-8')) if manifest_path.is_file() else {}
        board_cfg = manifest.get('board') or default_board
        for entry in row.get('images', []):
            cam = entry['camera']
            if dedupe_static_oak and cam == 'oak4' and seen_oak:
                continue
            if cam == 'oak4':
                seen_oak = True
            src = _remap_path(entry['image'], path_remaps)
            if not src.is_file():
                continue
            key = f'r{rnum}_{cam}'
            dst = images_dir / f'{key}{src.suffix.lower() or ".jpg"}'
            shutil.copy2(src, dst)
            im = cv2.imread(str(dst))
            if im is None:
                continue
            h, w = im.shape[:2]
            norm_cam = cam if cam in ('oak4', 'oak_usb') else f'wrist_{cam}'
            opt_key = 'oak4' if cam == 'oak4' else norm_cam
            opt = optics.get(opt_key, {})
            if cam == 'oak4':
                from uwa_cell_description.configuration import load_layout
                factory = load_layout()['calibration']['overview_camera']['factory']
                K, D = factory['camera_matrix_8000x6000'], factory['distortion']
            else:
                K = opt.get('K', [[float(w), 0.0, w / 2.0], [0.0, float(w), h / 2.0], [0.0, 0.0, 1.0]])
                D = opt.get('D', [0.0] * 5)
            views.append(dict(
                view_id=key,
                camera=norm_cam,
                pose_group='pose_a',
                image=f'images/{dst.name}',
                image_sha256=entry.get('sha256') or sha256(dst),
                width=w,
                height=h,
                K=K,
                D=D,
                metric_eligible=bool(opt.get('metric_eligible', True)),
                _boards=detect_board_pose(dst, K, D, board_cfg),
            ))

    _anchor_poses_to_right(views)
    bundle = dict(
        schema=1,
        source_type='scan_dataset',
        object_id=object_id,
        name=object_id,
        description=f'Scan dataset {dataset_json.name}',
        shape=shape,
        dimensions_mm_hint=dimensions_mm_hint,
        views=views,
    )
    (output_dir / 'scan_bundle.json').write_text(json.dumps(bundle, indent=2) + '\n', encoding='utf-8')
    return bundle
