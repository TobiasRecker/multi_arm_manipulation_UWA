#!/usr/bin/env python3
"""Current photo -> supported carton pose in the fixed right-board reference.

Offline image registration only. Keeps adopted base bindings and global camera
profiles unchanged. Records the support prior and every accepted/rejected fit.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import argparse,hashlib,json,sys
from pathlib import Path
import cv2,numpy as np,yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from carton_camera_session import validate_session
import hardware_board_reference as board_reference
from hardware_board_reference import board_config, require_current_bindings
REPO=Path(__file__).resolve().parents[1];sys.path.insert(0,str(REPO/'uwa_cell_tasks'))
from uwa_cell_tracking.core import TexturePose,estimate,PoseResult
from uwa_cell_gazebo.charuco import make_board
from uwa_cell_gazebo.charuco_views import Chain
from uwa_cell_tasks.hardware_registration import per_arm_camera_binding,validate_per_arm_binding
cv2.setNumThreads(2)


def validate_visible_board_projection(obj, uv, Tcb, K, D):
    """Validate an existing camera reference; never fit new extrinsics here."""
    obj=np.asarray(obj,float);uv=np.asarray(uv,float)
    if len(obj)<16 or len(obj)%4 or np.min(np.ptp(obj[:,:2],axis=0))<.04:
        raise ValueError('Reference check needs four spatially distributed visible markers')
    projected=cv2.projectPoints(obj,cv2.Rodrigues(Tcb[:3,:3])[0],Tcb[:3,3],K,D)[0].reshape(-1,2)
    error=np.linalg.norm(projected-uv,axis=1);rms=float(np.sqrt(np.mean(error**2)));maximum=float(error.max())
    if not np.isfinite(error).all() or rms>=2. or maximum>=4.:
        raise ValueError(f'Previous camera reference disagrees with visible board: RMS{rms:.3f}px/max{maximum:.3f}px')
    return dict(reference_projection_rms_px=rms,max_reference_projection_px=maximum,
                board_span_m=np.ptp(obj,axis=0).tolist())


def planar_texture_candidates(tracker,image,K,D,stretches, *, pixel_map=None, reprojection_scale=None):
    """Affine feature views; every pose is checked in the original pixels."""
    scale=min(1.,tracker.width/image.shape[1]);results=[]
    for stretch in stretches:
        small=cv2.resize(image,None,fx=scale,fy=scale*stretch,interpolation=cv2.INTER_LINEAR)
        gray=cv2.cvtColor(small,cv2.COLOR_BGR2GRAY) if small.ndim==3 else small
        keypoints,descriptors=tracker.detector.detectAndCompute(gray,None)
        if descriptors is None:continue
        for surface in np.unique(tracker.surfaces):
            mask=tracker.surfaces==surface;model=tracker.points[mask];chosen={}
            for pair in tracker.matcher.knnMatch(descriptors,tracker.descriptors[mask],k=2):
                if len(pair)!=2:continue
                match,second=pair
                if match.distance>=.73*second.distance:continue
                if match.trainIdx not in chosen or match.distance<chosen[match.trainIdx].distance:chosen[match.trainIdx]=match
            matches=list(chosen.values())
            if len(matches)<24:continue
            points=np.asarray([model[m.trainIdx]for m in matches]);pixels=np.asarray([keypoints[m.queryIdx].pt for m in matches])/np.array([scale,scale*stretch])
            if pixel_map is not None:
                pixels = cv2.perspectiveTransform(pixels[None], pixel_map)[0]
            result=estimate(points,pixels,K,D,threshold=4./(reprojection_scale or scale))
            results.append((result,dict(surface=int(surface),vertical_feature_stretch=stretch,feature_interpolation="linear")))
    return results or [(PoseResult('LOST',reason='No planar texture correspondences'),{})]


def rectified_front_candidates(tracker, image, K, D, quad, dimensions, roi):
    """Rectify an approximate image quadrilateral and fit native image points."""
    corners = np.asarray(quad, dtype=np.float32).reshape(4, 2)
    height, width = image.shape[:2]
    if (not np.isfinite(corners).all() or not cv2.isContourConvex(corners)
            or cv2.contourArea(corners, oriented=True) < 1000
            or not ((0 <= corners) & (corners < [width, height])).all()):
        raise ValueError('The suggested front wall must be a clockwise quadrilateral in the native image')
    size = tracker.width, round(tracker.width * dimensions[2] / dimensions[0])
    w, h = size
    target = np.float32([[.05*w, .06*h], [.95*w, .06*h], [.95*w, .94*h], [.05*w, .94*h]])
    to_rectified = cv2.getPerspectiveTransform(corners, target)
    face = cv2.warpPerspective(image, to_rectified, size, flags=cv2.INTER_LINEAR)
    x0, y0, x1, _ = roi
    to_roi = np.array([[1, 0, -x0], [0, 1, -y0], [0, 0, 1]]) @ np.linalg.inv(to_rectified)
    camera = K.copy()
    camera[0, 2] -= x0
    camera[1, 2] -= y0
    scale = min(1., tracker.width / (x1 - x0))
    gray = cv2.cvtColor(face, cv2.COLOR_BGR2GRAY)
    variants = [('original', gray), ('clahe', cv2.createCLAHE(clipLimit=2., tileGridSize=(12, 6)).apply(gray))]
    for name, pixels in variants:
        results = planar_texture_candidates(tracker, pixels, camera, D, (1., 1.2, 1.4),
                                            pixel_map=to_roi, reprojection_scale=scale)
        for result, method in results:
            yield result, dict(method, method='rectified_front_wall', preprocessing=name)


def carton_overlay(image, camera_pose, K, D, dimensions, *, viewport=None):
    """Draw the fitted carton and return a reduced diagnostic image."""
    if viewport is None:
        viewport = (0, 0, image.shape[1], image.shape[0])
    x0, y0, x1, y1 = viewport
    preview = image[y0:y1, x0:x1].copy()
    if camera_pose is not None:
        length, width, height = dimensions
        points = np.array([[x, y, z] for z in (0, height) for y in (0, width) for x in (0, length)])
        pixels = cv2.projectPoints(points, cv2.Rodrigues(camera_pose[:3, :3])[0],
                                   camera_pose[:3, 3], K, D)[0].reshape(-1, 2)
        for start, end in [(0,1),(0,2),(1,3),(2,3),(4,5),(4,6),(5,7),(6,7),(0,4),(1,5),(2,6),(3,7)]:
            corners = np.rint(pixels[[start, end]] - [x0, y0]).astype(int)
            cv2.line(preview, tuple(corners[0]), tuple(corners[1]), (255, 255, 0), 10)
    scale = min(1120 / preview.shape[1], 1000 / preview.shape[0])
    return cv2.resize(preview, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)


def load_photo_reference(path,shape,focus,intrinsics):
    manifest=json.loads(path.read_text())
    for file,sha in manifest['files'].items():
        if hashlib.sha256(Path(file).read_bytes()).hexdigest()!=sha:raise ValueError('Photo reference input changed: '+file)
    meta=json.loads(Path(manifest['metadata']).read_text());proof=json.loads(Path(manifest['registration']).read_text())
    if (not proof.get('success') or meta['standard']['lens_position']!=focus or
        hashlib.sha256(intrinsics.read_bytes()).hexdigest()!=manifest['intrinsics_sha256']):
        raise ValueError('Photo reference requires successful same-optics registration')
    old=cv2.imread(manifest['image']);data=np.load(manifest['observations'],allow_pickle=False)
    if old is None or old.shape!=shape or len(data['points'])<24:raise ValueError('Photo reference image/points incomplete')
    points,pixels=np.asarray(data['points']),np.asarray(data['pixels'])
    calibration=json.loads(intrinsics.read_text());calibration=calibration.get('intrinsics',calibration)
    source_pose=json.loads(Path(manifest['object_pose']).read_text());T=np.asarray(source_pose['T_camera_object'])
    projected=cv2.projectPoints(points,cv2.Rodrigues(T[:3,:3])[0],T[:3,3],np.asarray(calibration['K']),np.asarray(calibration['D']))[0].reshape(-1,2)
    error=float(np.sqrt(np.mean(np.sum((projected-pixels)**2,axis=1))))
    threshold=4./min(1.,manifest['width']/(manifest['roi'][2]-manifest['roi'][0]))
    if not np.isfinite(error) or error>threshold:raise ValueError('Historical image points disagree with the successful registered model')
    return manifest,old,points,pixels


def track_photo_points(old,image,points,pixels,roi,width,K,D,window):
    x0,y0,x1,y1=roi;origin=np.array([x0,y0]);scale=min(1.,width/(x1-x0))
    frames=[cv2.cvtColor(cv2.resize(im[y0:y1,x0:x1],None,fx=scale,fy=scale),cv2.COLOR_BGR2GRAY)for im in (old,image)]
    previous=((pixels-origin)*scale).astype(np.float32).reshape(-1,1,2)
    kw=dict(winSize=(window,window),maxLevel=3,criteria=(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,30,.01))
    current,good,_=cv2.calcOpticalFlowPyrLK(frames[0],frames[1],previous,None,**kw)
    back,reverse,_=cv2.calcOpticalFlowPyrLK(frames[1],frames[0],current,None,**kw)
    fb=np.linalg.norm(back.reshape(-1,2)-previous.reshape(-1,2),axis=1)
    keep=(good.ravel()!=0)&(reverse.ravel()!=0)&np.isfinite(fb)&(fb<.8)
    p=current.reshape(-1,2)/scale+origin
    keep&=(p[:,0]>=x0)&(p[:,0]<x1)&(p[:,1]>=y0)&(p[:,1]<y1)
    result=estimate(points[keep],p[keep],K,D,threshold=4./scale)
    if result.status=='VALID':result.pixels-=origin
    return result,dict(method='current_photo_pair',window=window,tracked=int(keep.sum()),
                       max_forward_backward_px=float(fb[keep].max())if keep.any()else None)


def right_board_observation(image):
    board = make_board(board_config(), 'right')
    known = {int(i): points for i, points in zip(board.getIds().ravel(), board.getObjPoints())}
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = cv2.aruco.ArucoDetector(board.getDictionary(), params).detectMarkers(image)
    obj, uv = [], []
    for pixels,mid in zip(corners,[]if ids is None else ids.ravel()):
        if int(mid)in known:obj.extend(known[int(mid)]);uv.extend(pixels.reshape(4,2))
    return np.asarray(obj, dtype=float), np.asarray(uv, dtype=float)


def register(a):
    require_current_bindings()
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=False);photo=json.loads(a.metadata.read_text());intr=json.loads(a.intrinsics.read_text());intr=intr.get('intrinsics',intr);K=np.array(intr['K']);D=np.array(intr['D']);image=cv2.imread(str(a.image));focus=photo['standard']['lens_position']
    if image is None:raise ValueError('Native image unavailable')
    if not photo.get('success') or photo.get('mode')!='standard' or focus!=intr['focus'] or list(image.shape[1::-1])!=intr['image_size']:raise ValueError('Native photo/calibration mode, focus or dimensions differ')
    description=a.description.read_text();Twb=Chain(description,'world','right_charuco').forward({});Twt=Chain(description,'world','right_table_top').forward({})
    board_mode='current_full_board_fit';reference_check={}
    session_path = getattr(a, 'camera_session', None)
    session = None
    base_cameras = None
    if session_path:
        session = validate_session(json.loads(session_path.read_text()), a.intrinsics, photo=photo)
        camera_board = np.asarray(session['T_camera_board'])
        base_cameras = board_reference.right_board_camera_by_arm(camera_board)
        Twc = Chain(description, 'world', 'right_front_base_link').forward({}) @ base_cameras['right_front']
        Twb = Twc @ camera_board
        board_mode = 'stored_charuco_session'
        board_corners, brms = None, None
        reference_check = {key: session[key] for key in ('valid_from', 'valid_until', 'held_out_rms_px')}
    else:
        obj, uv = right_board_observation(image)
        board_corners = len(obj)
    reference_path = getattr(a, 'camera_reference_pose', None)
    camera_sources = [session_path] if session else []
    if session:
        reference_source = 'Session ChArUco camera reference + adopted base bindings; current carton image fit'
    elif board_corners < 48:
        if reference_path is None:raise ValueError('Fixed right board has insufficient visible marker corners')
        reference=json.loads(reference_path.read_text());proof=json.loads((reference_path.parent/'registration.json').read_text())
        if (reference.get('focus')!=focus or not proof.get('success') or proof.get('board_corners',0)<48 or
            proof.get('board_camera_mode','current_full_board_fit')!='current_full_board_fit' or proof.get('board_rms_px',float('inf'))>=2.):
            raise ValueError('A complete successful same-focus board registration is required; reference chains are not accepted')
        validate_per_arm_binding(description,reference)
        Twc=Chain(description,'world','right_front_base_link').forward({})@np.asarray(reference['T_base_camera_by_arm']['right_front'])
        reference_check=validate_visible_board_projection(obj,uv,np.linalg.inv(Twc)@Twb,K,D)
        brms=reference_check['reference_projection_rms_px'];board_mode='reference_validated_against_visible_corners'
        reference_source = 'Previous complete board camera registration validated on current visible markers; current carton image fit'
        camera_sources = [reference_path, reference_path.with_name('registration.json')]
    else:
        ok,rv,tv=cv2.solvePnP(obj,uv,K,D);Tcb=np.eye(4);Tcb[:3,:3]=cv2.Rodrigues(rv)[0];Tcb[:3,3]=tv.ravel()
        res=cv2.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2)-uv;brms=float(np.sqrt(np.mean(np.sum(res**2,axis=1))))
        if not ok or brms>=2.:raise ValueError('Fixed right-board reprojection failed')
        Twc=Twb@np.linalg.inv(Tcb)
        reference_source = 'Current fixed right board + adopted base bindings'
    asset = REPO/'uwa_cell_description/assets/carton_avocado_v1/asset.json'
    dimensions = json.loads(asset.read_text())['dimensions_m']
    Tcw=np.linalg.inv(Twc);attempts=[];fits=[];photo_reference=None
    best_feedback = None
    front_quad = getattr(a, 'front_quad', None)
    viewport = getattr(a, 'feedback_viewport', None)
    if viewport:
        x0, y0, x1, y1 = viewport
        if not 0 <= x0 < x1 <= image.shape[1] or not 0 <= y0 < y1 <= image.shape[0]:
            raise ValueError('Feedback viewport outside native image')
    if front_quad and (getattr(a, 'verification_image', None) or getattr(a, 'photo_reference', None)):
        raise ValueError('Front wall refinement expects a single current photo')
    if getattr(a,'photo_reference',None):photo_reference=load_photo_reference(a.photo_reference,image.shape,focus,a.intrinsics)
    def accept_supported(r,method,roi,width):
        nonlocal best_feedback
        x0,y0,x1,y1=roi
        item=dict(roi=list(roi),width=width,status=r.status,inliers=r.inliers,rms_px=None if not np.isfinite(r.rms_px)else r.rms_px,reason=r.reason,**method);attempts.append(item)
        if r.status!='VALID':return
        raw=Twc@r.T_camera_object;initial=np.linalg.inv(Twt)@raw;v0=[initial[0,3],initial[1,3],np.arctan2(initial[1,0],initial[0,0])];points=r.points;pixels=r.pixels+[x0,y0]
        def world(v):
            T=np.eye(4);T[:3,:3]=Rotation.from_euler('z',v[2]).as_matrix();T[:3,3]=[v[0],v[1],0.];return Twt@T
        def fun(v):
            T=Tcw@world(v);return (cv2.projectPoints(points,cv2.Rodrigues(T[:3,:3])[0],T[:3,3],K,D)[0].reshape(-1,2)-pixels).ravel()
        fit=least_squares(fun,v0,loss='soft_l1',f_scale=3.,xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=200);rms=float(np.sqrt(np.mean(np.sum(fun(fit.x).reshape(-1,2)**2,axis=1))));threshold=4./min(1.,width/(x1-x0));item.update(support_fit_rms_px=rms,registration_threshold_px=threshold,support_fit_pass=rms<=threshold)
        if item['support_fit_pass']:fits.append(world(fit.x))
        if viewport and (best_feedback is None or rms/threshold < best_feedback[0]):
            best_feedback = rms/threshold, Tcw @ world(fit.x), len(attempts)-1

    def add_contrast_hypotheses(current, verification_path=None):
        # Enhance the printed face before resampling. Pixel coordinates and
        # reprojection, table support and pose agreement checks stay the same.
        x0, y0, x1, y1 = a.face_roi
        gray = cv2.cvtColor(current[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        k = K.copy()
        k[0, 2] -= x0
        k[1, 2] -= y0
        width = 1600
        tracker = TexturePose(a.reference, width=width)
        for grid in ((8, 8), (12, 6)):
            enhanced = cv2.createCLAHE(clipLimit=2., tileGridSize=grid).apply(gray)
            for result, method in planar_texture_candidates(tracker, enhanced, k, D, [1., 1.4, 1.5, 1.6]):
                method.update(preprocessing='clahe', clahe_clip_limit=2., clahe_tile_grid=list(grid))
                if verification_path is not None:
                    method['verification_image'] = str(verification_path)
                accept_supported(result, method, a.face_roi, width)

    verification_path = getattr(a, 'verification_image', None)
    contrast_fallback = photo_reference is None and getattr(a, 'planar_texture', False)
    for roi,width in [(a.roi,1600),(a.face_roi,1200),(a.face_roi,1600)]:
        x0,y0,x1,y1=roi
        if not 0<=x0<x1<=image.shape[1] or not 0<=y0<y1<=image.shape[0]:raise ValueError('Search ROI outside native image')
        k=K.copy();k[0,2]-=x0;k[1,2]-=y0;tracker=TexturePose(a.reference,width=width)
        candidates=[] if photo_reference is not None else (planar_texture_candidates(tracker,image[y0:y1,x0:x1],k,D,[1.,1.4,1.5,1.6])
                    if getattr(a,'planar_texture',False)else [(tracker.register(image[y0:y1,x0:x1],k,D),{})])
        if photo_reference is not None and roi==a.face_roi:
            manifest,old,points,pixels=photo_reference
            if list(roi)!=manifest['roi']:raise ValueError('Photo reference ROI differs')
            for window in (21,25,31):
                r,method=track_photo_points(old,image,points,pixels,roi,width,K,D,window)
                candidates.append((r,method))
        for r,method in candidates:accept_supported(r,method,roi,width)
    if contrast_fallback and len(fits) < (1 if verification_path else 2):
        add_contrast_hypotheses(image)
    if front_quad:
        tracker = TexturePose(a.reference, width=1600)
        for result, method in rectified_front_candidates(tracker, image, K, D, front_quad, dimensions, a.face_roi):
            accept_supported(result, method, a.face_roi, tracker.width)
    first_observation_fits=len(fits)
    if verification_path:
        verification=cv2.imread(str(a.verification_image));meta=json.loads(a.verification_metadata.read_text())
        if (verification is None or verification.shape!=image.shape or not meta.get('success') or meta.get('mode')!='standard' or meta['standard']['lens_position']!=focus):raise ValueError('Additional current observation optics differ')
        if session:
            validate_session(session, a.intrinsics, photo=meta)
        else:
            vo, vp = right_board_observation(verification)
            validate_visible_board_projection(vo,vp,Tcw@Twb,K,D)
        for roi,width in [(a.roi,1600),(a.face_roi,1200),(a.face_roi,1600)]:
            x0,y0,x1,y1=roi;k=K.copy();k[0,2]-=x0;k[1,2]-=y0
            if photo_reference is not None:
                if roi!=a.face_roi:continue
                manifest,old,points,pixels=photo_reference
                candidates=[track_photo_points(old,verification,points,pixels,roi,width,K,D,window)for window in (21,25,31)]
            else:
                tracker=TexturePose(a.reference,width=width)
                candidates=(planar_texture_candidates(tracker,verification[y0:y1,x0:x1],k,D,[1.,1.4,1.5,1.6])
                            if getattr(a,'planar_texture',False)else [(tracker.register(verification[y0:y1,x0:x1],k,D),{})])
            for r,method in candidates:
                method['verification_image']=str(a.verification_image)
                accept_supported(r,method,roi,width)
        if contrast_fallback and len(fits) == first_observation_fits:
            add_contrast_hypotheses(verification, verification_path)
    report=dict(success=False,device_commands=[],board_corners=board_corners,board_rms_px=brms,board_camera_mode=board_mode,camera_reference_pose=str(reference_path),camera_session=str(session_path),reference_check=reference_check,attempts=attempts,support_prior='Carton visibly upright/supported on fixed right table; bottom at table plane; x/y/yaw fitted to current image',absolute_accuracy_validated=False,manipulation_approved=False)
    if getattr(a,'verification_image',None) and not (first_observation_fits and len(fits)>first_observation_fits):report['error']='Each current observation requires its own valid supported image-pose hypothesis'
    elif len(fits)<2:report['error']='Fewer than two valid supported image-pose hypotheses'
    else:
        T=fits[0];spread=max(np.linalg.norm(t[:3,3]-T[:3,3])for t in fits);angular=max(np.rad2deg(Rotation.from_matrix(t[:3,:3]@T[:3,:3].T).magnitude())for t in fits);report.update(position_spread_m=float(spread),angle_spread_deg=float(angular))
        if spread>=.01 or angular>=2.:report['error']='Supported image hypotheses disagree'
        else:
            if base_cameras is None:
                base_cameras = {arm: np.linalg.inv(Chain(description, 'world', arm+'_base_link').forward({})) @ Twc
                                for arm in ('right_front', 'right_rear')}
            registration = dict(transforms={arm: dict(parent_frame=arm+'_base_link',
                child_frame='oak4_rgb_optical_frame', T_parent_child=matrix.tolist())
                for arm, matrix in base_cameras.items()})
            binding = per_arm_camera_binding(description, registration, Tcw @ T)
            validate_per_arm_binding(description, binding)
            sources = [a.image, a.metadata, a.intrinsics, a.description, a.reference, Path(__file__), *camera_sources]
            if session:
                sources.extend((Path(board_reference.__file__), board_reference.LAYOUT, board_reference.BASE_BINDINGS))
            if front_quad:
                sources.append(asset)
            if verification_path:
                sources.extend((verification_path, a.verification_metadata))
            if photo_reference is not None:
                sources.extend([a.photo_reference, *map(Path, photo_reference[0]['files'])])
            binding.update(source=reference_source, focus=focus, support_prior=report['support_prior'],
                           source_inputs={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
            (out/'object-pose.json').write_text(json.dumps(binding,indent=2)+'\n')
            report.update(success=True,T_world_object=T.tolist(),object_pose=str(out/'object-pose.json'))
            L,W,H=dimensions;points=np.array([[x,y,z]for z in (0,H)for y in (0,W)for x in (0,L)]);co=Tcw@T;px=cv2.projectPoints(points,cv2.Rodrigues(co[:3,:3])[0],co[:3,3],K,D)[0].reshape(-1,2)
            for i,j in [(0,1),(0,2),(1,3),(2,3),(4,5),(4,6),(5,7),(6,7),(0,4),(1,5),(2,6),(3,7)]:cv2.line(image,tuple(np.rint(px[i]).astype(int)),tuple(np.rint(px[j]).astype(int)),(0,255,255),9)
            cv2.rectangle(image,(0,0),(image.shape[1],250),(0,0,0),-1);cv2.putText(image,'CURRENT SUPPORTED CARTON / IMAGE REGISTRATION ONLY',(80,165),cv2.FONT_HERSHEY_SIMPLEX,3,(255,255,255),7);cv2.imwrite(str(out/'pose-preview.jpg'),cv2.resize(image,(1600,1200)));report['preview']=str(out/'pose-preview.jpg')
    if viewport and best_feedback is not None:
        _, candidate, index = best_feedback
        preview = out/'fit-feedback.jpg'
        cv2.imwrite(str(preview), carton_overlay(image, candidate, K, D, dimensions, viewport=viewport))
        report['fit_feedback'] = dict(preview=str(preview), attempt=index)
    (out/'registration.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2));return 0 if report['success']else 1


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ['image','metadata','intrinsics','description','output']:ap.add_argument('--'+name,type=Path,required=True)
    ap.add_argument('--verification-image',type=Path,help='Second current static OAK observation; same camera reference and unchanged pose agreement limits')
    ap.add_argument('--verification-metadata',type=Path)
    ap.add_argument('--photo-reference',type=Path,help='SHA-bound successful historical image observation; estimate a new pose from forward/backward-verified CURRENT pixels, never return its old pose')
    ap.add_argument('--planar-texture',action='store_true',help='Affine feature views with per-panel planar consensus; unchanged inlier, residual and hypothesis-agreement limits')
    ap.add_argument('--front-quad', nargs=8, type=float, help='Approximate clockwise front wall corners in native pixels')
    ap.add_argument('--feedback-viewport', nargs=4, type=int, help='Native image crop for rejected-fit overlays')
    camera = ap.add_mutually_exclusive_group()
    camera.add_argument('--camera-reference-pose',type=Path,help='Complete earlier camera registration validated against current visible markers')
    camera.add_argument('--camera-session',type=Path,help='Current 12-hour ChArUco camera reference; still fit the carton from current images')
    ap.add_argument('--reference',type=Path,default=REPO.parents[1]/'setup/tracking/models/carton_avocado_v1/reference.npz');ap.add_argument('--roi',nargs=4,type=int,default=[2700,2100,4900,3700]);ap.add_argument('--face-roi',nargs=4,type=int,default=[2850,2750,4700,3520]);raise SystemExit(register(ap.parse_args()))
