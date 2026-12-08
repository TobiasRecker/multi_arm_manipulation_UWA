"""Unified orchestration for local or titanpc 3D reconstruction."""
import json
from pathlib import Path

from bundle import build_bundle_from_digitization_job, build_bundle_from_scan_session
from reconstruct_worker import reconstruct_bundle
from submit_titanpc import run_remote_reconstruction


WORKSPACE = Path(__file__).resolve().parents[3]


def _register_outputs(output_dir, report, *, session_dir=None, url_builder=None, generation='local'):
    artifacts = {}
    files = []
    model_url = None
    preview_url = None

    candidates = [
        ('model.glb', '3D model (GLB)'),
        ('model.obj', '3D mesh (OBJ)'),
        ('model.mtl', 'Material (MTL)'),
        ('model.stl', 'Collision/print mesh (STL)'),
        ('model.step', 'CAD model (STEP)'),
        ('accuracy_report.json', 'Accuracy & scale report'),
        ('preview.png', '3D render preview'),
    ]
    for rel, label in candidates:
        p = output_dir / rel
        if not p.is_file():
            continue
        if session_dir is not None and url_builder is not None:
            key = f'reconstructions/{generation}/{rel}'
            artifacts[key] = p.relative_to(session_dir).as_posix()
            url = url_builder(key)
            files.append(dict(label=label, url=url))
            if rel == 'model.glb':
                model_url = url
            elif rel == 'preview.png':
                preview_url = url

    tex_dir = output_dir / 'textures'
    if tex_dir.is_dir() and session_dir is not None and url_builder is not None:
        for tex in sorted(tex_dir.glob('*.jpg')):
            key = f'reconstructions/{generation}/textures/{tex.name}'
            artifacts[key] = tex.relative_to(session_dir).as_posix()

    export = report.get('export', {})
    model = dict(
        shape='box' if report['mode'] == 'auto_cuboid' else 'mesh',
        dimensions_mm=report['dimensions_mm'],
        dimension_source=f"{report['geometry_backend']} ({report['accuracy_tier']})",
        textured_faces=export.get('textured_faces', []),
        missing_texture_faces=export.get('missing_texture_faces', []),
        watertight=report.get('watertight', False),
        status='draft',
        geometry_validated=bool(report.get('scale_rmse_mm') is not None and report['scale_rmse_mm'] <= 5.0),
        url=model_url,
    )
    summary = dict(
        status=report['status'],
        mode=report['mode'],
        backend=report['geometry_backend'],
        mask_backend=report['mask_backend'],
        dimensions_mm=report['dimensions_mm'],
        scale_rmse_mm=report.get('scale_rmse_mm'),
        reproj_rmse_px=report.get('reproj_rmse_px'),
        watertight=report.get('watertight'),
        accuracy_tier=report['accuracy_tier'],
        duration_s=report.get('duration_s'),
        preview_url=preview_url,
        model_url=model_url,
        output_dir=str(output_dir),
    )
    return dict(
        summary=summary,
        artifacts=artifacts,
        asset_updates=dict(model=model, files=files, preview=preview_url),
        report=report,
    )


def run_scan_session_reconstruction(session_dir, session_data, output_dir, *, mode='auto_cuboid',
                                    backend='titanpc', two_pose=False, workspace=WORKSPACE,
                                    url_builder=None, generation='r1'):
    session_dir = Path(session_dir).resolve()
    output_dir = Path(output_dir).resolve()
    bundle_dir = output_dir / 'bundle'
    build_bundle_from_scan_session(session_dir, session_data, bundle_dir, workspace=workspace)
    if backend == 'titanpc':
        report = run_remote_reconstruction(bundle_dir, output_dir, mode=mode, two_pose=two_pose)
    else:
        report = reconstruct_bundle(bundle_dir, output_dir, mode=mode, two_pose=two_pose, device='cpu')
    return _register_outputs(output_dir, report, session_dir=session_dir,
                             url_builder=url_builder, generation=generation)


def run_digitization_job_reconstruction(job_dir, output_dir, *, mode='dense_mesh',
                                        backend='titanpc', two_pose=False, workspace=WORKSPACE):
    job_dir = Path(job_dir).resolve()
    output_dir = Path(output_dir).resolve()
    bundle_dir = output_dir / 'bundle'
    build_bundle_from_digitization_job(job_dir, bundle_dir, workspace=workspace)
    if backend == 'titanpc':
        report = run_remote_reconstruction(bundle_dir, output_dir, mode=mode, two_pose=two_pose)
    else:
        report = reconstruct_bundle(bundle_dir, output_dir, mode=mode, two_pose=two_pose, device='cpu')
    return _register_outputs(output_dir, report)
