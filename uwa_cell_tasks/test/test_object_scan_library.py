"""Exercise scan revisions, partial captures and asset publication offline."""

from contextlib import ExitStack
import hashlib
from pathlib import Path
import sys
from threading import Event
import time

from PIL import Image
import pytest


REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools'))
from object_scan_library import BEAM_HANDLING, Scans, lease, read, write
import object_scan_perception as perception
from tactile_probing import contact_pair, validate_tactile_probing


class TestImages:
    tactile_probing = None

    def capture(self, cameras, output, *, workspace, rgbd):
        output.mkdir(parents=True)
        result = []
        for camera in cameras:
            if camera == 'oak_pro':
                result.append(dict(camera=camera, error='Test camera unavailable'))
                continue
            image = output / f'{camera}.jpg'
            Image.new('RGB', (160, 120), '#b27c4b').save(image)
            sha = hashlib.sha256(image.read_bytes()).hexdigest()
            result.append(dict(camera=camera, image=str(image), preview=str(image), image_sha256=sha,
                               preview_sha256=sha, width=160, height=120))
        return result

    def investigate(self, description, images, output, **kwargs):
        def review(prompt, photos, output, workspace):
            assert photos[0][1]['preview_sha256'] == photos[0][1]['image_sha256']
            result = dict(approach=kwargs['answer'] or 'Use the top view.', presentation_views=['Both ends'],
                          questions=['How heavy is the beam?'], observations=[
                            dict(camera=camera, status='found', box_2d=[100, 100, 900, 900], axis_2d=None,
                                 grasp_points=[], reason='Synthetic test image') for camera, _ in photos])
            if self.tactile_probing is not None:
                result['tactile_probing'] = self.tactile_probing
            return result

        return perception.investigate(description, images, output, **kwargs, reviewer=review)

    def assess(self, description, views, output, **kwargs):
        def review(prompt, photos, output, workspace):
            return dict(status='more_views', faces=[dict(face='top', status='covered',
                        views=[photos[0][0]], reason='Synthetic test image')], missing_views=['Bottom view'],
                        repositioning=['Turn the beam over'], summary='Scan a second face.')

        return perception.assess(description, views, output, **kwargs, reviewer=review)


def wait(scans, identifier):
    for _ in range(400):
        result = scans.get(identifier)
        if result['status'] in {'ready', 'error'}:
            return result
        time.sleep(.025)
    pytest.fail('Object scan job did not finish')


def new_scan(scans):
    return scans.create(dict(name='Timber test', description='Synthetic rectangular beam',
                             camera_ids=['oak4', 'oak_pro'], robot_count=2, shape='box',
                             dimensions_mm=[600, 38, 89]))['id']


def test_existing_scan_upgrades_its_overview_before_using_hq_details(tmp_path):
    class CaptureProfiles(TestImages):
        def __init__(self):
            self.requests = []

        def capture(self, cameras, output, *, workspace, rgbd):
            self.requests.append(rgbd)
            images = super().capture(cameras, output, workspace=workspace, rgbd=rgbd)
            photo = images[0]
            if len(self.requests) == 1:
                photo.update(source='oak4_aligned_rgbd_hdr', rgbd=str(output))
            elif rgbd:
                photo.update(source='oak4_aligned_rgbd_hq', rgbd=str(output))
            else:
                photo.update(source='oak4_native_rgb_hdr_hq')
            return images

    provider = CaptureProfiles()
    scans = Scans(tmp_path / 'object-scans', tmp_path, perception=provider)
    identifier = new_scan(scans)
    for label in ('old overview', 'new overview', 'detail'):
        scans.action(identifier, 'capture', dict(label=label, camera_ids=['oak4']))
        assert wait(scans, identifier)['status'] == 'ready'
    assert provider.requests == [True, True, False]


def test_scan_revisions_partial_capture_and_publish(tmp_path):
    scans = Scans(tmp_path / 'object-scans', tmp_path, perception=TestImages())
    identifier = new_scan(scans)
    asynchronous, _ = scans.action(identifier, 'capture', dict(label='Top'))
    assert asynchronous
    scan = wait(scans, identifier)
    capture = scan['captures'][0]
    raw = capture['files'][0]['url'].partition('/files/')[2]
    image, media = scans.artifact(identifier, raw)
    assert image.is_file() and media == 'image/jpeg'
    assert capture['files'][1]['error'] == 'Test camera unavailable'
    assert 'artifacts' not in scan and 'image_path' not in capture['files'][0]
    with pytest.raises(FileNotFoundError):
        scans.artifact(identifier, '../../session.json')

    scans.action(identifier, 'analyze', dict(allow_gemini=True))
    old = wait(scans, identifier)['proposal']['revision']
    scans.action(identifier, 'approve', dict(revision=old))
    scans.action(identifier, 'analyze', dict(allow_gemini=True, answer='300 g on the table.'))
    scan = wait(scans, identifier)
    assert scan['proposal']['revision'] != old and scan['approval'] is None
    with pytest.raises(ValueError, match='current scan proposal'):
        scans.action(identifier, 'approve', dict(revision=old))
    scans.action(identifier, 'approve', dict(revision=scan['proposal']['revision']))
    assert scans.get(identifier)['approval']['scope'] == 'scan_sequence'
    with pytest.raises(FileNotFoundError):
        scans.action(identifier, 'execute', {})

    scans.action(identifier, 'assess', dict(allow_gemini=True))
    scan = wait(scans, identifier)
    assert scan['publish_available'] and scan['coverage']['status'] == 'more_views'
    assert scan['coverage']['texture_validated'] is False
    texture = dict(face='+z', camera='oak4', capture_id=capture['id'],
                   corners=[[.1, .8], [.9, .8], [.9, .2], [.1, .2]])
    with pytest.raises(ValueError, match='outward-face order'):
        scans.action(identifier, 'texture', dict(texture, corners=texture['corners'][::-1]))
    scans.action(identifier, 'texture', texture)

    if not (scans.workspace / '.venvs/oak-model/bin/python').is_file():
        pytest.skip('Workstation CAD exporter environment is unavailable')
    scans.action(identifier, 'publish', {})
    scan = wait(scans, identifier)
    assert scan['status'] == 'ready', scan['error']
    assets = scans.assets()
    asset = next(item for item in assets if item['id'] == identifier)
    assert asset['id'] == identifier and asset['manipulation_approved'] is False
    assert asset['model']['textured_faces'] == ['+z'] and asset['model']['dimensions_mm'] == [600, 38, 89]
    model_path, media = scans.artifact(identifier, asset['model']['url'].partition('/files/')[2])
    assert model_path.read_bytes()[:4] == b'glTF' and media == 'model/gltf-binary'
    scans.action(identifier, 'capture', dict(label='Bottom', camera_ids=['oak4']))
    scan = wait(scans, identifier)
    assert scan['coverage'] is None
    assert scans.assets() == assets


def test_registered_carton_and_tools_are_listed_without_a_scan(tmp_path):
    scans = Scans(tmp_path / 'object-scans', tmp_path)
    assets = {asset['id']: asset for asset in scans.assets()}
    carton = assets['carton_avocado_v1']
    assert scans.list() == []
    assert carton['id'] == 'carton_avocado_v1' and carton['status'] == 'registered'
    assert carton['properties']['placement']['max_drop_m'] == .05
    assert 'across_table_gap' in carton['properties']['placement']['allowed_areas']
    assert carton['properties']['mass']['assessment'] == 'inconclusive'
    assert carton['properties']['relative_compliance']['yields_first'] == 'object'
    assert carton['properties']['relative_compliance']['assessment'] == 'operator_assessment'
    assert carton['physical_dimensions']['length_m'] == .44
    for identifier, operation in (('pen_grasp_v1', 'draw'), ('robotiq_2f85_v1', 'acquire_grasp')):
        tool = assets[identifier]
        assert tool['kind'] == 'tool' and tool['status'] == 'registered'
        assert len(tool['revision']) == 64 and tool['sources']
        profile = next(item for item in tool['operation_profiles'] if item['id'] == operation)
        assert profile['freedoms']
    pen = assets['pen_grasp_v1']['operation_profiles'][0]
    assert any(freedom['range'] == 'periodic' for freedom in pen['freedoms'])
    assert any(freedom['range'] is None for freedom in pen['freedoms'])


def test_beam_handling_profile_survives_asset_publication(tmp_path):
    scans = Scans(tmp_path / 'object-scans', tmp_path)
    identifier = read(BEAM_HANDLING)['scan_id']
    info = dict(id=identifier, asset=None)
    session = scans.directory / identifier / 'session.json'
    session.parent.mkdir(parents=True)
    write(session, info)
    profile = next(asset for asset in scans.assets() if asset['id'] == identifier)
    assert profile['source_scan'] == identifier and profile['status'] == 'handling_profile'
    assert profile['properties']['relative_compliance']['yields_first'] == 'robot_system'

    info['asset'] = dict(id=identifier, name='Timber beam scan', status='draft', updated_at='2026-12-04',
                         manipulation_approved=False)
    write(session, info)
    assets = [asset for asset in scans.assets() if asset['id'] == identifier]
    assert len(assets) == 1 and assets[0]['status'] == 'draft'
    assert assets[0]['properties'] == profile['properties']
    assert assets[0]['manipulation_approved'] is False


def test_tactile_probing_survives_agent_analysis_and_asset_publication(tmp_path):
    provider = TestImages()
    estimate = dict(suitability='limited', assessment='estimated', conditions='Possible yielding at the tip.')
    provider.tactile_probing = dict(target=estimate, probe=estimate)
    scans = Scans(tmp_path / 'object-scans', tmp_path, perception=provider)
    scan = scans.create(dict(name='Sample', description='Synthetic test piece', camera_ids=['oak4'], robot_count=1))
    identifier = scan['id']
    path = scans.directory / identifier / 'session.json'
    legacy = read(path)
    del legacy['tactile_probing']
    write(path, legacy)
    scans.action(identifier, 'capture', dict(label='Overview'))
    assert wait(scans, identifier)['status'] == 'ready'
    scans.action(identifier, 'analyze', {})
    scan = wait(scans, identifier)
    assert scan['tactile_probing'] == provider.tactile_probing
    scans.action(identifier, 'approve', dict(revision=scan['proposal']['revision']))

    operator = dict(suitability='suitable', assessment='operator', conditions='Supported test piece, broad face.',
                    limits=dict(approach_speed_mm_s=8, peak_force_n=12, trigger_force_n=3))
    profile = dict(target=operator, probe=estimate)
    asynchronous, scan = scans.action(identifier, 'tactile-probing', dict(tactile_probing=profile))
    assert not asynchronous and scan['approval']
    scans.action(identifier, 'analyze', dict(answer='The contact would be on the broad face.'))
    assert wait(scans, identifier)['tactile_probing'] == profile

    scans.action(identifier, 'publish', {})
    asset = wait(scans, identifier)['asset']
    assert asset['properties']['tactile_probing'] == profile
    manifest = next(file for file in asset['files'] if file['label'] == 'Scan manifest')
    path, _ = scans.artifact(identifier, manifest['url'].partition('/files/')[2])
    assert read(path)['asset']['properties']['tactile_probing'] == profile
    scans.action(identifier, 'tactile-probing', dict(tactile_probing={}))
    assert scans.get(identifier)['asset']['properties']['tactile_probing'] == profile
    scans.action(identifier, 'publish', {})
    assert 'properties' not in wait(scans, identifier)['asset']


def test_tactile_pair_combines_the_contacting_roles_and_keeps_evidence_scoped(tmp_path):
    scans = Scans(tmp_path / 'object-scans', tmp_path)
    pair = scans.tactile_pair('carton_avocado_v1', 'robotiq_2f85_v1')
    assert pair['suitability'] == 'suitable'
    assert pair['matching_qualifications'] == ['target', 'probe']
    assert pair['shared_limits'] == {}
    for role in pair['roles'].values():
        result = role['qualification']
        assert result['command_speed_mm_s'] == 25.2 and result['trigger_force_n'] == 4
        assert result['measured_peak_force_n'][1] == pytest.approx(28.154, abs=0.01)
        assert result['test_peak_limit_n'] == 50 and result['contacts_confirmed'] == 5

    pair = scans.tactile_pair('carton_avocado_v1', 'pen_grasp_v1')
    assert pair['suitability'] == 'unknown' and pair['matching_qualifications'] == []
    assert pair['roles']['probe']['assessment'] == 'unknown'

    def asset(identifier, role, limits):
        record = dict(suitability='limited', assessment='operator', conditions='Same test fixture.', limits=limits)
        return dict(id=identifier, properties=dict(tactile_probing=validate_tactile_probing({role: record})))

    target = asset('target', 'target', dict(approach_speed_mm_s=5, peak_force_n=8))
    probe = asset('probe', 'probe', dict(approach_speed_mm_s=8, peak_force_n=2, trigger_force_n=1))
    pair = contact_pair(target, probe)
    assert pair['shared_limits'] == dict(approach_speed_mm_s=5, peak_force_n=2)
    assert pair['missing_limits'] == ['trigger_force_n']


def test_tactile_limits_require_contact_conditions_and_supported_values():
    basic = dict(suitability='limited', assessment='operator')
    with pytest.raises(ValueError, match='contact conditions'):
        validate_tactile_probing(dict(target=dict(basic, limits=dict(peak_force_n=5))))
    for peak in (True, 0, float('inf'), float('nan')):
        with pytest.raises(ValueError, match='positive finite'):
            validate_tactile_probing(dict(target=dict(basic, conditions='On a support.', limits=dict(peak_force_n=peak))))
    with pytest.raises(ValueError, match='maximum trigger force'):
        validate_tactile_probing(dict(target=dict(basic, conditions='On a support.',
                                                  limits=dict(peak_force_n=5, trigger_force_n=6))))
    with pytest.raises(ValueError, match='Invalid tactile probing fields'):
        validate_tactile_probing(dict(target=dict(basic, limits=dict(peak_force_n=5))), estimated=True)


def test_running_work_prevents_mutation_and_orphan_is_recoverable(tmp_path):
    started, finish = Event(), Event()

    class SlowCamera(TestImages):
        def capture(self, *args, **kwargs):
            started.set()
            if not finish.wait(4):
                raise RuntimeError('Did not release the test camera')
            return super().capture(*args, **kwargs)

    scans = Scans(tmp_path / 'object-scans', tmp_path, perception=SlowCamera())
    identifier = new_scan(scans)
    scans.action(identifier, 'capture', dict(label='Top'))
    try:
        assert started.wait(4) and scans.get(identifier)['status'] == 'capturing'
        with pytest.raises(RuntimeError, match='Another operation'):
            scans.action(identifier, 'dimensions', dict(dimensions_mm=[600, 39, 88]))
    finally:
        finish.set()
    assert wait(scans, identifier)['status'] == 'ready'
    path = scans.directory / identifier / 'session.json'
    write(path, dict(read(path), status='assessing'))
    scan = scans.get(identifier)
    assert scan['status'] == 'error' and 'interrupted' in scan['error']
    assert len(scan['captures']) == 1


def test_cuboid_coverage_rejects_single_visible_face():
    def review(prompt, photos, output, workspace):
        return dict(status='candidate', faces=[dict(face='top', status='covered',
                   views=[photos[0][0]], reason='Visible top')], missing_views=[],
                   repositioning=[], summary='One face is visible.')

    image = dict(camera='oak4', image='/fixture', image_sha256='a' * 64)
    coverage = perception.assess('Beam', [dict(captures=[image])], Path('/unused'),
                                 family='cuboid', reviewer=review)
    assert coverage['status'] == 'more_views'
