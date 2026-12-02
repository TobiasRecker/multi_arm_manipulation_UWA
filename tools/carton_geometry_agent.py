"""Image proposal with an explicitly callable, finite local geometry evaluator.

JSON actions implement the only tool interface. ACP filesystem, terminal and
other agent tools remain disabled exactly as in the image-only client.
No robot coordinates or absolute transforms are returned to the model.
"""
import asyncio
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import numpy as np

from carton_hydrogen import ACP, AGY, MODEL, EFFORT, INDIVIDUAL_QUOTA_REACHED, image_block, tabletop_preview
from carton_geometry import (
    evaluate, model_feedback, checked_corners, overlay, propose_carton_roi, refine_corners_local, should_refine_corners,
)
from carton_hydrogen import valid_box

PROMPT = Path(__file__).resolve().parents[1]/'docs/agent_trials/PROMPT_CARTON_GEOMETRY.md'
SEAM_REMINDER = ('Verfolge die zur braunen Öffnung gewandte Kante bis zur kurzen Seitenwand. '
                 'Bei einer bedruckten Lasche ist der Eckpunkt an dieser Kante, nicht an ihrer freien Spitze.')


def geometry_hint(context):
    measured = context.get('physical_carton')
    if not measured:
        return ''
    length, width, _ = measured['dimensions_m']
    low, high = measured['rim_height_range_m']
    return (f'\n\nDas vermessene Objekt steht aufrecht auf dem Tisch. Die rechteckige Grundfläche ist '
            f'{length*1000:g} × {width*1000:g} mm groß. Die Eckfalten liegen ungefähr '
            f'{low*1000:g}–{high*1000:g} mm über der Auflage. Suche die vier sichtbaren Falten als '
            'einen zusammengehörigen Eckensatz mit zwei langen und zwei kurzen Wandseiten. '
            'Die bekannte Perspektive wird lokal berechnet. Im Foto darf der Satz schräg aussehen. '
            'Verwende keine vorausberechneten oder verdeckten Punkte als Bildbeobachtung.')


def parse_action(raw):
    text = raw.strip()
    if text.startswith('```json') and text.endswith('```'):
        text = text[7:-3].strip()
    value = json.loads(text)
    if not isinstance(value, dict):
        raise ValueError('A JSON geometry action is required')
    action = value.get('action')
    keys = {'locate_box': {'action', 'box_2d'}, 'check_geometry': {'action', 'rim_corners_2d'},
            'check_geometry_detail': {'action', 'tile_points_2d'},
            'submit': {'action', 'measurement_id'}, 'uncertain': {'action', 'reason'}}
    if action not in keys or set(value) != keys[action]:
        raise ValueError('Unknown geometry action or unexpected action fields')
    if action == 'locate_box':
        if not valid_box(value['box_2d']):
            raise ValueError('A normalized carton bounding box is required')
    elif action == 'check_geometry':
        checked_corners(value['rim_corners_2d'])
    elif action == 'check_geometry_detail':
        points = value['tile_points_2d']
        if (not isinstance(points, list) or len(points) != 4 or
                any(not isinstance(point, list) or len(point) != 2 or
                    any(type(value) is not int or not 0 <= value <= 1000 for value in point) for point in points)):
            raise ValueError('Provide one normalized [y,x] pixel in each of the four tiles')
    elif not isinstance(value[next(k for k in keys[action] if k != 'action')], str):
        raise ValueError('The action identifier/reason must be text')
    return value


def detail_tiles(image, context, corners, *, loaded_image=None, wide=False):
    """Crop unannotated native pixels around the last observed points."""
    origin = np.array(context['image_window'][:2])
    size = np.array(context['image_window'][2:]) - origin
    half_size = np.maximum(40, (.22 if wide else .09) * size).astype(int)
    image_size = np.array(context['image_size'])
    windows, blocks = [], []

    def crop_tiles(original):
        for label, yx in zip('ABCD', corners, strict=True):
            center = np.rint(origin + size * np.array(yx[::-1]) / 1000).astype(int)
            lower = np.maximum(origin, center-half_size)
            upper = np.minimum(np.minimum(origin+size, image_size), center+half_size)
            window = [*lower.tolist(), *upper.tolist()]
            tile = original.crop(window).convert('RGB')
            tile.thumbnail((512, 512))
            buffer = BytesIO()
            tile.save(buffer, format='JPEG', quality=88, optimize=True)
            windows.append(window)
            blocks.extend([{'type': 'text', 'text': f'Originalausschnitt {label}'}, image_block(buffer.getvalue())])

    if loaded_image is not None:
        crop_tiles(loaded_image)
    else:
        from PIL import Image

        with Image.open(image) as original:
            crop_tiles(original)
    return windows, blocks


def _load_native_and_preview(image, context):
    from PIL import Image

    img = Image.open(image)
    try:
        if list(img.size) != list(context['image_size']):
            raise ValueError('Hydrogen image size differs from the camera\'s native optics.')
        img.load()
        preview = img.crop(context['image_window']).convert('RGB')
        preview.thumbnail((1120, 1000))
        jpeg = BytesIO()
        preview.save(jpeg, format='JPEG', quality=89, optimize=True)
        local_roi = propose_carton_roi(img, context)
        detail_jpeg = None
        if local_roi is not None:
            detail = img.crop(local_roi).convert('RGB')
            detail.thumbnail((1120, 1000))
            detail_buf = BytesIO()
            detail.save(detail_buf, format='JPEG', quality=92, optimize=True)
            detail_jpeg = detail_buf.getvalue()
        return img, jpeg.getvalue(), local_roi, detail_jpeg
    except BaseException:
        img.close()
        raise


def tile_corners(windows, points, detail_window):
    origin = np.array(detail_window[:2])
    size = np.array(detail_window[2:]) - origin
    lower = np.array(windows)[:, :2]
    upper = np.array(windows)[:, 2:]
    picked = lower + (upper-lower) * np.array(points)[:, ::-1] / 1000
    return np.rint((picked-origin) / size * 1000)[:, ::-1].astype(int).tolist()


async def observe(image, context, output, *, client_factory=ACP, evaluator=evaluate, peer_accepted_flag=None):
    output = Path(output)
    audit = dict(model=MODEL, effort=EFFORT, protocol='bounded_local_geometry_actions', rounds=[])
    accepted = {}
    with TemporaryDirectory(prefix='uwa-carton-geometry-') as isolated, (output/'hydrogen-stderr.log').open('wb') as stderr:
        process = None
        native_img = None
        try:
            async def start_client():
                nonlocal process
                process = await asyncio.create_subprocess_exec(str(AGY), 'acp', '--include-default-customizations=false',
                    '--disable-telemetry', cwd=isolated, stdin=-1, stdout=-1, stderr=stderr)
                client = client_factory(process)
                async with asyncio.timeout(15):
                    caps = await client.request('initialize', {'protocolVersion': 1, 'clientCapabilities': {},
                        'clientInfo': {'name': 'uwa-carton-geometry', 'version': '1'}})
                    if not caps['agentCapabilities']['promptCapabilities'].get('image'):
                        raise ValueError('The geometry session requires image input')
                    session = await client.request('session/new', {'cwd': isolated, 'mcpServers': []})
                    client.session_id = session['sessionId']
                    params = {'sessionId': client.session_id}
                    await client.request('session/set_config_option', {**params, 'configId': 'model', 'value': MODEL})
                    options = await client.request('session/set_config_option',
                        {**params, 'configId': 'thought_level', 'value': EFFORT})
                    selected = {x['id']: x['currentValue'] for x in options['configOptions']}
                    if selected.get('model') != MODEL or selected.get('thought_level') != EFFORT:
                        raise ValueError('Hydrogen Low was not confirmed')
                return client, params

            def load_preview():
                nonlocal native_img
                img, data, roi, detail_bytes = _load_native_and_preview(image, context)
                native_img = img
                return data, roi, detail_bytes

            overview_window = list(context['image_window'])
            (client, params), (jpeg_bytes, local_roi, detail_jpeg) = await asyncio.gather(
                start_client(),
                asyncio.to_thread(load_preview),
            )
            (output/'gemini-input.jpg').write_bytes(jpeg_bytes)
            base_prompt = PROMPT.read_text() + geometry_hint(context)
            checks = 0
            tiles = None
            if local_roi is not None and detail_jpeg is not None:
                context['image_window'] = list(local_roi)
                (output/'gemini-detail.jpg').write_bytes(detail_jpeg)
                audit['local_roi_window'] = list(local_roi)
                audit['local_roi_method'] = 'downsampled_cardboard_adaptive_threshold'
                located = True
                local_roi_active = True
                stream = BytesIO(detail_jpeg)
                blocks = [
                    {'type': 'text', 'text': base_prompt +
                        '\n\nHinweis: Ein lokaler Detailausschnitt des Kartons ist bereits beigefügt. '
                        'Alle [y,x]-Koordinaten 0–1000 beziehen sich direkt auf dieses Detailbild. '
                        'Rufe check_geometry auf, wenn alle vier Eckfalten eindeutig sichtbar sind. '
                        'Bei verdeckter oder unklarer Falte melde uncertain.'},
                    image_block(detail_jpeg),
                ]
            else:
                located = False
                local_roi_active = False
                stream = None
                blocks = [{'type': 'text', 'text': base_prompt}, image_block(jpeg_bytes)]
            for number in range(1, 8):
                client.text.clear()
                started = time.monotonic()
                async with asyncio.timeout(30):
                    response = await client.request('session/prompt', {**params, 'prompt': blocks})
                raw = ''.join(client.text)
                entry = dict(round=number, raw_response=raw, duration_s=time.monotonic()-started)
                audit['rounds'].append(entry)
                # Save the RAW reply before schema validation, including malformed answers.
                (output/'hydrogen-geometry.json').write_text(json.dumps(audit, ensure_ascii=False, indent=2)+'\n')
                if raw.strip().lstrip('⚠\ufe0f ').startswith(INDIVIDUAL_QUOTA_REACHED):
                    raise RuntimeError(INDIVIDUAL_QUOTA_REACHED)
                if response.get('stopReason') != 'end_turn' or client.used_tools:
                    raise ValueError('Only the local JSON geometry action interface may be used')
                try:
                    action = parse_action(raw)
                    entry['action'] = action
                    if action['action'] == 'uncertain':
                        if local_roi_active and checks == 0:
                            context['image_window'] = list(overview_window)
                            located = False
                            local_roi_active = False
                            stream = None
                            audit['local_roi_fallback'] = True
                            blocks = [{'type': 'text', 'text': base_prompt}, image_block(jpeg_bytes)]
                            continue
                        raise RuntimeError('Gemini could not identify visible corner seams: '+action['reason'])
                    if action['action'] == 'submit':
                        key = action['measurement_id']
                        if key not in accepted:
                            raise ValueError('Submit must reference a successful local geometry check')
                        audit['selected_measurement_id'] = key
                        return accepted[key]
                    if action['action'] == 'locate_box':
                        if local_roi_active and checks == 0:
                            context['image_window'] = list(overview_window)
                            local_roi_active = False
                            audit['local_roi_fallback'] = True
                        elif located or checks:
                            raise ValueError('The detailed image frame is frozen after the first locate_box')
                        top, left, bottom, right = action['box_2d']
                        x0,y0,x1,y1 = context['image_window']
                        w,h = x1-x0,y1-y0
                        low = np.array([x0+w*left/1000,y0+h*top/1000])
                        high = np.array([x0+w*right/1000,y0+h*bottom/1000])
                        pad = np.maximum(.15*(high-low), 40)
                        low = np.floor(np.maximum(0,low-pad)).astype(int)
                        high = np.ceil(np.minimum(context['image_size'],high+pad)).astype(int)
                        if min(high-low)<100:
                            raise ValueError('The proposed carton region is too small for corner measurement')
                        context['image_window'] = [*low.tolist(),*high.tolist()]
                        detailed = native_img.crop(context['image_window']).convert('RGB')
                        detailed.thumbnail((1120, 1000))
                        stream=BytesIO();detailed.save(stream,format='JPEG',quality=92,optimize=True)
                        (output/'gemini-detail.jpg').write_bytes(stream.getvalue())
                        entry['native_detail_window']=context['image_window']
                        blocks=[{'type':'text','text':'Hier ist der native Detailausschnitt. Ab jetzt beziehen sich ALLE [y,x]-Punkte 0–1000 auf DIESES neue Bild. Markiere die vier oberen äußeren Eckfalten des ganzen Kartons und rufe check_geometry auf.'},image_block(stream.getvalue())]
                        located=True
                        continue
                    if not located:
                        raise ValueError('First locate_box, then measure on the new detailed image')
                    if checks >= 3:
                        raise RuntimeError('Three geometry calls exhausted; no pose accepted')
                    if action['action'] == 'check_geometry_detail':
                        if tiles is None:
                            raise ValueError('Corner tiles are available after a rejected full-image proposal')
                        corners = tile_corners(tiles, action['tile_points_2d'], context['image_window'])
                    else:
                        corners = action['rim_corners_2d']
                    measurement = evaluator(context, corners)
                    if should_refine_corners(measurement):
                        corners, measurement, snap_info = refine_corners_local(
                            native_img, context, corners, measurement, evaluator=evaluator
                        )
                        if snap_info is not None:
                            entry['local_corner_snap'] = snap_info
                    checks += 1
                    key = f'geometry-{checks}'
                    import cv2
                    cv2.imwrite(str(output/f'{key}-proposal.jpg'), overlay(image, context, corners, measurement, loaded_image=native_img))
                    entry.update(measurement_id=key, geometry=model_feedback(measurement))
                    if measurement['success']:
                        accepted[key] = dict(corners=corners, result=measurement, measurement_id=key)
                        audit['selected_measurement_id'] = key
                        audit['auto_submitted'] = True
                        return accepted[key]
                    if checks >= 3:
                        raise RuntimeError('Three geometry calls exhausted; no pose accepted')
                    if checks >= 2 and peer_accepted_flag is not None and Path(peer_accepted_flag).is_file():
                        audit['stopped_early_peer_accepted'] = True
                        raise RuntimeError('Two geometry calls exhausted while the peer camera already accepted a pose')
                    blocks = [{'type': 'text', 'text': json.dumps(dict(
                        tool='check_geometry', measurement_id=key, **entry['geometry']), ensure_ascii=False)
                        +'\nMarkiere die Falten erneut im unveränderten Foto. '+SEAM_REMINDER},
                        image_block(stream.getvalue())]
                    wide = measurement['max_corner_error_mm'] > 2 * measurement['limits']['corner_error_mm']
                    tiles, crops = detail_tiles(image, context, corners, loaded_image=native_img, wide=wide)
                    entry['corner_tile_windows'] = tiles
                    blocks.extend([{'type': 'text', 'text': 'Darunter folgen vier unveränderte Bildausschnitte um deine zuletzt gewählten Punkte. Markiere je eine sichtbare Eckfalte im jeweiligen Ausschnitt, jeweils in dessen eigenen [y,x]-Koordinaten von 0 bis 1000. Antworte mit {"action":"check_geometry_detail","tile_points_2d":[[yA,xA],[yB,xB],[yC,xC],[yD,xD]]}. Falls eine Ecke dort fehlt, markiere stattdessen im ganzen Detailbild neu. '+SEAM_REMINDER}, *crops])
                except (ValueError, TypeError, KeyError) as error:
                    entry['validation_error'] = str(error)
                    blocks = [{'type': 'text', 'text': 'Aktion verworfen: '+str(error)+
                        '. Korrigiere anhand des ursprünglichen Fotos. Keine Pose wurde übernommen.'}]
            raise RuntimeError('No checked geometry proposal submitted within the bounded session')
        finally:
            if native_img is not None:
                native_img.close()
            (output/'hydrogen-geometry.json').write_text(json.dumps(audit, ensure_ascii=False, indent=2)+'\n')
            if process is not None:
                process.stdin.close()
                try:
                    await asyncio.wait_for(process.communicate(), 1)
                except TimeoutError:
                    if process.returncode is None:
                        process.kill()
                    await process.communicate()
