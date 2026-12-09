"""Versioned tool affordances and operation-specific planning decisions."""

import hashlib
import json
import math
from pathlib import Path
import re

from tactile_probing import validate_tactile_probing


ROOT = Path(__file__).resolve().parents[1]
ASSET_ROOT = Path('uwa_cell_description/assets')
IDENTIFIER = re.compile(r'[a-z][a-z0-9_]*')


def _require_id(value):
    if not isinstance(value, str) or not IDENTIFIER.fullmatch(value):
        raise ValueError(f'Invalid tool, operation or freedom identifier: {value!r}')
    return value


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def _range(value, kind):
    if value is None:
        return None
    if value == 'periodic' and kind == 'rotation':
        return value
    if (not isinstance(value, list) or len(value) != 2
            or any(type(bound) not in (int, float) or not math.isfinite(bound) for bound in value)
            or value[0] > value[1]):
        raise ValueError('Expected ordered finite bounds in radians or metres, or a periodic rotation.')
    return list(value)


def _profile(root, asset_id):
    path = root / ASSET_ROOT / _require_id(asset_id) / 'operations.json'
    raw = path.read_bytes()
    profile = json.loads(raw)
    if profile['schema_version'] != 1 or profile['asset_id'] != asset_id:
        raise ValueError('Unsupported tool profile version or mismatched asset identifier.')
    for name, operation in profile['operations'].items():
        _require_id(name)
        _require_id(operation['feature'])
        seen, axes = set(), set()
        for freedom in operation['freedoms']:
            key = _require_id(freedom['id'])
            direction = (freedom['kind'], freedom['frame'], freedom['axis'])
            if (key in seen or direction in axes or freedom['kind'] not in ('rotation', 'translation')
                    or freedom['frame'] not in ('task', 'feature') or freedom['axis'] not in ('x', 'y', 'z')
                    or freedom['selection'] not in ('waypoint', 'acquisition')):
                raise ValueError(f'{asset_id}/{name}: invalid or duplicate freedom {key}.')
            seen.add(key)
            axes.add(direction)
            _range(freedom['range'], freedom['kind'])
    sources = []
    for relative in profile['sources']:
        source = (root / relative).resolve()
        if Path(relative).is_absolute() or not source.is_relative_to(root.resolve()):
            raise ValueError('Tool sources must be files inside the cell repository.')
        sources.append(dict(path=relative, sha256=_digest(source.read_bytes())))
    revision = _digest(json.dumps([_digest(raw), sources], sort_keys=True).encode())
    return profile, sources, revision


def _properties_url(asset_id):
    return f'/api/assets/{asset_id}/files/properties.json'


def registered_properties_files():
    files = {}
    for profile in (ROOT / ASSET_ROOT).glob('*/operations.json'):
        asset_id = _require_id(profile.parent.name)
        path = profile.with_name('properties.json')
        if path.is_file() and path.resolve().is_relative_to(ROOT):
            files[_properties_url(asset_id)] = (path, 'application/json')
    return files


def _properties(path, asset_id):
    data = json.loads(path.read_bytes())
    if not isinstance(data, dict) or data.get('schema') != 1 or data.get('asset_id') != asset_id:
        raise ValueError(f'Invalid properties for registered tool {asset_id}.')
    return {'tactile_probing': validate_tactile_probing(data['tactile_probing'])} if 'tactile_probing' in data else {}


def catalog_entries():
    entries = []
    registered_files = registered_properties_files()
    for path in sorted((ROOT / ASSET_ROOT).glob('*/operations.json')):
        asset_id = path.parent.name
        profile, sources, revision = _profile(ROOT, asset_id)
        url = _properties_url(asset_id)
        properties_file = registered_files.get(url)
        properties = _properties(properties_file[0], asset_id) if properties_file else {}
        files = [dict(label='Asset properties (JSON)', url=url)] if properties_file else []
        entries.append(dict(
            id=asset_id, name=profile['name'], kind='tool', status='registered',
            description=profile['description'], geometry_note=profile['geometry_note'],
            revision=revision, sources=sources, properties=properties, files=files,
            operation_profiles=[dict(id=name, **operation) for name, operation in profile['operations'].items()],
        ))
    return entries


def _question(field, text, *, choices=()):
    return dict(field=field, prompt=text, choices=list(choices))


def _operation_range(tool_range, task_range, freedom):
    """Constrain the task to the overlap with the known tool capability."""
    if task_range is None:
        return tool_range
    if task_range == 'periodic':
        if tool_range is None:
            raise ValueError(f"{freedom}: supply a finite range for this freedom.")
        return tool_range
    if tool_range in (None, 'periodic'):
        return task_range
    lower, upper = max(tool_range[0], task_range[0]), min(tool_range[1], task_range[1])
    if lower > upper:
        raise ValueError(f'{freedom}: the requested range and the tool range do not overlap.')
    return [lower, upper]


def resolve_operation(asset_id, operation, *, freedoms=None, root=ROOT):
    """Resolve one operation. An explicit map identifies the coordinates that may vary.

    A missing map asks for the tool defaults. Within a map, null asks the asset
    to supply the range. A [0, 0] range retains the nominal coordinate.
    """
    result = dict(schema_version=1, asset_id=_require_id(asset_id), operation=_require_id(operation),
                  executable=False, freedoms=[], questions=[])
    try:
        profile, sources, revision = _profile(Path(root), asset_id)
    except FileNotFoundError as exc:
        if Path(exc.filename) != Path(root) / ASSET_ROOT / asset_id / 'operations.json':
            raise
        result.update(status='needs_input', questions=[_question(
            'asset_id', 'Which registered tool or contact feature is available for this operation?')])
        return result
    result.update(asset_revision=revision, sources=sources)
    spec = profile['operations'].get(operation)
    if spec is None:
        result.update(status='needs_input', questions=[_question(
            'operation', 'Which operation applies to this tool, and which coordinates may vary?',
            choices=profile['operations'])])
        return result
    result.update(feature=spec['feature'], operation_basis=spec.get('basis'))
    known = {freedom['id']: freedom for freedom in spec['freedoms']}
    if freedoms is None:
        freedoms = dict.fromkeys(known)
    if not isinstance(freedoms, dict):
        raise ValueError('Operation freedoms must be a map of identifiers to ranges.')
    for key in sorted(freedoms.keys() - known.keys()):
        _require_id(key)
        result['questions'].append(_question(
            f'freedoms.{key}', f'Is {key} a freedom for this tool and operation? Register its frame and limits first.'))
    for key, freedom in known.items():
        if key not in freedoms:
            continue
        requested = _range(freedoms[key], freedom['kind'])
        bounds = freedom['range']
        effective = _operation_range(bounds, requested, key)
        if effective is None:
            unit = 'radians' if freedom['kind'] == 'rotation' else 'metres'
            result['questions'].append(_question(
                f'freedoms.{key}', f"{freedom['label']}. What range in {unit} is allowed for this operation?",
                choices=['Keep the nominal setting', 'Specify lower and upper bounds']))
        else:
            result['freedoms'].append(dict(
                freedom, range=effective, asset_range=bounds, requested_range=requested,
            ))
    result['status'] = 'needs_input' if result['questions'] else 'resolved'
    return result
