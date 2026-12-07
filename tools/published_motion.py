"""Workspace-local, explicitly published motion references for Program Library."""

import hashlib
import json
from functools import lru_cache
from pathlib import Path


WORKSPACE = Path(__file__).resolve().parents[3]
PACKAGE = WORKSPACE / 'setup/tasks/carton-interaction-20261203'
DRAWING_REFERENCE = PACKAGE / 'fixed-confirmation'
DRAWING_PROOF_SHA256 = 'd1eb9fe99dd3399dfc1f7bc66eee5c932211052606f1d8c1c8d89b2c97730c91'
WOOD_PROGRAM = 'wood-frame-assembly-v1'
WOOD_PLAN = PACKAGE / 'program-library/wood-frame-plan.json'
WOOD_PLAN_SHA256 = 'bbd529d5bd9daed499fbbcd904b882f5f23e72f34e756a37b70478a76fdb0d79'
WOOD_FILE_SHA256 = 'd766018117a9a31e1b64a7c581adfee39d1edd092300a01b10221bf843a5823b'
DRAWING_PREVIEW = '/model-previews/carton'
WOOD_PREVIEW = '/model-previews/wood-frame'
WOOD_PLAN_URL = '/model-previews/wood-frame-plan.json'
PREVIEWS = {
    DRAWING_PREVIEW: PACKAGE / 'model-preview/carton.html',
    WOOD_PREVIEW: PACKAGE / 'model-preview/wood-frame.html',
}


def preferred_drawing_reference(*, workspace=WORKSPACE):
    root = workspace / DRAWING_REFERENCE.relative_to(WORKSPACE)
    path = root / 'hardware_0p1/proof.json'
    try:
        data = path.read_bytes()
    except OSError:
        return None
    if hashlib.sha256(data).hexdigest() != DRAWING_PROOF_SHA256:
        return None
    return root, json.loads(data)


def checked_wood_plan(*, workspace=WORKSPACE):
    path = workspace / WOOD_PLAN.relative_to(WORKSPACE)
    try:
        stamp = path.stat()
    except OSError:
        return None
    return _checked_wood_plan(path, stamp.st_size, stamp.st_mtime_ns, stamp.st_ctime_ns)


@lru_cache(maxsize=1)
def _checked_wood_plan(path, _size, _modified, _changed):
    try:
        data = path.read_bytes()
    except OSError:
        return None
    if hashlib.sha256(data).hexdigest() != WOOD_FILE_SHA256:
        return None
    plan = json.loads(data)
    if plan['sha256'] != WOOD_PLAN_SHA256 or plan['promotion']['model_only'] is not True:
        return None
    return data, dict(duration_s=plan['audit']['model_duration_s'], phases=len(plan['phases']))
