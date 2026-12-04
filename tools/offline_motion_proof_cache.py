"""Content-bound storage for verified offline motion and separate repair hints."""

import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from uwa_cell_tasks.core import digest, seal, verify


def atomic_write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.close()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def _json_bytes(value):
    return json.dumps(value, sort_keys=False, separators=(',', ':'), allow_nan=False).encode() + b'\n'


class OfflineMotionProofCache:
    """Proof pointers are atomic and point to immutable controller bytes by hash."""

    def __init__(self, directory):
        self.directory = Path(directory)

    def load(self, scope):
        key = digest(scope)
        try:
            record = verify(json.loads((self.directory / 'proofs' / f'{key}.json').read_bytes()))
            if (record['schema_version'] != 1 or record['scope'] != scope
                    or record['report']['executable'] is not False or record['report']['robot_commands_sent'] is not False
                    or record['report']['individual_audit']['geometry_passed'] is not True
                    or record['report']['individual_audit']['original_timing_passed'] is not True):
                return None
            controller_hash = record['controller_sha256']
            if len(controller_hash) != 64 or any(c not in 'abcdef0123456789' for c in controller_hash):
                return None
            controller = (self.directory / 'controllers' / f'{controller_hash}.json').read_bytes()
            if hashlib.sha256(controller).hexdigest() != controller_hash:
                return None
        except (OSError, ValueError, KeyError, TypeError, AttributeError, UnicodeError):
            return None
        return record, controller

    def save(self, scope, report, entry, controller):
        audit = report['individual_audit']
        if not (audit['geometry_passed'] and audit['original_timing_passed']
                and report['executable'] is False and report['robot_commands_sent'] is False):
            raise ValueError('Only a passed offline motion proof can enter the cache')
        controller_hash = hashlib.sha256(controller).hexdigest()
        atomic_write(self.directory / 'controllers' / f'{controller_hash}.json', controller)
        record = seal(dict(schema_version=1, scope=scope, report=report, entry=entry,
                           controller_sha256=controller_hash))
        atomic_write(self.directory / 'proofs' / f'{digest(scope)}.json', _json_bytes(record))
        return record

    def load_hints(self, family):
        try:
            record = verify(json.loads((self.directory / 'hints' / f'{digest(family)}.json').read_bytes()))
            if record['family'] == family and isinstance(record['hints'], list):
                return record['hints']
        except (OSError, ValueError, KeyError, TypeError, AttributeError, UnicodeError):
            pass
        return []

    def save_hints(self, family, hints):
        atomic_write(self.directory / 'hints' / f'{digest(family)}.json',
                     _json_bytes(seal(dict(family=family, hints=hints))))
