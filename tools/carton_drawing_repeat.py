"""The last successfully executed drawing run establishes a held endpoint."""

import hashlib
import json

from return_home_request import RUN_ID

PROGRAM = 'carton-turn-draw-v1'
COMPLETED = 'CARTON_DRAWING_DRY_RUN_COMPLETED'


def read(path):
    return json.loads(path.read_bytes())


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def repeat_candidate(directory):
    """Check small completion records when rendering the Library catalog."""
    run = read(directory / 'run.json')
    exit_record = read(directory / 'exit.json')
    result = read(directory / 'progress.json')
    if (run['id'] != directory.name or run['program'] != PROGRAM or run['mode'] != 'live'
            or exit_record['code'] != 0 or result['phase'] != 'done'
            or result['result']['execution']['phase'] != COMPLETED):
        raise ValueError('The previous drawing run has no confirmed held endpoint.')
    source = result['result']['grasp_run']
    if not isinstance(source, str) or not RUN_ID.fullmatch(source):
        raise ValueError('The original completed carton lift is missing.')
    return source


def repeat_evidence(directory):
    """Verify the frozen dispatch and its completed return phase."""
    source = repeat_candidate(directory)
    dispatch_raw = (directory / 'execution/plan.json').read_bytes()
    dispatch = json.loads(dispatch_raw)
    execution = read(directory / 'execution/result.json')
    if (execution['success'] is not True or execution['phase'] != COMPLETED
            or execution['plan_sha256'] != sha(dispatch_raw) or execution['finger_commands'] != {}
            or dispatch['kind'] != 'carton_drawing_continuation' or dispatch['physical_tool'] is not False
            or dispatch['grasp_binding']['run_id'] != source):
        raise ValueError('The previous execution receipt does not verify the held carton.')
    groups = dispatch['phases']
    completed = execution['segments']
    if (len(groups) != len(completed) or not groups or groups[-1]['phase'] != 'return_box'
            or any(actual['phase'] != group['phase'] or actual['arms'] != group['arms']
                   or actual['executed'] is not True
                   for group, actual in zip(groups, completed, strict=True))):
        raise ValueError('The previous drawing sequence did not complete the checked return.')
    hw = directory / 'drawing/hardware_0p1'
    proof_raw = (hw / 'proof.json').read_bytes()
    proof = json.loads(proof_raw)
    end_raw = (hw / 'return_box.json').read_bytes()
    entry_raw = (hw / 'approach_y_max.json').read_bytes()
    if (sha(proof_raw) != dispatch['qualification_sha256']
            or proof['bound_held_run'] != dispatch['grasp_binding']
            or sha(end_raw) != proof['controller_files']['return_box']
            or sha(entry_raw) != proof['controller_files']['approach_y_max']
            or json.loads(end_raw)['end'] != dispatch['end']):
        raise ValueError('The previous drawing files changed after execution.')
    return dict(source=source, end=dispatch['end'], entry=json.loads(entry_raw)['start'],
                binding=dispatch['grasp_binding'], model_identity=dispatch['model_identity'],
                grasp_offsets=proof['grasp_offsets'], dimensions=proof['measured_carton']['dimensions_nominal_m'],
                proof_sha256=sha(proof_raw))
