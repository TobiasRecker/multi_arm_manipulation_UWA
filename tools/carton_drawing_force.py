"""Compare finite static weighing windows before reviewing the drawing continuation."""

import json
import math
from pathlib import Path
from statistics import median

from run_carton_program import CELL, load_json, logged_command, n100
from run_return_home import write

HOLDERS = ('right_front', 'right_rear')
FORCE_DEVIATION_N = 10.0
# Same measured lift pose corridor already used by the drawing planner.
START_CORRIDOR_RAD = .0005

READ_WINDOWS = '''source "$1/scripts/control_env.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec /usr/bin/python3 -c '
import json
from pathlib import Path
import sys
from uwa_cell_tasks.carton_weighing import capture

recorded = json.loads(Path(sys.argv[1]).read_bytes())
current = capture(Path(sys.argv[2]), seconds=2.)
print(json.dumps({"recorded": recorded, "current": current}, allow_nan=False))
' "$2" "$1/config/hardware_inventory.yaml"
'''


def compare_windows(windows, weighing, rotations, snapshot):
    """Compare medians at the same held pose, TCP and payload settings."""
    arms = {}
    for arm in HOLDERS:
        old = windows['recorded']['arms'][arm]
        new = windows['current']['arms'][arm]
        expected = snapshot['arms'][arm]['samples'][-1]['actual_q']
        settings = [old[0]['payload_kg'], *old[0]['payload_cog'], *old[0]['tcp_offset']]
        for rows in (old, new):
            if len(rows) < 3:
                raise ValueError(f'{arm}: too few static force samples.')
            if any(not math.isfinite(q) or not math.isfinite(target) or abs(q - target) > START_CORRIDOR_RAD
                   for row in rows for q, target in zip(row['q'], expected, strict=True)):
                raise ValueError(f'{arm}: measurements were taken at different joint positions.')
            for row in rows:
                values = [row['payload_kg'], *row['payload_cog'], *row['tcp_offset']]
                if any(not math.isfinite(value) or abs(value - ref) > 1e-10
                       for value, ref in zip(values, settings, strict=True)):
                    raise ValueError(f'{arm}: payload or TCP changed between force windows.')
        vertical = rotations[arm][2]
        before = median(-sum(axis * force for axis, force in zip(vertical, row['wrench_base'][:3], strict=True))
                        for row in old)
        now = median(-sum(axis * force for axis, force in zip(vertical, row['wrench_base'][:3], strict=True))
                     for row in new)
        recorded = weighing['arms'][arm]['lifted']['downward_median_n']
        if not math.isfinite(now) or not math.isclose(before, recorded, abs_tol=1e-9, rel_tol=0):
            raise ValueError(f'{arm}: force window differs from the completed lift record.')
        arms[arm] = dict(lifted_n=before, current_n=now, deviation_n=now - before)
    return dict(comparable=True, threshold_n=FORCE_DEVIATION_N, arms=arms,
                exceeded=[arm for arm, row in arms.items() if abs(row['deviation_n']) > FORCE_DEVIATION_N])


def check_static_force(output, source, report, snapshot):
    """Read at most one finite task sample. Unavailable weighing stays diagnostic."""
    evidence = output / 'static-force-comparison.json'
    result = dict(comparable=False, threshold_n=FORCE_DEVIATION_N, exceeded=[])
    try:
        weighing = report.get('weighing') or {}
        if report.get('measurement_available') is not True or weighing.get('mass_kg') is None:
            raise ValueError('No comparable force window from the completed lift.')
        cycle = Path(report['weigh_plan']['path']).parents[1] / 'cycle'
        raw = logged_command(
            n100(READ_WINDOWS, CELL, cycle / 'weighing/lifted/result.json'),
            output / 'n100-static-force.log', 25, separate_stdout=True)
        rotations = load_json(source / 'plan/weigh-plan/proof.json')['force_base_to_world']
        result = compare_windows(json.loads(raw), weighing, rotations, snapshot)
    except (ValueError, KeyError, IndexError, TypeError, RuntimeError, OSError) as error:
        result['reason'] = str(error)
    write(evidence, result)
    return result
