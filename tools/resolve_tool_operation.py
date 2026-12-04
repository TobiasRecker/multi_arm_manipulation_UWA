#!/usr/bin/env python3
"""Resolve an operation request before starting offline IK and route search."""

import argparse
import json
from pathlib import Path

from tool_operations_catalog import resolve_operation


def prepare_request(request):
    required = {'asset_id', 'operation'}
    if (not isinstance(request, dict) or not required <= request.keys()
            or request.keys() - required - {'freedoms', 'goal'}):
        raise ValueError('Expected asset_id, operation and optional freedoms and goal.')
    result = resolve_operation(request['asset_id'], request['operation'], freedoms=request.get('freedoms'))
    if result['status'] == 'resolved' and 'goal' in request:
        from uwa_cell_motion.operation_goals import goal_alternatives

        geometry = request['goal']
        if not isinstance(geometry, dict) or 'freedoms' in geometry:
            raise ValueError('The goal contains frame transforms and sampling settings only.')
        fields = ('id', 'kind', 'frame', 'axis', 'range', 'selection')
        resolved_freedoms = [{key: row[key] for key in fields} for row in result['freedoms']]
        result['goal'] = goal_alternatives(**geometry, freedoms=resolved_freedoms)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('request', type=Path, help='JSON operation request')
    args = parser.parse_args()
    try:
        result = prepare_request(json.loads(args.request.read_bytes()))
    except (ValueError, KeyError, TypeError, OSError) as error:
        parser.error(str(error))
    print(json.dumps(result, allow_nan=False, indent=2))


if __name__ == '__main__':
    main()
