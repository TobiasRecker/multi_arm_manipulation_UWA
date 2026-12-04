#!/usr/bin/env python3
"""Run the fixed-grasp carton repair as a cold offline program comparison."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from compare_carton_tolerance import REFERENCE
from carton_variant_program import prepare_variant
from plan_carton_drawing_1to1 import HOLDERS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--length-mm', type=float, default=4.4, help='Length change relative to the archive')
    parser.add_argument('--anchor-arm', choices=HOLDERS, default='right_rear')
    parser.add_argument('--audit-workers', type=int, default=6)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 0. < abs(args.length_mm) <= 8.8 or args.audit_workers < 1:
        parser.error('Specify a finite nonzero length change up to 8.8 mm and at least one audit worker')
    output = args.output.resolve()
    if output.is_relative_to(REFERENCE.resolve()):
        parser.error('Write results outside the reference archive')
    try:
        output.mkdir(parents=True, exist_ok=False)
        with TemporaryDirectory(prefix='carton-cold-proof-') as cache:
            report = prepare_variant(REFERENCE, output, args.length_mm / 1000, 0., cache_dir=cache,
                                     anchor_arm=args.anchor_arm, audit_workers=args.audit_workers)
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')
    return int(not (report['individual_audit']['geometry_passed']
                    and report['individual_audit']['original_timing_passed']))


if __name__ == '__main__':
    raise SystemExit(main())
