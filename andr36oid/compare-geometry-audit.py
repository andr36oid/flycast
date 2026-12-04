#!/usr/bin/env python3
"""Compare SH4GeometryRegion=2 and =3 audit logs from the same saved scene."""

import argparse
from pathlib import Path
import re


CHECKPOINT = re.compile(r'SH4 geometry audit (\d+) pc=([0-9a-f]{8}) cycles=(-?\d+) state=([0-9a-f]{16})')


def trace(path):
    checkpoints = [match.groups() for match in CHECKPOINT.finditer(path.read_text())]
    if not checkpoints:
        raise ValueError(f'No geometry audit checkpoints in {path}')
    if [int(checkpoint[0]) for checkpoint in checkpoints] != list(range(1, len(checkpoints) + 1)):
        raise ValueError(f'Incomplete or interleaved geometry audit log in {path}')
    return checkpoints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('block_log', type=Path)
    parser.add_argument('region_log', type=Path)
    args = parser.parse_args()

    try:
        block = trace(args.block_log)
        region = trace(args.region_log)
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')

    for expected, actual in zip(block, region):
        if actual != expected:
            parser.exit(1, f'Checkpoint {expected[0]} differs.\n'
                        f'Block PC {expected[1]}, budget {expected[2]}, state {expected[3]}\n'
                        f'Region PC {actual[1]}, budget {actual[2]}, state {actual[3]}\n')
    if len(block) != len(region):
        parser.exit(1, f'Checkpoint counts differ: block {len(block)}, region {len(region)}.\n')
    print(f'Matched {len(block)} geometry checkpoints by PC, cycle budget and guest-state fingerprint.')


if __name__ == '__main__':
    main()
