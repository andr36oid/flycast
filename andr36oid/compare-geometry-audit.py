#!/usr/bin/env python3
"""Compare SH4 audit replays of the same saved scene."""

import argparse
from pathlib import Path
import re


GEOMETRY_CHECKPOINT = re.compile(r'SH4 geometry audit (\d+) pc=([0-9a-f]{8}) cycles=(-?\d+) state=([0-9a-f]{16})')
PAIR_CHECKPOINT = re.compile(r'SH4 forward pair audit (\d+) pc=([0-9a-f]{8}) cycles=(-?\d+) state=([0-9a-f]{16}) paired=([01])')


def trace(path, pattern):
    checkpoints = [match.groups() for match in pattern.finditer(path.read_text())]
    if not checkpoints:
        raise ValueError(f'No SH4 audit checkpoints in {path}')
    if [int(checkpoint[0]) for checkpoint in checkpoints] != list(range(1, len(checkpoints) + 1)):
        raise ValueError(f'Incomplete or interleaved SH4 audit log in {path}')
    return checkpoints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--forward-pairs', action='store_true', help='Compare Sh4ForwardPairs=2 and =3 instead of the geometry modes')
    parser.add_argument('block_log', type=Path)
    parser.add_argument('optimized_log', type=Path)
    args = parser.parse_args()

    pattern = PAIR_CHECKPOINT if args.forward_pairs else GEOMETRY_CHECKPOINT
    try:
        block = trace(args.block_log, pattern)
        optimized = trace(args.optimized_log, pattern)
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')

    for expected, actual in zip(block, optimized):
        if actual[:4] != expected[:4]:
            parser.exit(1, f'Checkpoint {expected[0]} differs.\n'
                        f'Block PC {expected[1]}, budget {expected[2]}, state {expected[3]}\n'
                        f'Optimized PC {actual[1]}, budget {actual[2]}, state {actual[3]}\n')
    if len(block) != len(optimized):
        parser.exit(1, f'Checkpoint counts differ: block {len(block)}, optimized {len(optimized)}.\n')
    name = 'geometry'
    if args.forward_pairs:
        if len(block) != 1024:
            parser.exit(1, f'Expected 1024 forward-pair checkpoints, found {len(block)}.\n')
        if any(row[4] != '0' for row in block):
            parser.exit(1, 'The ordinary block compiler reported a paired entry.\n')
        paired = [row for row in optimized if row[4] == '1']
        if not paired or any(int(row[2]) < 0 for row in paired):
            parser.exit(1, 'The optimized compiler missed the paired path or used it with a negative budget.\n')
        print(f'{len(paired)} of {len(block)} block entries bypassed a successor budget test.')
        name = 'forward-pair'
    print(f'Matched {len(block)} {name} checkpoints by PC, cycle budget and guest-state fingerprint.')


if __name__ == '__main__':
    main()
