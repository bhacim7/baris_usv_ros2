#!/usr/bin/env python3
"""
Print what the nodes logged in a recorded run: what the boat thought, second by second.

    python3 ws/tools/bag_log.py deneme_3                     every node
    python3 ws/tools/bag_log.py deneme_3 --node navigator    one node (part of its name)
    python3 ws/tools/bag_log.py deneme_3 --bad               warnings and errors only
    python3 ws/tools/bag_log.py deneme_3 --find relay        lines with this word

The boat's recordings have the log (boat.launch.py), the simulation's since 2026-12-25. The
first column is seconds from the first line. No ROS needed: also on the host.
"""

import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'dev'))
import bag_read  # noqa: E402

BAGS = os.path.join(HERE, '..', 'bags')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('bag', help="the recording's name in ws/bags, or its folder")
    ap.add_argument('--node', default='')
    ap.add_argument('--bad', action='store_true')
    ap.add_argument('--find', default='')
    args = ap.parse_args()
    folder = args.bag if os.path.isdir(args.bag) else os.path.join(BAGS, args.bag)
    files = sorted(glob.glob(os.path.join(folder, '*.mcap')))
    if not files:
        sys.exit(f'{args.bag}: no such recording')
    lines = [line for f in files for line in bag_read.log(f)]
    if not lines:
        sys.exit(f'{args.bag}: no log in it (recorded before 2026-12-25 in simulation)')
    start = min(t for t, *_ in lines)
    for t, level, node, text in lines:
        if args.node in node and args.find.lower() in text.lower() and \
                not (args.bad and level in ('DEBUG', 'INFO')):
            print(f'{t - start:7.1f}  {level:<5} {node}: {text}')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except BrokenPipeError:             # | head
        sys.exit(0)
