"""
Report on a two-boat run (RoboBoat 2027 step 11b), against Gazebo's truth.

    python3 /ws/tools/fleet_report.py BAG [--boats azure,marine]

What it says: each boat's tasks in order with their times (from its nav_status; WAIT_PEER =
waiting for the other boat); when the first boat left task1 for good and when the second
started (the delay is the boat-to-boat message: telemetry kd, then the navigator's next
cycle); and how close the two hulls' centres came, when and doing what. Each task's own
report: safe_passage_report.py / marina_report.py / rally_report.py with --boat. Runs
without ROS too.
"""

import argparse
import bisect
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_passage_report as report  # noqa: E402

CLOSE_M = 6.0                     # say each time the boats came closer than this


def task_at(tasks, t):
    """Return the task a boat was doing at time t."""
    name = tasks[0][1]
    for start, task in tasks:
        if start > t:
            break
        name = task
    return name


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--boats', default='azure,marine')
    ap.add_argument('--course', default='roboboat_2027')
    args = ap.parse_args()

    course = report.load_course(args.course, '', '')
    path = report.bag_file(args.bag)
    boats = [b.strip() for b in args.boats.split(',') if b.strip()]
    runs = {}
    for boat in boats:
        truth, tasks, _ = report.read(path, boat, course.origin)
        if not truth or not tasks:
            sys.exit(f'{boat}: no ground truth or no nav_status in the bag')
        runs[boat] = (truth, tasks)
    t0 = min(tasks[0][0] for _, tasks in runs.values())

    for boat, (_, tasks) in runs.items():
        print(f'== {boat}: the tasks in order')
        for k, (start, name) in enumerate(tasks):
            end = tasks[k + 1][0] if k + 1 < len(tasks) else None
            took = f'{end - start:6.1f} s' if end is not None else '   (end)'
            print(f'  {start - t0:7.1f} s  {name:<12} {took}')

    if len(boats) >= 2:
        first, second = boats[0], boats[1]
        ftasks, stasks = runs[first][1], runs[second][1]
        left = [ftasks[k + 1][0] for k in range(len(ftasks) - 1)
                if ftasks[k][1] == 'task1' and ftasks[k + 1][1] != 'rally']
        waited = [stasks[k + 1] for k in range(len(stasks) - 1)
                  if stasks[k][1] == 'WAIT_PEER']
        print('== the message')
        if not left:
            print(f'  {first} never finished task1')
        else:
            print(f'  {first} left task1 at {left[-1] - t0:.1f} s')
        if not waited:
            print(f'  {second} never left WAIT_PEER (or did not wait)')
        else:
            t, name = waited[0]
            delay = f' ({t - left[-1]:.1f} s later)' if left else ''
            print(f'  {second} started {name} at {t - t0:.1f} s{delay}')

        print('== how close the boats came (hull centres)')
        a, b = runs[first][0], runs[second][0]
        times = [p[0] for p in a]
        best, near = None, False
        for t, x, y, _ in b:
            k = bisect.bisect_left(times, t)
            if k >= len(a) or (k > 0 and t - times[k - 1] < times[k] - t):
                k -= 1
            if k < 0 or abs(times[k] - t) > 0.5:
                continue
            d = math.dist((x, y), a[k][1:3])
            if best is None or d < best[0]:
                best = (d, t)
            if d < CLOSE_M and not near:
                print(f'  {t - t0:7.1f} s  {d:4.1f} m  ({first} {task_at(ftasks, t)}, '
                      f'{second} {task_at(stasks, t)})')
            near = d < CLOSE_M
        if best is not None:
            d, t = best
            print(f'  closest {d:.1f} m at {t - t0:.1f} s ({first} {task_at(ftasks, t)}, '
                  f'{second} {task_at(stasks, t)})')


if __name__ == '__main__':
    main()
