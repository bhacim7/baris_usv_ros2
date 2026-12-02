"""
Report on the rallies (RoboBoat 2027 Task 5 Core) of a recorded run, against Gazebo's truth.

    python3 /ws/tools/rally_report.py BAG [--point LAT,LON ...] [--boat marine]

What it says: the run's tasks in order (from /usv/nav_status: a rally between two others is a
task put aside and resumed); for each rally, how long the boat took to get there, how far
from the point it stayed while holding and what came after. The point: --point (as given in
the request, in order), else where the boat held. "There": within 2 m (mission_tasks.HOLD_M).
Runs without ROS too.
"""

import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_passage_report as report  # noqa: E402
from usv_core.world_map import enu  # noqa: E402

THERE_M = 2.0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--point', action='append', default=[])
    ap.add_argument('--course', default='roboboat_2027')
    ap.add_argument('--boat', default=None)
    args = ap.parse_args()

    course = report.load_course(args.course, '', '')
    truth, tasks, _ = report.read(report.bag_file(args.bag), args.boat, course.origin)
    if not truth or not tasks:
        sys.exit('no ground truth or no /usv/nav_status in the bag')
    t0 = tasks[0][0]
    print(f'== {args.bag}: the tasks in order')
    for k, (t, name) in enumerate(tasks):
        end = tasks[k + 1][0] if k + 1 < len(tasks) else truth[-1][0]
        print(f'   {t - t0:7.1f} s  {name:<12} {end - t:6.1f} s')

    points = [enu(*(float(v) for v in p.split(',')), course.origin['lat'],
                  course.origin['lon']) for p in args.point]
    rallies = [(k, t) for k, (t, name) in enumerate(tasks) if name == 'rally']
    for n, (k, t) in enumerate(rallies):
        end = tasks[k + 1][0] if k + 1 < len(tasks) else truth[-1][0]
        run = [p for p in truth if t <= p[0] <= end]
        if not run:
            continue
        if n < len(points):
            point, given = points[n], 'given'
        else:
            tail = run[len(run) * 2 // 3:]
            point = (sum(p[1] for p in tail) / len(tail), sum(p[2] for p in tail) / len(tail))
            given = 'where it held'
        there = next((p for p in run if math.dist(p[1:3], point) <= THERE_M), None)
        after = tasks[k + 1][1] if k + 1 < len(tasks) else 'nothing'
        before = tasks[k - 1][1] if k > 0 else 'nothing'
        print(f'\n-- rally {n + 1} at {t - t0:.0f} s (point: {given}); put aside: {before}, '
              f'after it: {after}')
        print(f'   from {math.dist(run[0][1:3], point):.1f} m away')
        if there is None:
            print(f'   never within {THERE_M} m; closest '
                  f'{min(math.dist(p[1:3], point) for p in run):.1f} m')
            continue
        hold = [p for p in run if p[0] >= there[0]]
        print(f'   there after {there[0] - t:.0f} s; held {end - there[0]:.0f} s, '
              f'at most {max(math.dist(p[1:3], point) for p in hold):.1f} m off the point')


if __name__ == '__main__':
    main()
