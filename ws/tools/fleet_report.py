"""
Report on a two-boat run (RoboBoat 2027 step 11b), against Gazebo's truth.

    python3 /ws/tools/fleet_report.py BAG [--boats azure,marine] [--layout 2 --level core]
                                         # the Task 1 field as given to sim.launch.py

What it says: each boat's tasks in order with their times (from its nav_status; WAIT_PEER =
waiting for the other boat); when the first boat left task1 for good and when the second
started (the delay is the boat-to-boat message: telemetry kd, then the navigator's next
cycle); how close the two hulls' centres came once the first boat had left the start (side
by side there), when and doing what; and every touch of a course object by either boat,
the whole run long, with the task it was doing (fleet_s1: Marine's rally ran into a Task 1
beacon, which the Task 1 report, looking at Task 1 only, did not show). Each task's own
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
LEFT_M = 8.0                      # the first boat this far from its start: it has left
HULL_HALF = (0.591, 0.39)         # the real hull (1.182 x 0.78 m), as marina_report
# Hull outline this near an object's edge: a touch. Measured on fleet_s1: Marine held
# against task1_green_c at 0.15 m (thrust on, speed 0 for 16 s), Azure's speed fell from
# 1.3 to 1.0 m/s passing task1_exit at 0.07 m; rally_s1 passed task1_entry at 0.20 m at
# full speed. Gazebo's hull (pontoons, cross bar) reaches a little past this outline
TOUCH_M = 0.15
ROBOBUOY_M = 0.24                 # a RoboBuoy's float: a 19 in square, half its side


def task_at(tasks, t):
    """Return the task a boat was doing at time t."""
    name = tasks[0][1]
    for start, task in tasks:
        if start > t:
            break
        name = task
    return name


def touch_gap(pose, xy, radius):
    """Return the distance from the real hull's outline to an object's edge (m)."""
    _, x, y, yaw = pose
    dx, dy = xy[0] - x, xy[1] - y
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    across = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return math.hypot(max(abs(along) - HULL_HALF[0], 0.0),
                      max(abs(across) - HULL_HALF[1], 0.0)) - radius


def touches(truth, tasks, objects, t0):
    """Print each touch of an object: when, what, how long, during which task."""
    found, now = [], {}
    for pose in truth:
        t, x, y, _ = pose
        hit = set()
        for name, xy, radius in objects:
            if abs(xy[0] - x) < 3.0 and abs(xy[1] - y) < 3.0 and \
                    touch_gap(pose, xy, radius) <= TOUCH_M:
                hit.add(name)
                if name not in now:
                    now[name] = [t, t]
                    found.append((name, now[name]))
                now[name][1] = t
        for name in [n for n in now if n not in hit]:
            del now[name]
    for name, (a, b) in found:
        print(f'  {a - t0:7.1f} s  {name:<16} {b - a:5.1f} s  ({task_at(tasks, a)})  TOUCH')
    if not found:
        print('  none')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--boats', default='azure,marine')
    ap.add_argument('--course', default='roboboat_2027')
    # fleet_s7: a random field read as the Primer's showed touches of buoys not there
    ap.add_argument('--layout', default='')
    ap.add_argument('--level', default='')
    args = ap.parse_args()

    course = report.load_course(args.course, args.layout, args.level)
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
        home = a[0][1:3]
        left = next((p[0] for p in a if math.dist(p[1:3], home) > LEFT_M), a[-1][0])
        times = [p[0] for p in a]
        start_gap = math.dist(a[0][1:3], b[0][1:3])
        print(f'  at the start {start_gap:.1f} m (side by side); from {left - t0:.1f} s, when '
              f'{first} had left:')
        best, near = None, False
        for t, x, y, _ in b:
            if t < left:
                continue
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

    objects = [(b[0], (b[3], b[4]), float(b[2]['diameter']) / 2.0 if 'diameter' in b[2]
                else ROBOBUOY_M) for b in course.buoys]
    for boat, (truth, tasks) in runs.items():
        print(f'== {boat}: touching a course object (real hull, the whole run)')
        touches(truth, tasks, objects, t0)


if __name__ == '__main__':
    main()
