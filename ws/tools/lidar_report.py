#!/usr/bin/env python3
"""
What the 3D lidar saw in a simulated run, beside the ZED, against Gazebo's truth (a trial).

    python3 ws/tools/lidar_report.py BAG [--boat azure] [--other marine] [--layout 2]
                                         [--where ahead]   # or side, behind: the lidar's tilt

The run: sim.launch.py ... lidar:=azure record:=BAG (usv_sim.lidar_objects). For every kind of
object of the course and for the other boat, by distance: in how many of its turns the lidar
had a heap of points there (what stands behind something else counts as missed, for both), how
many points, and how far off its distance was; the same of the ZED's boxes, within its view
(boats are no class of its model).
No ROS needed.
"""

import argparse
import bisect
import json
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_passage_report as report  # noqa: E402
import bag_read  # noqa: E402
from usv_core.world_map import enu  # noqa: E402

BINS = (0, 3, 6, 10, 15, 20, 30)
LIDAR_AHEAD_M = -0.10                   # usv_sim.lidar_objects.MOUNT_M
WHERE = {'ahead': (0, 45), 'side': (45, 135), 'behind': (135, 181)}     # deg off the bow
ZED_AHEAD_M, ZED_VIEW_DEG = 0.29, 50.0
HULL_HALF = (0.591, 0.39)
FLOAT_M = 0.24                          # a RoboBuoy's face from its middle
NAMES = {'robobuoy': 'RoboBuoy', 'pole': 'gate pole', 'sphere': 'Polyform'}


def truth(path, boat, origin):
    """Return [(t, x, y, yaw)] of a boat's hull centre, by the messages' own times."""
    out, yaw = [], None
    for _, topic, data in bag_read.read(path, {'/usv/sim/navsat', '/usv/sim/imu'}, boat):
        if topic == '/usv/sim/imu':
            yaw = bag_read.yaw(data)
        elif yaw is not None:
            e, n = enu(*bag_read.fix(data), origin['lat'], origin['lon'])
            behind = report.ANTENNA_BEHIND_M
            out.append((bag_read.stamp(data), e + behind * math.cos(yaw),
                        n + behind * math.sin(yaw), yaw))
    return out


def at(track, times, t):
    """Return the pose nearest in time, None if none within 0.1 s."""
    k = bisect.bisect_left(times, t)
    best = min((p for p in track[max(0, k - 1):k + 1]), key=lambda p: abs(p[0] - t),
               default=None)
    return best if best is not None and abs(best[0] - t) < 0.1 else None


def hull_gap(xy, pose):
    """Return the distance from a point to another boat's outline."""
    _, x, y, yaw = pose
    dx, dy = xy[0] - x, xy[1] - y
    along = abs(dx * math.cos(yaw) + dy * math.sin(yaw))
    across = abs(-dx * math.sin(yaw) + dy * math.cos(yaw))
    return math.hypot(max(along - HULL_HALF[0], 0.0), max(across - HULL_HALF[1], 0.0))


class Tally:
    """What one sensor made of one kind of object at one distance."""

    def __init__(self):
        self.looks, self.errors, self.points = 0, [], []

    def text(self, with_points):
        if not self.looks:
            return f'{"-":>7}' + ' ' * (20 if with_points else 15)
        seen = 100.0 * len(self.errors) / self.looks
        if not self.errors:
            return f'{seen:6.0f}%' + ' ' * (20 if with_points else 15)
        middle = statistics.median(self.errors)
        spread = statistics.median(abs(e - middle) for e in self.errors) * 1.48
        points = f'{statistics.median(self.points):5.0f}' if with_points else ''
        return f'{seen:6.0f}%{points}{middle:+8.2f} +-{spread:4.2f}'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--boat', default='azure')
    ap.add_argument('--other', default='marine')
    ap.add_argument('--course', default='roboboat_2027')
    ap.add_argument('--layout', default='')
    ap.add_argument('--level', default='')
    ap.add_argument('--where', default='', choices=['', *WHERE])
    args = ap.parse_args()
    course = report.load_course(args.course, args.layout, args.level)
    path = report.bag_file(args.bag)
    own = truth(path, args.boat, course.origin)
    other = truth(path, args.other, course.origin)
    if not own:
        sys.exit(f'{args.boat}: no ground truth in the bag')
    own_t, other_t = [p[0] for p in own], [p[0] for p in other]
    things = []
    for name, kind, spec, x, y in course.buoys:
        radius = float(spec['diameter']) / 2.0 if 'diameter' in spec else FLOAT_M
        size = f' {100 * 2 * radius:.0f} cm' if 'diameter' in spec else ''
        things.append((NAMES.get(spec['shape'], spec['shape']) + size, (x, y), radius))

    tallies, turns, loose = {}, 0, []
    least, most = WHERE.get(args.where, (0, 181))

    def look(kind, far, sensor):
        k = bisect.bisect_right(BINS, far) - 1
        return tallies.setdefault((kind, k), {'lidar': Tally(), 'zed': Tally()})[sensor]

    def there(t):
        """Return [(kind, middle, distance to its edge from a point)] at a time."""
        out = [(kind, xy, lambda p, xy=xy, r=r: math.dist(p, xy) - r)
               for kind, xy, r in things]
        o = at(other, other_t, t) if other else None
        if o:
            out.append(('the other boat', o[1:3], lambda p: hull_gap(p, o)))
        return out

    for _, topic, data in bag_read.read(path, {'/usv/lidar/objects', '/usv/detections'},
                                        args.boat):
        if topic == '/usv/lidar/objects':
            turn = json.loads(bag_read.string(data))
            pose = at(own, own_t, turn['t'])
            if pose is None:
                continue
            turns += 1
            _, x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            eye = (x + LIDAR_AHEAD_M * c, y + LIDAR_AHEAD_M * s)
            heaps = [((x + o['x'] * c - o['y'] * s, y + o['x'] * s + o['y'] * c), o)
                     for o in turn['objects']]
            used = set()
            for kind, xy, edge in there(turn['t']):
                far = edge(eye)
                off = math.degrees(math.atan2(xy[1] - eye[1], xy[0] - eye[0]) - yaw)
                if not 0.3 < far < BINS[-1] \
                        or not least <= abs((off + 180.0) % 360.0 - 180.0) < most:
                    continue
                tally = look(kind, far, 'lidar')
                tally.looks += 1
                near = [(max(edge(p), 0.0), k) for k, (p, _) in enumerate(heaps)]
                gap, k = min(near, default=(9.0, None))
                if gap < 0.8:
                    used.add(k)
                    tally.errors.append(heaps[k][1]['near'] - far)
                    tally.points.append(heaps[k][1]['n'])
            loose.append(len(heaps) - len(used))
        else:
            t, seen = bag_read.detections(data)
            pose = at(own, own_t, t)
            if pose is None:
                continue
            _, x, y, yaw = pose
            eye = (x + ZED_AHEAD_M * math.cos(yaw), y + ZED_AHEAD_M * math.sin(yaw))
            for kind, xy, edge in there(t):
                far = edge(eye)
                way = math.degrees(yaw - math.atan2(xy[1] - eye[1], xy[0] - eye[0]))
                way = (way + 180.0) % 360.0 - 180.0             # to the right of the bow
                if not 0.3 < far < BINS[-1] or abs(way) > ZED_VIEW_DEG:
                    continue
                if kind == 'the other boat':
                    continue                 # the simulated YOLO has no class for a boat
                tally = look(kind, far, 'zed')
                tally.looks += 1
                middle = math.dist(eye, xy)
                compass = 90.0 - math.degrees(yaw) + way
                near = [abs(d['distance_m'] - middle) for d in seen
                        if math.isfinite(d['distance_m']) and abs(d['distance_m'] - middle)
                        < 1.0 + 0.3 * middle
                        and abs((d['bearing_deg'] - compass + 180.0) % 360.0 - 180.0) < 10.0]
                if near:
                    off = min(near)
                    sign = next(1 if d['distance_m'] > middle else -1 for d in seen
                                if abs(abs(d['distance_m'] - middle) - off) < 1e-9)
                    tally.errors.append(sign * off)
    if not turns:
        sys.exit('no /lidar/objects in the bag: was it run with lidar:=' + args.boat + '?')
    print(f'{turns} turns of the lidar ({turns / 10.0:.0f} s)' + (
        f', only what was {args.where} of it (the ZED: all it saw)' if args.where else
        f'; {statistics.mean(loose):.1f} heaps a turn that are none of these (marina, moored '
        'vessels, shore, a buoy in two pieces)'))
    print(f'{"":18}{"distance":>9}   | lidar: seen points  off by (m)   | ZED: seen   off by (m)')
    for kind, k in sorted(tallies):
        both = tallies[kind, k]
        if both['lidar'].looks + both['zed'].looks < 20:
            continue
        print(f'{kind:18}{BINS[k]:4}-{BINS[k + 1]:<3}m  |{both["lidar"].text(True)}  |'
              f'{both["zed"].text(False)}')


if __name__ == '__main__':
    main()
