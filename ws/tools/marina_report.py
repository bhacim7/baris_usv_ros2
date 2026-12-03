"""
Report on a recorded Task 3 (marina, RoboBoat 2027) run, against Gazebo's truth.

    python3 /ws/tools/marina_report.py BAG          # e.g. mr2_s1
        [--boat marine]

What it says: when the marina task began and ended; every time the hull went into a bay
(which, how deep: the bow's distance to the deck; how far off the bay's centre line; how
long); the closest the hull (its real size, 1.18 x 0.78 m) came to the dock's fingers and
deck. A bay is "entered" while the hull's centre is between two fingers and inside their
ends. The dock's place comes from the course file (usv_sim/marina.py's sizes).
Runs without ROS too, in the container or not.
"""

import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import safe_passage_report as report  # noqa: E402
from usv_sim import marina  # noqa: E402

HULL = (1.182 / 2.0, 0.78 / 2.0)
FINGER_M = marina.FINGER * marina.CUBE
PITCH_M = 4 * marina.CUBE
HALF_BAY_M = PITCH_M / 2.0 - marina.CUBE / 2.0


def dock_frame(course):
    """Return (middle of the deck's bay-side edge, out into the bays, along to bay 1)."""
    m = next(m for m in course.models if m.name.startswith('marina_'))
    out = (math.cos(m.yaw), math.sin(m.yaw))
    return (m.x, m.y), out, (out[1], -out[0])


def local(p, frame):
    (x0, y0), out, along = frame
    d = (p[0] - x0, p[1] - y0)
    return (d[0] * along[0] + d[1] * along[1], d[0] * out[0] + d[1] * out[1])


def boxes():
    """Return the dock's parts in the dock frame as (along0, out0, along1, out1)."""
    c = marina.CUBE
    parts = [((k - 6) * c - c / 2.0, 0.0, (k - 6) * c + c / 2.0, FINGER_M)
             for k in (0, 4, 8, 12)]
    return parts + [(-6.5 * c, -marina.DECK[1] * c, 6.5 * c, 0.0)]


def gap(centre, yaw, frame, box):
    """Return the distance from the hull's outline to a dock part (0 = touching)."""
    _, out, along = frame
    fwd = (math.cos(yaw), math.sin(yaw))
    f = (fwd[0] * along[0] + fwd[1] * along[1], fwd[0] * out[0] + fwd[1] * out[1])
    r = (f[1], -f[0])
    c = local(centre, frame)
    corners = [(c[0] + a * HULL[0] * f[0] + b * HULL[1] * r[0],
                c[1] + a * HULL[0] * f[1] + b * HULL[1] * r[1])
               for a in (-1, 1) for b in (-1, 1)]
    a0, o0, a1, o1 = box
    if any(a0 <= x <= a1 and o0 <= y <= o1 for x, y in corners):
        return 0.0
    edges = [(a0 + t * (a1 - a0), o) for o in (o0, o1) for t in (0.0, 0.25, 0.5, 0.75, 1.0)]
    edges += [(a, o0 + t * (o1 - o0)) for a in (a0, a1) for t in (0.25, 0.5, 0.75)]
    for p in edges:
        d = (p[0] - c[0], p[1] - c[1])
        if abs(d[0] * f[0] + d[1] * f[1]) <= HULL[0] and \
                abs(d[0] * r[0] + d[1] * r[1]) <= HULL[1]:
            return 0.0
    return min(math.hypot(max(a0 - x, 0.0, x - a1), max(o0 - y, 0.0, y - o1))
               for x, y in corners)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--course', default='roboboat_2027')
    ap.add_argument('--boat', default=None)
    args = ap.parse_args()

    course = report.load_course(args.course, '', '')
    frame = dock_frame(course)
    truth, tasks, _ = report.read(report.bag_file(args.bag), args.boat, course.origin)
    # A marina put aside (a rally) and resumed is several stretches: all of them count
    stretches = [(t, tasks[k + 1][0] if k + 1 < len(tasks) else truth[-1][0])
                 for k, (t, name) in enumerate(tasks) if name == 'marina']
    if not stretches or not truth:
        sys.exit('no marina task (or no ground truth) in the bag')
    start, end = stretches[0][0], stretches[-1][1]
    run = [p for p in truth if any(a <= p[0] <= b for a, b in stretches)]
    after = next((n for t, n in tasks if t >= end), 'nothing (stopped in marina)')
    took = sum(b - a for a, b in stretches)
    parts = f' in {len(stretches)} stretches (put aside between)' if len(stretches) > 1 else ''
    print(f'== {args.bag}: marina task {took:.0f} s by the wall clock{parts}; after it: '
          f'{after}')

    print('\n-- in a bay (hull centre between two fingers, inside their ends)')
    stays, now = [], None
    for t, x, y, yaw in run:
        a, o = local((x, y), frame)
        bay = 2 - round(a / PITCH_M)
        inside = 1 <= bay <= 3 and abs(a - (2 - bay) * PITCH_M) <= HALF_BAY_M \
            and o < FINGER_M
        if inside:
            if now is None or now['bay'] != bay:
                now = {'bay': bay, 'from': t, 'off': [], 'bow': []}
                stays.append(now)
            now['to'] = t
            now['off'].append(a - (2 - bay) * PITCH_M)
            heading_out = math.cos(yaw) * frame[1][0] + math.sin(yaw) * frame[1][1]
            now['bow'].append(o - HULL[0] * (-heading_out))
        else:
            now = None
    for s in stays:
        off = s['off']
        print(f"   {s['from'] - start:6.1f} s  bay {s['bay']}  {s['to'] - s['from']:5.1f} s  "
              f"bow to deck closest {min(s['bow']):.2f} m  off the centre line "
              f"{min(off):+.2f} .. {max(off):+.2f} m")
    if not stays:
        print('   never in a bay')

    print('\n-- closest to the dock (hull outline, real size; 0 = touch)')
    rows = []
    for k, box in enumerate(boxes()):
        name = 'deck' if k == 4 else f'finger {k + 1}'
        g, t = min((gap((x, y), yaw, frame, box), t) for t, x, y, yaw in run)
        rows.append((g, t, name))
    for g, t, name in sorted(rows)[:3]:
        print(f'   {name:<9} {g:5.2f} m at {t - start:.0f} s{"  CONTACT" if g <= 0.0 else ""}')


if __name__ == '__main__':
    main()
