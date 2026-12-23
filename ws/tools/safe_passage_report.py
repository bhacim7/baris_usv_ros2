"""
Report on a recorded Task 1 (Safe Passage, RoboBoat 2027) run, against Gazebo's truth.

    python3 /ws/tools/safe_passage_report.py BAG                 # e.g. sp_s1
        [--layout 4 --level advanced]   # as given to sim.launch.py
        [--boat marine] [--svg run.svg]

What it says: when the task began and ended; the laps round the ENTRY (clockwise) and the
EXIT (counter-clockwise), measured from the buoys' true places; every red and green that
came abeam between the laps, right or wrong (usv_core.side_path.Referee: the RobotX rule, a
buoy counts when it is the closest on that side, and the 7 m rule on top); the closest the
hull came to each buoy; what the boat's map had at the end.

The laps: the ENTRY's ends when the boat has gone once round it clockwise within LAP_M; the
EXIT's began where the whole turns round it, counted back from the task's end, start (its
degrees are given; under 358 it says NOT WHOLE).
A Task 1 done twice in one bag (a badge asks for it again) is reported twice, times from
each one's start; one put aside and resumed (a rally) is one. --svg then writes run_1.svg, ...
Runs without ROS too (bags are read by tools/dev/bag_read.py), in the container or not.
"""

import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(HERE, 'dev'))
for pkg in ('usv_core', 'usv_sim'):
    path = os.path.join(WS, 'src', pkg)
    if path not in sys.path:
        sys.path.append(path)

import bag_read  # noqa: E402
import yaml  # noqa: E402
from usv_core.side_path import Referee  # noqa: E402
from usv_core.world_map import enu  # noqa: E402
from usv_sim import course as course_mod  # noqa: E402

LAP_M = 7.0                             # ring 4 m, and the GPS drift
TURN_TOL_DEG = 20.0                     # a turn this much short of whole is still the lap
HALF_LENGTH, HALF_WIDTH = 0.85, 0.39
FLOAT_M = 0.26                          # RoboBuoy: half its float frame
ANTENNA_BEHIND_M = 0.46
COLORS = {'red': '#d22', 'green': '#2a2', 'entry': '#26d', 'exit': '#026', 'off': '#333'}


def bag_file(bag):
    folder = bag if os.path.isdir(bag) else os.path.join(WS, 'bags', bag)
    files = sorted(f for f in os.listdir(folder) if f.endswith('.mcap'))
    if not files:
        sys.exit(f'no .mcap file in {folder}')
    return os.path.join(folder, files[0])


def load_course(name, layout, level):
    with open(os.path.join(WS, 'src', 'usv_sim', 'courses', name + '.yaml')) as f:
        data = yaml.safe_load(f)
    data['task1_field'] = dict(data['task1_field'])
    if layout:
        data['task1_field']['layout'] = layout
    if level:
        data['task1_field']['level'] = level
    return course_mod.load(course_mod.select(data, 'competition'))


def role_now(light):
    """Return what a beacon is, whatever the flash shows this second."""
    color = light.program[-1][0]
    if color == 'blue':
        return 'entry' if light.flash else 'exit'
    return color


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def read(path, boat, origin):
    """Return (truth [(t, x, y, yaw)], task changes [(t, name)], last map landmarks)."""
    truth, tasks, landmarks, map_origin, yaw = [], [], [], None, None
    for t, topic, data in bag_read.read(path, {'/usv/sim/navsat', '/usv/sim/imu', '/usv/map',
                                               '/usv/nav_status'}, boat):
        if topic == '/usv/sim/imu':
            yaw = bag_read.yaw(data)
        elif topic == '/usv/sim/navsat' and yaw is not None:
            e, n = enu(*bag_read.fix(data), origin['lat'], origin['lon'])
            truth.append((t, e + ANTENNA_BEHIND_M * math.cos(yaw),
                          n + ANTENNA_BEHIND_M * math.sin(yaw), yaw))
        elif topic == '/usv/nav_status':
            name = bag_read.status(data)
            if not tasks or tasks[-1][1] != name:
                tasks.append((t, name))
        elif topic == '/usv/map':
            map_origin, landmarks = bag_read.landmarks(data)
    if map_origin is not None:
        de, dn = enu(*map_origin, origin['lat'], origin['lon'])
        landmarks = [dict(lm, east=lm['east'] + de, north=lm['north'] + dn)
                     for lm in landmarks]
    return truth, tasks, landmarks


def lap_end(track, centre, clockwise):
    """Return the index where the first whole turn round centre ends, or None."""
    swept, last = 0.0, None
    for k, (_, x, y, _) in enumerate(track):
        if math.dist((x, y), centre) > LAP_M:
            swept, last = 0.0, None
            continue
        a = math.degrees(math.atan2(y - centre[1], x - centre[0]))
        if last is not None:
            swept += -wrap(a - last) if clockwise else wrap(a - last)
        last = a
        if swept >= 358.0:
            return k
    return None


def gap(pose, xy):
    """Return the distance from the hull's outline to a buoy's float (m)."""
    _, x, y, yaw = pose
    dx, dy = xy[0] - x, xy[1] - y
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    across = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return math.hypot(max(abs(along) - HALF_LENGTH, 0.0),
                      max(abs(across) - HALF_WIDTH, 0.0)) - FLOAT_M


def svg(path, buoys, parts, landmarks, wrong):
    pts = [p[1:3] for _, part, _ in parts for p in part] + [xy for _, xy in buoys]
    x0, x1 = min(p[0] for p in pts) - 4, max(p[0] for p in pts) + 4
    y0, y1 = min(p[1] for p in pts) - 4, max(p[1] for p in pts) + 4
    k = 900.0 / max(x1 - x0, y1 - y0)

    def at(p):
        return f'{(p[0] - x0) * k:.1f},{(y1 - p[1]) * k:.1f}'

    def circle(p, r, style):
        cx, cy = at(p).split(',')
        return f'<circle cx="{cx}" cy="{cy}" r="{r:.1f}" {style}/>'
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{(x1 - x0) * k:.0f}" '
           f'height="{(y1 - y0) * k:.0f}"><rect width="2000" height="2000" fill="#eef4f8"/>']
    for _, part, color in parts:
        line = ' '.join(at(p[1:3]) for p in part[::5])
        out.append(f'<polyline points="{line}" fill="none" stroke="{color}" '
                   'stroke-width="2"/>')
    for lm in landmarks:
        if lm['kind'] == 'beacon' and lm['confirmed']:
            out.append(circle((lm['east'], lm['north']), 0.25 * k,
                              'fill="none" stroke="#888"'))
    for role, xy in buoys:
        out.append(circle(xy, FLOAT_M * k, f'fill="{COLORS.get(role, "#999")}"'))
        x, y = at(xy).split(',')
        out.append(f'<text x="{float(x) + 8:.1f}" y="{y}" font-size="13">{role}</text>')
    for p in wrong:
        out.append(circle(p['pose'][1:3], 7, 'fill="none" stroke="#f0f" stroke-width="3"'))
    out.append('</svg>')
    with open(path, 'w') as f:
        f.write('\n'.join(out))
    print(f'\nplot: {path}')


def exit_laps(run, centre):
    """
    Return (index the turning round the EXIT that ends the run began at, degrees turned).

    Every whole turn of it, counted back from the end; nearly whole (TURN_TOL_DEG) is
    one: the boat counts by its GPS. thorough_s4 / s5: of two turns only the last was taken,
    of 356 degrees none, and the buoys passed in them counted as on the wrong side.
    """
    swept, last, seen = 0.0, None, []
    for k, (_, x, y, _) in enumerate(reversed(run)):
        if math.dist((x, y), centre) > LAP_M:
            break
        a = math.degrees(math.atan2(y - centre[1], x - centre[0]))
        if last is not None:
            swept -= wrap(a - last)
        last = a
        seen.append((swept, len(run) - 1 - k))
    most = max((deg for deg, _ in seen), default=0.0)
    turns = int((most + TURN_TOL_DEG) // 360.0)
    if turns < 1:
        return None, most
    goal = min(turns * 360.0 - 2.0, most)
    return next(k for deg, k in seen if deg >= goal), most


def laps(run, roles, xy):
    """Return (index the ENTRY's lap ended at, index the EXIT's began at, its degrees)."""
    entry = next((k for k, r in enumerate(roles[0]) if r == 'entry'), None)
    way_out = next((k for k, r in enumerate(roles[-1]) if r == 'exit'), None)
    k1 = lap_end(run, xy[entry], True) if entry is not None else None
    k2, turned = exit_laps(run, xy[way_out]) if way_out is not None else (None, 0.0)
    return k1, k2, turned


def whole_runs(parts, roles, xy):
    """
    Return the stretches (their numbers) of each Task 1 of the bag, one list per Task 1.

    A stretch goes on with the one before unless that one had finished (its lap round the
    EXIT), or both went round the ENTRY: then the task began again. Read as one run
    (thorough_s5 / s6, 2026-12-23), the laps between counted as passes on the wrong side.
    """
    runs, entered, finished = [], False, False
    for k, (part, now) in enumerate(zip(parts, roles)):
        k1, k2, _ = laps(part, now, xy)
        if not runs or finished or (entered and k1 is not None):
            runs.append([])
            entered = False
        runs[-1].append(k)
        entered, finished = entered or k1 is not None, k2 is not None
    return runs


def report_run(parts, part_roles, xy, label, landmarks, svg_path):
    """Print the laps, the passes and the closest of one Task 1 (its stretches, in order)."""
    run = [p for part in parts for p in part]
    roles = [r for part in part_roles for r in part]
    gaps, n = set(), 0
    for part in parts[:-1]:
        n += len(part)
        gaps.add(n)
    start = run[0][0]

    def stamp(k):
        return f'{run[k][0] - start:.0f} s'
    print('\n-- laps (true hull centre, true buoy)')
    k1, k2, turned = laps(run, roles, xy)
    print('   ENTRY clockwise: ' + (f'done at {stamp(k1)}' if k1 is not None else 'NO'))
    print('   EXIT counter-clockwise: '
          + (f'begun at {stamp(k2)}, {turned:.0f} deg' if k2 is not None else 'NO')
          + ('  NOT WHOLE' if k2 is not None and turned < 358.0 else ''))

    a, b = (k1 if k1 is not None else 0), (k2 if k2 is not None else len(run))
    referee, seen = Referee(), 0
    for k, (p, now) in enumerate(zip(run[a:b], roles[a:b]), start=a):
        if k in gaps:                         # back from the task put in between: anew
            referee._last = None
        referee.update(p[1:], [(k, xy[k], r) for k, r in enumerate(now)], at=p[0] - start)
        for note in referee.passes[seen:]:
            note['pose'] = p
        seen = len(referee.passes)
    print('\n-- passes between the laps (counted = the closest on that side)')
    for p in referee.passes:
        if p['role'] in ('red', 'green') and (p['counted'] or p['wrong']):
            print(f"   {p['at']:6.1f} s  {label[p['id']]:<14} {p['role']:<6}"
                  f"{p['side']:<10} {p['distance']:5.1f} m"
                  f"{'' if p['counted'] else '  (not counted)'}"
                  f"{'  WRONG' if p['wrong'] else ''}")
    length = sum(math.dist(run[k - 1][1:3], run[k][1:3]) for k in range(a + 1, b)
                 if k not in gaps)
    print(f'   wrong: {len(referee.wrong)} ({sum(p["counted"] for p in referee.wrong)} '
          f'counted); transit {length:.0f} m')

    print('\n-- closest to each buoy (hull outline to float, whole task; 0 = touch)')
    rows = sorted((min((gap(p, c), p[0] - start) for p in run), label[k])
                  for k, c in enumerate(xy))
    for (g, t), name in rows[:6]:
        print(f'   {name:<14} {g:5.2f} m at {t:.0f} s{"  CONTACT" if g <= 0 else ""}')

    if svg_path:
        svg(svg_path, [(roles[-1][k], c) for k, c in enumerate(xy)],
            [('find, ENTRY', run[:a + 1], '#888'), ('transit', run[a:b], '#e80'),
             ('EXIT', run[max(0, b - 1):], '#a3c')], landmarks, referee.wrong)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--course', default='roboboat_2027')
    ap.add_argument('--layout', default='')
    ap.add_argument('--level', default='')
    ap.add_argument('--boat', default=None)
    ap.add_argument('--svg', default='')
    args = ap.parse_args()

    course = load_course(args.course, args.layout, args.level)
    names = [b[0] for b in course.buoys]
    targets = [t for t in course.targets if getattr(t, 'light', None) is not None
               and course.class_names[t.class_id].startswith('beacon')]
    places = {b[0]: (b[3], b[4]) for b in course.buoys}
    label = {}
    for k, t in enumerate(targets):
        label[k] = next((n for n in names if n.startswith('task1')
                         and math.dist(places[n], (t.x, t.y)) < 0.1), f'beacon {k}')
    truth, tasks, landmarks = read(bag_file(args.bag), args.boat, course.origin)
    # Every stretch of Task 1, in order: put aside (a rally) and resumed, or done again
    # (a badge asks for it from the beginning)
    spans = [(t, tasks[k + 1][0] if k + 1 < len(tasks) else truth[-1][0])
             for k, (t, name) in enumerate(tasks) if name == 'task1']
    if not spans or not truth:
        sys.exit('no task1 (or no ground truth) in the bag')
    begin = spans[0][0]
    parts = [[p for p in truth if a <= p[0] <= b] for a, b in spans]
    spans = [s for s, part in zip(spans, parts) if part]
    parts = [part for part in parts if part]

    # What every light was at each pose (it may change as the boat comes near)
    roles = []
    for part in parts:
        roles.append([])
        for p in part:
            for t in targets:
                t.light.state(p[0] - begin, p[1:3])
            roles[-1].append([role_now(t.light) for t in targets])
    xy = [(t.x, t.y) for t in targets]

    runs = whole_runs(parts, roles, xy)
    for n, ks in enumerate(runs, start=1):
        after = next((name for t, name in tasks if t >= spans[ks[-1]][1]),
                     'nothing (stopped in task1)')
        took = sum(spans[k][1] - spans[k][0] for k in ks)
        print(('\n' if n > 1 else '') + f'== {args.bag}: task1 '
              + (f'no {n} of {len(runs)}, begun at {spans[ks[0]][0] - tasks[0][0]:.0f} s, '
                 if len(runs) > 1 else '')
              + f'{took:.0f} s by the bag clock (Gazebo time since 2026-12-08)'
              + (f' in {len(ks)} stretches (put aside between)' if len(ks) > 1 else '')
              + f'; after it: {after}')
        svg_path = args.svg
        if svg_path and len(runs) > 1:
            root, ext = os.path.splitext(svg_path)
            svg_path = f'{root}_{n}{ext}'
        report_run([parts[k] for k in ks], [roles[k] for k in ks], xy, label, landmarks,
                   svg_path)

    print("\n-- the boat's map at the end (beacons, confirmed)")
    used = set()
    for k, c in enumerate(xy):
        near = [lm for lm in landmarks if lm['kind'] == 'beacon' and lm['confirmed']
                and math.dist((lm['east'], lm['north']), c) <= 4.0]
        used.update(lm['id'] for lm in near)
        text = ', '.join(f"{lm['color'] or '?'} ({math.dist((lm['east'], lm['north']), c):.1f}"
                         f" m off, x{lm['sightings']})" for lm in near) or 'not mapped'
        print(f'   {label[k]:<14} {roles[-1][-1][k]:<6} {text}')
    extra = [lm for lm in landmarks if lm['kind'] == 'beacon' and lm['confirmed']
             and lm['id'] not in used]
    for lm in extra:
        print(f"   nothing there:  {lm['color'] or '?'} at ({lm['east']:.1f}, "
              f"{lm['north']:.1f}) x{lm['sightings']}")


if __name__ == '__main__':
    main()
