"""
Run Task 1 (usv_core.safe_passage_task) again on a recorded run's inputs, open loop.

The task gets the bag's fix, heading, speed, map and camera frames as the navigator got them
(its commands go nowhere: the boat in the bag does what it did), and every few seconds the
script prints what the task thinks: phase, goal, the point it explores to, the plan, and each
beacon it knows with the true buoy it is (nearest after the GPS error is taken out).

    python3 ws/tools/dev/passage_replay.py BAG [--layout N --level L] [--from S --to S
        --every S]

Times are seconds from the start of task1. Runs on the host too.
"""

import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
import bag_read  # noqa: E402
import replay  # noqa: E402

replay._import_usv()                  # the packages on the path; cv2 / numpy stand-ins
import safe_passage_report as report  # noqa: E402
from usv_core.nav_config import NavConfig  # noqa: E402
from usv_core.roboboat_run import RunContext  # noqa: E402
from usv_core.safe_passage_task import SafePassage, SafePassageConfig  # noqa: E402
from usv_core.world_map import enu  # noqa: E402

TOPICS = {'/usv/fix', '/usv/heading', '/usv/speed', '/usv/map', '/usv/nav_status',
          '/usv/detections', '/usv/sim/navsat'}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('bag')
    ap.add_argument('--layout', default='')
    ap.add_argument('--level', default='')
    ap.add_argument('--hint', default='11,0')
    ap.add_argument('--from', dest='t0', type=float, default=0.0)
    ap.add_argument('--to', dest='t1', type=float, default=1e9)
    ap.add_argument('--every', type=float, default=2.0)
    args = ap.parse_args()

    course = report.load_course('roboboat_2027', args.layout, args.level)
    origin = course.origin
    truth = [(b[0][6:], (b[3], b[4])) for b in course.buoys if b[0].startswith('task1')]
    hint = tuple(float(v) for v in args.hint.split(',')) if args.hint else None
    ctx = RunContext(now=0.0, memory={})
    task = SafePassage(NavConfig(), SafePassageConfig(entry_hint=hint),
                       log=lambda m: print(f'   log {ctx.now - start:6.1f} {m}'))
    fix = heading = map_origin = None
    speed, landmarks, frame, frame_t = 0.0, [], [], 0.0
    start, true_xy, next_step, next_print = None, (0.0, 0.0), 0.0, 0.0
    for t, topic, data in bag_read.read(report.bag_file(args.bag), TOPICS):
        if topic == '/usv/heading':
            heading = bag_read.float32(data)
        elif topic == '/usv/speed':
            speed = bag_read.float32(data)
        elif topic == '/usv/fix':
            fix = bag_read.fix(data)
        elif topic == '/usv/sim/navsat':
            true_xy = enu(*bag_read.fix(data), origin['lat'], origin['lon'])
        elif topic == '/usv/map':
            map_origin, landmarks = bag_read.landmarks(data)
            ctx.map_drift = bag_read.map_drift(data)
        elif topic == '/usv/detections':
            frame_t, frame = bag_read.detections(data)
        elif topic == '/usv/nav_status':
            name = bag_read.status(data)
            if name == 'task1' and start is None:
                start = t
            if start is not None and name != 'task1':
                break
        if start is None or map_origin is None or fix is None or heading is None \
                or t < next_step:
            continue
        next_step = t + 0.04
        ctx.now, (ctx.lat, ctx.lon), ctx.heading, ctx.speed = t, fix, heading, speed
        ctx.landmarks, ctx.detections, ctx.detections_time = landmarks, frame, frame_t
        ctx.map_origin = map_origin
        ctx.boat_xy = enu(*fix, *map_origin)
        if task.phase is None:
            task.start(ctx)
        task.step(ctx)
        if not (args.t0 <= t - start <= args.t1) or t < next_print:
            continue
        next_print = t + args.every
        # Map frame -> course frame, the GPS error now taken out
        shift = enu(*map_origin, origin['lat'], origin['lon'])
        err = (ctx.boat_xy[0] + shift[0] - true_xy[0], ctx.boat_xy[1] + shift[1] - true_xy[1])

        def name(p):
            q = (p[0] + shift[0] - err[0], p[1] + shift[1] - err[1])
            n, xy = min(truth, key=lambda b: math.dist(b[1], q))
            return f'{n}~{math.dist(xy, q):.1f}'
        side = task.side
        goal = name(side.goal) if side.goal else '-'
        look = name(task.look_at) if task.look_at else '-'
        print(f'{t - start:6.1f} {task.phase:<8} true ({true_xy[0]:.1f}, {true_xy[1]:.1f}) '
              f'hdg {heading:.0f} v {speed:.1f} gps err ({err[0]:+.1f}, {err[1]:+.1f}) '
              f'goal {goal} ring {side.ring_m} look {look} level '
              f'{side.result.get("level")} pivot {side.pivot is not None}')
        print('        ' + ', '.join(f'{b.role} {name(task._at(b))}'
                                     for b in task.view.buoys))


if __name__ == '__main__':
    main()
