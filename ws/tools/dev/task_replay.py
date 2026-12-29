"""
Run one 2027 task (marina or Task 2) again on a recorded run's inputs, open loop; ROS-free.

The task gets the bag's fix, heading, speed, map, camera frames and the other boat's
position as the navigator got them, and prints its log lines and how it ended. Open loop:
the boat in the bag goes where it went, so this shows what today's code decides at the
same place and time, not where the boat would go next. With the code that ran, it ends at
the same second as the run (thorough_s5: all four marinas).

    cd ~/usv_ros2/ws/tools
    PY=python3 (host: ~/gcs-venv/bin/python with PYTHONPATH=<a dir with cv2.py, yaml>;
                usv_core imports cv2 and yaml, the replay needs neither: a cv2.py stub and
                a link to /usr/lib/python3/dist-packages/yaml do)

    $PY dev/task_replay.py marina BAG BOAT T0 T1
        the marina task started at T0 (the bag's seconds, as fleet_report prints them),
        stepped until it ends or T1: its log, the bays it sees, its result
    $PY dev/task_replay.py sprint BAG BOAT T0 T1 [--trace W0 W1]
        Task 2 started at T0 while the boat's nav_status says task2; --trace prints every
        3 s between W0 and W1 the phase, the boat, the way out's end, the START, the
        camera's shift, the path (in the course frame, as the reports)
    $PY dev/task_replay.py frames BAG BOAT T0-T1 [T0-T1 ...]
        the marina's colours as each camera frame shows the three bays together
        (MarinaTask._frame_row), counted per window, beside the map's colours

Written 2026-12-20/21 (thorough_s3 to s5). Memory starts empty: a task the run had done
before (memory marina_docked, found places) may decide otherwise than the run did.
"""

import collections
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE),
                os.path.join(os.path.dirname(os.path.dirname(HERE)), 'src', 'usv_core')]

import bag_read  # noqa: E402
import safe_passage_report as report  # noqa: E402
from usv_core import marina_model  # noqa: E402
from usv_core.marina_task import MarinaTask  # noqa: E402
from usv_core.nav_config import NavConfig  # noqa: E402
from usv_core.roboboat_navigator import RoboBoatNavigator  # noqa: E402
from usv_core.roboboat_run import RunContext  # noqa: E402
from usv_core.sprint_task import SprintConfig, SprintTask  # noqa: E402
from usv_core.world_map import enu, latlon  # noqa: E402

TOPICS = {'/usv/fix', '/usv/heading', '/usv/map', '/usv/detections', '/usv/nav_status',
          '/usv/peers', '/usv/speed'}


def bag_path(name):
    return report.bag_file(name if os.path.sep in name else
                           os.path.join(os.path.dirname(HERE), '..', 'bags', name))


def frames(bag, boat):
    """Yield (t, ctx, nav_status) at every camera frame, ctx filled as the navigator's."""
    nav = RoboBoatNavigator(log=lambda m: None, mission_started=True, manual=False)
    ctx = RunContext(now=0.0, memory={})
    ctx.peers = []
    fix, heading, status, origin = None, 0.0, '', None
    for t, topic, data in bag_read.read(bag, TOPICS, boat):
        if topic == '/usv/nav_status':
            status = bag_read.status(data)
        elif topic == '/usv/fix':
            fix = bag_read.fix(data)
        elif topic == '/usv/heading':
            heading = bag_read.float32(data)
        elif topic == '/usv/speed':
            ctx.speed = bag_read.float32(data)
        elif topic == '/usv/map':
            origin, ctx.landmarks = bag_read.landmarks(data)
            ctx.map_origin = origin
            ctx.map_drift = bag_read.map_drift(data)
        elif topic == '/usv/peers':
            c = bag_read._Cdr(data)
            c.header()
            number, name = c.u8(), c.string()
            c.string()                                    # the link
            lat, lon = c.f64(), c.f64()
            nav.hear_peer({'name': name, 'number': number, 'lat': lat, 'lon': lon,
                           'task': '', 'heard': t, 'found': {}})
        else:
            ctx.detections_time, ctx.detections = bag_read.detections(data)
            if fix is None or origin is None:
                continue
            ctx.now, ctx.heading = t, heading
            ctx.boat_xy = enu(fix[0], fix[1], *origin)
            ctx.lat, ctx.lon = fix
            ctx.peers = [{'name': p['name'], 'number': p['number'], 'age_s': t - p['heard'],
                          'vel': p['vel'],
                          'xy': enu(p['lat'], p['lon'], *origin) if p.get('ref') else None}
                         for p in nav.peers.values()]
            if 'start_xy' not in ctx.memory:
                ctx.memory.update(start_xy=ctx.boat_xy, start_heading=heading)
            yield t, ctx, status


def run_marina(bag, boat, t0, t1):
    task, started = None, False
    for t, ctx, _ in frames(bag, boat):
        if t < t0:
            continue
        if not started:
            task = MarinaTask(NavConfig(), log=lambda m, c=ctx: print('  LOG', round(c.now, 1), m))
            task.start(ctx)
            started = True
        state, _ = task.step(ctx)
        if state != 'RUNNING' or t > t1:
            v = task.view
            print(round(t, 1), task.phase, state, 'bays',
                  v and [(b.number, b.indicator, b.occupied) for b in v.bays], task.result)
            return


def run_sprint(bag, boat, t0, t1, trace=None):
    origin = report.load_course('roboboat_2027', '', '').origin
    task, started, next_at, said = None, False, 0.0, False
    for t, ctx, status in frames(bag, boat):
        if status != 'task2' or t < t0 or t > t1:
            continue
        if not started:
            task = SprintTask(NavConfig(), SprintConfig(),
                              log=lambda m, c=ctx: print('  LOG', round(c.now, 1), m))
            task.start(ctx)
            started = True
        state, cmd = task.step(ctx)
        if state != 'RUNNING' and not said:
            said = True
            print('TASK', state, 'at', round(t, 1), task.result)
            if trace is None or t > trace[1]:
                return
        if trace and trace[0] <= t <= trace[1] and t >= next_at:
            next_at = t + 3.0

            def c(xy):
                return xy and tuple(round(v, 1) for v in
                                    enu(*latlon(xy[0], xy[1], *ctx.map_origin),
                                        origin['lat'], origin['lon']))
            print(round(t, 1), task.phase, 'boat', c(ctx.boat_xy), 'out', c(task.out_xy),
                  'start', c(task.start_xy), 'shift', [round(v, 1) for v in task.shift],
                  'path', task.side.path is not None and len(task.side.path),
                  'cmd', cmd and tuple(round(v) for v in cmd))


def count_frames(bag, boat, windows):
    task = MarinaTask(NavConfig())
    tally = collections.defaultdict(collections.Counter)
    seen_map = {}
    view = None
    started = False
    for t, ctx, _ in frames(bag, boat):
        w = next((w for w in windows if w[0] <= t <= w[1]), None)
        if w is None:
            continue
        if not started:
            task.start(ctx)
            started = True
        task.placer.update(ctx)
        view = marina_model.view(task._landmarks(ctx), ctx.boat_xy) or view
        if view is None:
            tally[w]['no view'] += 1
            continue
        row = task._frame_row(ctx, view)
        tally[w][tuple(row) if row else 'no three bays'] += 1
        seen_map[w] = [b.indicator or '-' for b in view.bays]
    for w in windows:
        print(w, 'map', seen_map.get(w), 'frames', tally[w].most_common(6))


def main(argv):
    if len(argv) < 4:
        sys.exit(__doc__)
    what, bag, boat = argv[0], bag_path(argv[1]), argv[2]
    if what == 'marina':
        run_marina(bag, boat, float(argv[3]), float(argv[4]))
    elif what == 'sprint':
        trace = None
        if '--trace' in argv:
            k = argv.index('--trace')
            trace = (float(argv[k + 1]), float(argv[k + 2]))
        run_sprint(bag, boat, float(argv[3]), float(argv[4]), trace)
    elif what == 'frames':
        count_frames(bag, boat, [tuple(map(float, w.split('-'))) for w in argv[3:]])
    else:
        sys.exit(__doc__)


if __name__ == '__main__':
    main(sys.argv[1:])
