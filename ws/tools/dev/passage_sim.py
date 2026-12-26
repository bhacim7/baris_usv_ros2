"""
Task 1 (Safe Passage) on a rough boat, many runs in parallel: how often it goes wrong.

What is simulated, roughly: the boat (speed and turn rate from the PWM, with lag), the GPS
(Gauss-Markov drift, sigma and tau as given, 2 Hz, 0.15 m jitter), a heading that lags
0.25 s, a camera at 15 fps (110 deg, 18 m, misses with range, 2 % wrong classes, depth
noise, no depth now and then, boxes at the image's edge), the lights (flashing 1 s / 1 s
with a random phase) and the real world map (usv_core.world_map, mapper.yaml's settings,
D8 on as in the 2027 mission). The field: usv_sim/task1_field.py, 30 x 22 m, seed = run
number (0 = the Primer layout), the levels' changes when the boat is near the middle.
Judged by side_path.Referee on the true hull centre (passes during the transit only), the
hull's distance to each float, the laps round the true ENTRY and EXIT.

    python3 ws/tools/dev/passage_sim.py RUNS SIGMA LEVEL [LEVEL ...]  # e.g. 200 0.5 core

LEVEL primer: the Primer layout (the 2027 course's, rotated) RUNS times, each with other noise
(GPS, camera). The random fields are each run once, and they hid what Gazebo showed (fleet_s4,
fleet_s5, 2026-12-03/07: going round the far end of the field for the EXIT): on the Primer
82 of 600 runs pass a buoy on the wrong side, 0-3 of 600 on the Core fields.

Not the Gazebo simulation: a quick way to compare two versions of the code on the same
fields and the same noise. Runs on the host too (uses replay.py's stand-ins for cv2).
"""

import math
from multiprocessing import Pool
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import replay  # noqa: E402

replay._import_usv()
from usv_core.nav_config import NavConfig  # noqa: E402
from usv_core.roboboat_run import RunContext, RUNNING  # noqa: E402
from usv_core.safe_passage_task import SafePassage, SafePassageConfig  # noqa: E402
from usv_core.side_path import Referee  # noqa: E402
from usv_core.world_map import latlon, MapConfig, WorldMap  # noqa: E402
from usv_sim import task1_field  # noqa: E402

CFG = NavConfig()
ORIGIN = (27.37, -82.45)
MAP = MapConfig(heading_lag_s=0.25, new_landmark_max_turn_dps=20.0, confusion_ratio=5.0,
                confusion_radius_m=1.5, copy_merge_radius_m=2.0, drift_tau_s=1.0)
PRIMER = [((-138.27, 39.59), 'entry'), ((-111.31, 29.43), 'exit'),
          ((-137.23, 47.35), 'green'), ((-123.71, 50.15), 'off'), ((-114.19, 46.79), 'red'),
          ((-127.47, 39.59), 'red'), ((-109.15, 39.03), 'green'), ((-137.23, 29.19), 'red'),
          ((-121.15, 31.03), 'green'), ((-128.11, 22.79), 'off')]
TAU_S = 40.0                  # the GPS drift's: Gazebo's 60 s of wall clock at ~68 % speed


def field(seed, level):
    """Return (buoys [(xy, role)], start (xy, heading), changes [(within, xy, {i: role})])."""
    if seed == 0:
        return PRIMER, ((-145.63, 31.42), 42.0), []
    path, placed = task1_field.layout(seed, 30.0, 22.0, level=level)
    buoys, change = [], {}
    for k, b in enumerate(placed):
        buoys.append(((b['x'], b['y']), 'off' if b['role'] == 'next_exit' else b['role']))
        if b['role'] == 'next_exit':
            change[k] = 'exit'
        if level != 'core' and b['role'] == 'exit':
            change[k] = 'off'
        if b.get('swaps_to'):
            change[k] = b['swaps_to']
    changes = [(6.0, task1_field.along(path, 15.0)[0], change)] if change else []
    return buoys, ((-7.4, -8.2), 42.0), changes


class Run:

    def __init__(self, buoys, start, changes, seed, sigma, hint=(11.0, 0.0)):
        self.rng = random.Random(seed)
        self.buoys, self.changes = list(buoys), list(changes)
        self.sigma = sigma
        self.gps = [self.rng.gauss(0.0, sigma), self.rng.gauss(0.0, sigma)]
        self.task = SafePassage(CFG, SafePassageConfig(entry_hint=hint))
        self.ctx = RunContext(now=0.0, boat_xy=start[0], heading=start[1], speed=0.0,
                              map_origin=ORIGIN, memory={})
        self.xy, self.heading = start
        self.map = WorldMap(MAP)
        self.map.set_origin(*ORIGIN)
        self.phase = [self.rng.uniform(0.0, 2.0) for _ in buoys]
        self.referee = Referee()
        self.gap, self.gap_at = 99.0, None
        self.turned, self._angle = {'entry': 0.0, 'exit': 0.0}, None
        self.began = {}               # phase -> when it began

    def centre(self):
        h = math.radians(self.heading)
        return (self.xy[0] + 0.46 * math.sin(h), self.xy[1] + 0.46 * math.cos(h))

    def frame(self, lagging):
        """Return what the camera reports now (measure_boxes dicts)."""
        ctx, rng, out = self.ctx, self.rng, []
        h = math.radians(self.heading)
        cam = (self.xy[0] + 0.75 * math.sin(h), self.xy[1] + 0.75 * math.cos(h))
        for i, (xy, role) in enumerate(self.buoys):
            d = math.dist(xy, cam)
            bearing = math.degrees(math.atan2(xy[0] - cam[0], xy[1] - cam[1]))
            aside = (bearing - self.heading + 180.0) % 360.0 - 180.0
            if d > 18.0 or abs(aside) > 54.0 or rng.random() > min(0.97, 1.2 - d / 20.0):
                continue
            lit = role == 'exit' or (role != 'off' and (ctx.now + self.phase[i]) % 2.0 < 1.0)
            color = {'entry': 'blue', 'exit': 'blue', 'off': 'off'}.get(role, role) \
                if lit else 'off'
            if rng.random() < 0.02:
                color = rng.choice(['red', 'green', 'blue', 'off'])
            dm = d + rng.gauss(0.0, 0.0033 * d * d + 0.03)
            b = math.radians(bearing - self.heading + lagging + rng.gauss(0.0, 0.8))
            h_ = math.radians(lagging)
            cx = ctx.boat_xy[0] + 0.75 * math.sin(h_)
            cy = ctx.boat_xy[1] + 0.75 * math.cos(h_)
            lat, lon = latlon(cx + dm * math.sin(b), cy + dm * math.cos(b), *ORIGIN)
            out.append({'class_name': 'beacon_' + color, 'position_ok': rng.random() > 0.08,
                        'distance_m': dm, 'lat': lat, 'lon': lon, 'edge': abs(aside) > 51.0})
        return out

    def run(self, seconds=360.0, dt=0.04):
        ctx, rng = self.ctx, self.rng
        self.task.start(ctx)
        rate, lagging, state = 0.0, self.heading, RUNNING
        next_frame = next_fix = next_map = 0.0
        while ctx.now < seconds:
            a = math.exp(-dt / TAU_S)
            for k in (0, 1):
                self.gps[k] = a * self.gps[k] + self.sigma * math.sqrt(1.0 - a * a) * \
                    rng.gauss(0.0, 1.0)
            if ctx.now >= next_fix:
                next_fix = ctx.now + 0.5
                jitter = 0.15 if self.sigma else 0.0
                ctx.boat_xy = (self.xy[0] + self.gps[0] + rng.gauss(0.0, jitter),
                               self.xy[1] + self.gps[1] + rng.gauss(0.0, jitter))
                ctx.lat, ctx.lon = latlon(*ctx.boat_xy, *ORIGIN)
            for change in list(self.changes):
                if math.dist(self.centre(), change[1]) <= change[0]:
                    self.changes.remove(change)
                    for i, role in change[2].items():
                        self.buoys[i] = (self.buoys[i][0], role)
            lagging += ((self.heading - lagging + 180.0) % 360.0 - 180.0) * dt / 0.25
            ctx.heading = lagging % 360.0
            if ctx.now >= next_frame:
                next_frame = ctx.now + 1.0 / 15.0
                boxes = self.frame(lagging)
                self.map.add_frame(boxes, ctx.now, rate)
                ctx.detections, ctx.detections_time = boxes, ctx.now
            if ctx.now >= next_map:
                next_map = ctx.now + 0.5
                ctx.landmarks = self.map.snapshot()
                ctx.map_drift = self.map.drift
            state, cmd = self.task.step(ctx)
            self.task.take_reports()
            if state != RUNNING:
                break
            fwd, yaw = cmd or (1500, 0)
            rate += (max(-60.0, min(60.0, yaw * 0.25)) - rate) * dt / 0.4
            self.heading = (self.heading + rate * dt) % 360.0
            v = (fwd - 1500) / 180.0 * 1.3 if fwd >= 1500 else (fwd - 1500) / 150.0 * 0.7
            ctx.speed += (v - ctx.speed) * dt
            h = math.radians(self.heading)
            self.xy = (self.xy[0] + ctx.speed * math.sin(h) * dt,
                       self.xy[1] + ctx.speed * math.cos(h) * dt)
            ctx.now += dt
            self.judge(h)
        return state

    def judge(self, h):
        c = self.centre()
        self.referee.update((*c, math.pi / 2.0 - h),
                            [(i, xy, r) for i, (xy, r) in enumerate(self.buoys)],
                            at=(self.task.phase, round(self.ctx.now, 1)))
        for xy, _ in self.buoys:
            dx, dy = xy[0] - c[0], xy[1] - c[1]
            along = dx * math.sin(h) + dy * math.cos(h)
            across = dx * math.cos(h) - dy * math.sin(h)
            gap = math.hypot(max(abs(along) - 0.85, 0.0), max(abs(across) - 0.39, 0.0)) - 0.26
            if gap < self.gap:
                self.gap, self.gap_at = gap, (self.task.phase, round(self.ctx.now))
        lap = self.task.phase
        self.began.setdefault(lap, self.ctx.now)
        if lap not in self.turned:
            self._angle = None
            return
        xy = [xy for xy, role in self.buoys if role == lap][-1]
        a = math.degrees(math.atan2(c[1] - xy[1], c[0] - xy[0]))
        if self._angle is not None:
            self.turned[lap] += (a - self._angle + 180.0) % 360.0 - 180.0
        self._angle = a


def one(args):
    seed, level, sigma = args
    if level == 'primer':              # one layout, the noise seeded by the run number
        run = Run(*field(0, 'core'), seed + 1, sigma)
    else:
        run = Run(*field(seed, level), seed * 7 + 1, sigma)
    state = run.run()
    wrong = [p for p in run.referee.wrong if p['at'][0] == 'transit']
    return {'seed': seed, 'state': state, 'time': run.ctx.now, 'gap': run.gap,
            'gap_at': run.gap_at, 'turned': run.turned, 'result': run.task.result,
            'transit': run.began.get('exit', run.ctx.now) - run.began.get('transit', 0.0),
            'wrong': [(p['at'][1], p['role'], round(p['distance'], 1), p['counted'])
                      for p in wrong]}


def main():
    runs, sigma = int(sys.argv[1]), float(sys.argv[2])
    for level in sys.argv[3:]:
        with Pool(max(1, (os.cpu_count() or 2) - 2)) as pool:
            out = pool.map(one, [(s, level, sigma) for s in range(runs)], chunksize=1)
        done = [r for r in out if r['state'] == 'DONE']
        counted = [r for r in out if any(w[3] for w in r['wrong'])]
        contact = [r for r in out if r['gap'] <= 0.0]
        laps = [r for r in done if r['turned']['entry'] > -340 or r['turned']['exit'] < 340]
        print(f'{level} sigma {sigma}: done {len(done)}/{runs}, time mean '
              f'{sum(r["time"] for r in done) / max(1, len(done)):.0f} s max '
              f'{max([r["time"] for r in done] or [0]):.0f}, transit mean '
              f'{sum(r["transit"] for r in done) / max(1, len(done)):.0f} s | wrong side '
              f'(counted) '
              f'{len(counted)} | contact {len(contact)} | closest < 0.5 m '
              f'{sum(r["gap"] < 0.5 for r in out)} | laps short {len(laps)}')
        for r in out:
            if r['state'] != 'DONE' or r in counted or r in contact or r in laps:
                print(f'   seed {r["seed"]}: {r["state"]} gap {r["gap"]:.2f} at '
                      f'{r["gap_at"]} wrong {r["wrong"][:3]}')


if __name__ == '__main__':
    main()
