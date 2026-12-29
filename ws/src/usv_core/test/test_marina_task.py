"""
usv_core.marina_task: dock in the free bay, on a rough boat model.

The marina as usv_sim/marina.py builds it (bays opening south, bay 2 green, bay 3 red with a
vessel in it), the boat as in test_safe_passage_task. The camera (12 m, 55 deg of the bow)
does not report everything every frame: the 12.7 cm indicators seldom far off (as in Gazebo,
mr_s1), and each box is off by its depth error; the map is the real one
(usv_core.world_map, D8 on). `drift` moves the GPS (the fix and every box) from some time
on; `hidden` hides indicators (behind the moored vessel). The hull is judged with its real
size (1.18 x 0.78 m) against the fingers and the deck.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_marina_task.py -v
"""

import math
import random

import pytest
from usv_core.marina_model import CUBE_M, FINGER_M, PITCH_M
from usv_core.marina_task import MarinaConfig, MarinaTask
from usv_core.nav_config import NavConfig
from usv_core.roboboat_run import DONE, RunContext, RUNNING, SKIPPED
from usv_core.world_map import latlon, MapConfig, WorldMap

CFG = NavConfig()
ORIGIN = (27.37, -82.45)
HULL = (1.182 / 2.0, 0.78 / 2.0)
# Bays open south; indicators at y = 0.08, x = -2.03, 0, 2.03 (bay 1 west: left seen from
# the water, looking north)
INDICATORS = [((-PITCH_M, 0.08), 'red'), ((0.0, 0.08), 'green'), ((PITCH_M, 0.08), 'red')]
WINDOWS = [(x + dx, 0.012) for x in (-PITCH_M, 0.0, PITCH_M) for dx in (-0.25, 0.22)]
VESSEL = ((PITCH_M, -0.95), 'circle')
# The dock in this frame: fingers (x, from y 0 to -2.03), 1 cube wide; the deck behind y = 0
FINGERS = [k * CUBE_M for k in (-6, -2, 2, 6)]


def boat_speed(fwd):
    return (fwd - 1500) / 180.0 * 1.3 if fwd >= 1500 else (fwd - 1500) / 150.0 * 0.7


def rect_gap(centre, heading, box):
    """Return the gap between the hull (true) and an axis-aligned box (x0, y0, x1, y1)."""
    h = math.radians(heading)
    fwd, right = (math.sin(h), math.cos(h)), (math.cos(h), -math.sin(h))
    corners = [(centre[0] + a * HULL[0] * fwd[0] + b * HULL[1] * right[0],
                centre[1] + a * HULL[0] * fwd[1] + b * HULL[1] * right[1])
               for a in (-1, 1) for b in (-1, 1)]
    x0, y0, x1, y1 = box
    if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in corners):
        return 0.0
    pts = [(x0 + f * (x1 - x0), y) for y in (y0, y1) for f in (0, 0.5, 1)] + \
        [(x, y0 + f * (y1 - y0)) for x in (x0, x1) for f in (0.25, 0.75)]

    def inside_hull(p):
        d = (p[0] - centre[0], p[1] - centre[1])
        return abs(d[0] * fwd[0] + d[1] * fwd[1]) <= HULL[0] and \
            abs(d[0] * right[0] + d[1] * right[1]) <= HULL[1]
    if any(inside_hull(p) for p in pts):
        return 0.0
    return min(math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))
               for x, y in corners)


DOCK = [(x - CUBE_M / 2.0, -FINGER_M, x + CUBE_M / 2.0, 0.0) for x in FINGERS] + \
    [(-6.5 * CUBE_M, 0.0, 6.5 * CUBE_M, 2 * CUBE_M)]


class World:

    def __init__(self, start, task, drift=None, indicators=INDICATORS, hidden=(), seed=1,
                 map_off=(0.0, 0.0), misread=0.0, told=False):
        self.task, self.drift, self.off = task, drift, (0.0, 0.0)
        # The marina's indicators are just_<colour> (2027 labels); this share of the boxes
        # YOLO calls indicator_<colour> (the same cylinder on Task 2's RoboBuoys)
        self.misread = misread
        self.map_off = map_off                  # the whole map this far off (D8's limit)
        self.told = told                        # ... and the map says so (map_drift)
        self.indicators, self.hidden = indicators, hidden
        self.rng = random.Random(seed)
        self.map = WorldMap(MapConfig(drift_tau_s=1.0, copy_merge_radius_m=2.0))
        self.map.set_origin(*ORIGIN)
        self.xy = start[0]
        self.ctx = RunContext(now=0.0, boat_xy=start[0], heading=start[1], speed=0.0,
                              map_origin=ORIGIN, memory={'start_xy': start[0],
                                                         'start_heading': start[1]})
        self.seen = {}                          # id -> (kind, colour, place in the map)
        self.gap, self.gap_at, self.held = 99.0, None, []

    def centre(self):
        h = math.radians(self.ctx.heading)
        return (self.xy[0] + 0.46 * math.sin(h), self.xy[1] + 0.46 * math.cos(h))

    def things(self):
        out = [(i, 'indicator', c, xy) for i, (xy, c) in enumerate(self.indicators)]
        out += [(10 + i, 'window', 'off', xy) for i, xy in enumerate(WINDOWS)]
        return out + [(20, VESSEL[1], '', VESSEL[0])]

    def look(self):
        ctx, rng = self.ctx, self.rng
        ctx.detections, ctx.detections_time = [], ctx.now
        for i, kind, color, xy in self.things():
            d = math.dist(xy, self.xy)
            off = (math.degrees(math.atan2(xy[0] - self.xy[0], xy[1] - self.xy[1]))
                   - ctx.heading + 180.0) % 360.0 - 180.0
            if d > 12.0 or abs(off) > 55.0 or d < 0.5 or i in self.hidden:
                continue
            if rng.random() > ({'indicator': min(0.95, 3.0 / d), 'window': 0.95}.get(kind, 0.5)):
                continue
            k = 1.0 + rng.gauss(0.0, 0.0033 * d)            # ZED depth error grows with range
            p = (self.xy[0] + (xy[0] - self.xy[0]) * k + self.off[0],
                 self.xy[1] + (xy[1] - self.xy[1]) * k + self.off[1])
            lat, lon = latlon(p[0], p[1], *ORIGIN)
            if kind == 'indicator':
                kind = 'indicator' if rng.random() < self.misread else 'just'
            name = f'{kind}_{color}' if color else kind
            ctx.detections.append({'class_name': name, 'position_ok': True, 'lat': lat,
                                   'lon': lon, 'distance_m': d, 'edge': abs(off) > 51.0})
        self.map.add_frame(ctx.detections, ctx.now)
        ctx.landmarks = [dict(lm, east=lm['east'] + self.map_off[0],
                              north=lm['north'] + self.map_off[1])
                         for lm in self.map.snapshot()]
        ctx.map_drift = tuple(d - (o if self.told else 0.0)
                              for d, o in zip(self.map.drift, self.map_off))

    def run(self, seconds=200.0, dt=0.04, stop=None):
        """Run the task; stop(world) -> True ends it early (after that step)."""
        ctx, state = self.ctx, RUNNING
        self.task.start(ctx)
        while ctx.now < seconds:
            if self.drift is not None and ctx.now >= self.drift[0]:
                self.off = self.drift[1]
            ctx.boat_xy = (self.xy[0] + self.off[0], self.xy[1] + self.off[1])
            self.look()
            state, cmd = self.task.step(ctx)
            if self.task.phase == 'hold':
                self.held.append(self.centre())
            if state != RUNNING or (stop is not None and stop(self)):
                break
            fwd, yaw = cmd or (1500, 0)
            rate = max(-60.0, min(60.0, yaw * 0.25))
            ctx.heading = (ctx.heading + rate * dt) % 360.0
            v, h = boat_speed(fwd), math.radians(ctx.heading)
            self.xy = (self.xy[0] + v * math.sin(h) * dt, self.xy[1] + v * math.cos(h) * dt)
            ctx.speed, ctx.now = v, ctx.now + dt
            for box in DOCK:
                g = rect_gap(self.centre(), ctx.heading, box)
                if g < self.gap:
                    self.gap, self.gap_at = g, (self.task.phase, round(ctx.now, 1))
        return state


def check(state, w, bay=2):
    assert state == DONE, (w.task.phase, w.ctx.now, w.task.result)
    assert w.task.result['bay'] == bay
    assert w.gap > 0.05, w.gap_at
    x = (2 - bay) * -PITCH_M                    # the bay's centre line (bay 1 west)
    assert all(abs(c[0] - x) < 0.3 and c[1] > -FINGER_M + 0.5 for c in w.held)
    assert [r['fields']['slip'] for r in w.task.take_reports()] == [str(bay)]


@pytest.mark.parametrize('start', [((0.0, -10.0), 0.0), ((-6.0, -9.0), 30.0),
                                   ((7.0, -12.0), 300.0), ((3.0, -6.0), 200.0)])
def test_docks_in_the_green_bay(start):
    state, w = run(start)
    check(state, w)
    assert w.task.result['held_s'] == 5.0


def run(start, cfg=MarinaConfig(), **kw):
    """Return (state, world) of a run from start ((east, north), heading)."""
    w = World(start, MarinaTask(CFG, cfg), **kw)
    return w.run(), w


@pytest.mark.parametrize('when', [5.0, 20.0, 30.0])
def test_with_the_gps_drifting(when):
    check(*run(((0.0, -10.0), 0.0), drift=(when, (0.8, -0.6))))


def test_bay_3s_indicator_hidden_behind_its_vessel():
    check(*run(((0.0, -10.0), 0.0), hidden=(2,)))


@pytest.mark.parametrize('seed', [2, 3, 4, 5])
def test_other_noise(seed):
    state, w = run(((1.0, -10.0), 350.0), seed=seed)
    check(state, w)
    assert 'retries' not in w.task.result


def test_the_green_bay_elsewhere():
    green1 = [((-PITCH_M, 0.08), 'green'), ((0.0, 0.08), 'red'), ((PITCH_M, 0.08), 'red')]
    check(*run(((0.0, -10.0), 0.0), indicators=green1), bay=1)


def test_no_free_bay_is_skipped():
    reds = [(xy, 'red') for xy, _ in INDICATORS]
    state, w = run(((0.0, -10.0), 0.0), indicators=reds)
    assert state == SKIPPED and w.task.result['no_free_bay']


def test_found_from_the_hint():
    # 30 m away and facing away: nothing in view; the hint says 30 m behind, 1 m right
    state, w = run(((0.0, -40.0), 180.0), MarinaConfig(hint=(-31.0, 0.0)))
    check(state, w)


def test_from_far_off_as_after_task1():
    """From 55 m off (full_s1: the marina 50 m on from Task 1's EXIT the boat stayed put)."""
    state, w = run(((-40.0, -40.0), 140.0), MarinaConfig(hint=(-0.3, 52.5)))
    check(state, w)


def test_where_it_docked_goes_to_the_other_boat_and_it_looks_there_first():
    """Decided 2026-12-14: before_m before the bays (the course hint's place) is noted."""
    state, w = run(((0.0, -10.0), 0.0))
    check(state, w)
    found = w.ctx.memory['found']['marina']
    assert math.dist(found, (0.0, -MarinaConfig().before_m)) < 1.0
    # The other boat, 55 m off and no hint (from_far_off needs one): there first
    w2 = World(((-40.0, -40.0), 140.0), MarinaTask(CFG))
    w2.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': None, 'age_s': 99.0,
                     'found': {'marina': found}}]
    check(w2.run(), w2)


def test_the_bay_measured_stays_where_it_is_when_the_boat_moves():
    """rally_s2: kept as an offset from the boat, the approach after a retry ran to the shore."""
    w = World(((0.0, -10.0), 0.0), MarinaTask(CFG))
    w.run(stop=lambda w: w.task.phase == 'dock' and w.task.back is not None)
    before = w.task._entry(w.ctx)
    w.ctx.boat_xy = (w.ctx.boat_xy[0] + 10.0, w.ctx.boat_xy[1] - 5.0)   # no frame since
    assert math.dist(w.task._entry(w.ctx), before) < 1e-9


def test_told_to_leave_going_in_it_backs_out_and_starts_over():
    """An urgent rally before it has docked: out of the bay first (decided 12-02), find."""
    w = World(((0.0, -10.0), 0.0), MarinaTask(CFG, MarinaConfig()))
    seen = {}

    def step(w):
        if w.task.phase == 'dock' and 'told' not in seen:
            assert not w.task.safe_to_leave()
            w.task.leave()
            seen['told'] = w.ctx.now
        if 'told' in seen and w.task.safe_to_leave():
            return True
    w.run(seconds=120.0, stop=step)
    assert 'told' in seen and w.task.phase == 'find' and w.gap > 0.05
    assert not w.ctx.memory.get('marina_docked')
    _, out = w.task._bay_local(w.ctx, w.task._centre(w.ctx))
    assert out > FINGER_M + 1.0                           # clear of the fingers


def test_told_to_leave_once_docked_it_backs_out_and_is_done():
    """A rally in the hold (fleet_s1): docked is docked; started again later, done at once."""
    w = World(((0.0, -10.0), 0.0), MarinaTask(CFG, MarinaConfig()))
    seen = {}

    def step(w):
        if w.task.phase == 'hold' and 'told' not in seen:
            assert not w.task.safe_to_leave()
            w.task.leave()
            seen['told'] = w.ctx.now
    state = w.run(seconds=120.0, stop=step)
    assert 'told' in seen and state == DONE and w.gap > 0.05
    assert w.task.result['held_s'] < 5.0                  # the hold was cut short
    _, out = w.task._bay_local(w.ctx, w.task._centre(w.ctx))
    assert out > FINGER_M + 1.0
    again = MarinaTask(CFG, MarinaConfig())               # resumed after the rally
    again.start(w.ctx)
    assert again.step(w.ctx)[0] == DONE and again.take_reports() == []


@pytest.mark.parametrize('misread', [0.2, 1.0])
def test_docks_when_yolo_takes_the_indicators_for_task2s(misread):
    """The marina's just_* boxes called indicator_* (some or all): the same bays."""
    state, w = run(((3.0, -6.0), 200.0), misread=misread)
    check(state, w)


def test_waits_while_the_other_boat_is_at_the_bays():
    """Decided 2026-12-10: both boats in the marina at once, this one waits 5 m+ off."""
    other = (0.0, -1.5)                        # in bay 2's mouth
    near = []
    w = World(((0.0, -14.0), 0.0), MarinaTask(CFG, MarinaConfig(hint=(13.0, 0.0))))
    w.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': other, 'age_s': 0.3}]
    state = w.run(seconds=60.0, stop=lambda w: near.append(math.dist(w.centre(), other)) and False)
    assert state == RUNNING and w.task.result.get('waiting'), w.task.result
    assert min(near) > 5.0, min(near)
    w.ctx.peers = []                           # it has gone: in it goes
    w.task.start = lambda ctx: None            # (go on, do not start over)
    state = w.run(seconds=200.0)
    check(state, w)


def test_the_other_boat_on_the_way_is_kept_off():
    """fleet_s2: Marine went in beside Azure and they got stuck; the way keeps off a peer."""
    other = (0.3, -15.0)                       # straight between the boat and bay 2
    near = []
    w = World(((0.0, -25.0), 0.0), MarinaTask(CFG, MarinaConfig(hint=(24.0, 0.0))))
    w.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': other, 'age_s': 0.3}]
    state = w.run(stop=lambda w: near.append(math.dist(w.centre(), other)) and False)
    check(state, w)
    assert min(near) > 1.8, min(near)          # 0.3 m without it (straight over it)


@pytest.mark.parametrize('start, off', [(((3.0, -6.0), 200.0), (-1.5, -1.9)),
                                        (((3.0, -6.0), 200.0), (-3.0, 0.0)),
                                        (((-6.0, -9.0), 30.0), (3.0, -1.9)),
                                        (((7.0, -12.0), 300.0), (2.25, -1.9))])
def test_the_map_off_along_the_row_it_still_docks_in_the_green_bay(start, off):
    """
    fleet_s5 (2026-12-03): Azure's marina mapped 2.8 m off along its row; it docked red.

    The indicator boxes were matched by kind, not colour: the nearest to the green one was
    its red neighbour's. Before the fix each of these docked in the neighbour (32 of 232
    such runs, 0 now).
    """
    w = World(start, MarinaTask(CFG, MarinaConfig()), map_off=off)
    check(w.run(), w)


@pytest.mark.parametrize('off', [(3.0, -4.7), (-4.0, 4.5), (6.0, 0.0)])
def test_the_map_far_off_and_saying_so_it_docks_in_the_green_bay(off):
    """shift_s1 (2026-12-26): the marina 6 m off for the boat's GPS, no box matched."""
    state, w = run(((0.0, -10.0), 0.0), map_off=off, told=True)
    check(state, w)
    assert 'not_there' not in w.task.result


def test_no_docking_where_the_camera_does_not_see_the_bay():
    """The same and nobody says so: Marine reported a docking in open water."""
    state, w = run(((0.0, -10.0), 0.0), map_off=(3.0, -5.7))
    assert state == SKIPPED and w.task.result['not_there'] == 3, w.task.result
    assert not w.task.take_reports() and not w.held
    assert 'marina_docked' not in w.ctx.memory and w.gap > 0.05


def test_a_numbered_robobuoy_away_from_the_marina_is_kept_off():
    """badge_s1: Task 2's START (indicator_green) was taken for the marina's, run over."""
    task = MarinaTask(CFG, MarinaConfig())
    ctx = RunContext(now=1.0, boat_xy=(0.0, -30.0), heading=0.0, map_origin=ORIGIN,
                     memory={'start_xy': (0.0, -30.0), 'start_heading': 0.0})
    task.start(ctx)

    def lm(i, kind, color, xy):
        lat, lon = latlon(*xy, *ORIGIN)
        return {'id': i, 'kind': kind, 'color': color, 'east': xy[0], 'north': xy[1],
                'lat': lat, 'lon': lon, 'confirmed': True, 'sightings': 30, 'last_seen': 1.0}

    ctx.landmarks = [lm(1, 'just', 'red', (-2.0, 0.0)), lm(2, 'just', 'green', (0.0, 0.0)),
                     lm(3, 'window', 'off', (0.5, 0.6)),
                     lm(4, 'indicator', 'green', (2.0, 0.0)),      # the marina's, misread
                     lm(5, 'indicator', 'green', (0.0, -16.0))]    # a RoboBuoy on the way
    kept = [xy for xy, _ in task._buoys(ctx)]
    assert (0.0, -16.0) in kept
    assert all(math.dist(xy, (2.0, 0.0)) > 0.5 for xy in kept)


def test_forget_does_the_marina_again_looking_where_it_docked_first():
    """thorough_s1: Azure's marina for the badge ended at once on marina_docked."""
    from usv_core.marina_task import MarinaTask
    memory = {'marina_docked': True, 'marina_xy': (3.0, 4.0), 'marina_hint': (9.0, 9.0)}
    MarinaTask.forget(memory)
    assert memory == {'marina_xy': (3.0, 4.0), 'marina_hint': (3.0, 4.0)}


def test_going_to_a_bay_a_vessel_seen_in_it_now_sends_it_back_to_choose():
    from usv_core.marina_task import MarinaTask
    task = MarinaTask(CFG)
    task.bay, task.phase = 2, 'approach'
    bay = type('B', (), {})
    b1, b2 = bay(), bay()
    b1.number, b1.occupied, b2.number, b2.occupied = 1, False, 2, True
    task.view = type('V', (), {'bays': [b1, b2]})()
    assert task._taken()
    task.phase = 'dock'                                 # in it already: not
    assert not task._taken()


class MapMoved(World):
    """The map's green moved to the next bay (thorough_s3/s4: bay 3, with its vessel)."""

    def look(self):
        super().look()
        for lm in self.ctx.landmarks:
            if lm['kind'] in ('just', 'indicator'):
                lm['color'] = 'green' if lm['east'] > PITCH_M / 2.0 else 'red'


def test_the_colours_come_from_frames_not_the_maps_moved_green():
    """thorough_s4 (2026-12-20): the map had no free bay; the frames show bay 2 green."""
    w = MapMoved(((0.0, -10.0), 0.0), MarinaTask(CFG, MarinaConfig()))
    state = w.run()
    check(state, w)
    assert w.task.result['read'] and 'map_colours' not in w.task.result


def test_docked_it_goes_out_along_the_line_before_done():
    """thorough_s4: a boat waiting after the marina waited 4 m before the bays."""
    state, w = run(((0.0, -10.0), 0.0))
    check(state, w)
    _, out = w.task._bay_local(w.ctx, w.task._centre(w.ctx))
    assert out > 9.0


def test_a_frame_row_reads_bay_1_first_and_a_window_pair_stands_for_a_hidden_indicator():
    from usv_core.marina_model import MarinaView
    task = MarinaTask(CFG, MarinaConfig())
    v = MarinaView(middle=(0.0, 0.08), out=(0.0, -1.0), along=(-1.0, 0.0), complete=True)

    def frame(boxes):
        ctx = RunContext(now=1.0, map_origin=ORIGIN, detections_time=1.0)
        ctx.detections = [{'class_name': n, 'position_ok': True,
                           'lat': latlon(x, y, *ORIGIN)[0], 'lon': latlon(x, y, *ORIGIN)[1]}
                          for n, (x, y) in boxes]
        return task._frame_row(ctx, v)
    three = [('just_red', (-PITCH_M, 0.1)), ('just_green', (0.0, 0.1)),
             ('just_red', (PITCH_M, 0.1))]
    assert frame(three) == ['red', 'green', 'red']           # bay 1 west
    shifted = [(n, (x + 1.9, y)) for n, (x, y) in three]     # the GPS a pitch off: the same
    assert frame(shifted) == ['red', 'green', 'red']
    hidden = three[:2] + [('window', (PITCH_M - 0.25, 0.0)), ('window', (PITCH_M + 0.22, 0.0))]
    assert frame(hidden) == ['red', 'green', '']
    assert frame(three[:2]) is None                          # two: which bays, not told
