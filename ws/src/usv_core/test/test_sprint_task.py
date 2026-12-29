"""
usv_core.sprint_task: Task 2 Core (START, round the target, out past the START).

The Primer's Task 2 layout (courses/roboboat_2027.yaml, before placement): three numbered
RoboBuoys (an indicator on top, number 3 green: the START; the camera reports the RoboBuoy
with its indicator as indicator_<colour>, not the numbers: Baris's labels) and six Polyform
buoys. The boat and camera as in test_marina_task: 12 m, 55 deg of the bow, a box
not in every frame and off by its depth error; the map is the real one (usv_core.world_map).
The hull is judged against every buoy (0.85 m ahead and behind the centre, 0.39 m aside).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_sprint_task.py -v
"""

import math
import random

import pytest
from usv_core.nav_config import NavConfig
from usv_core.roboboat_run import DONE, RunContext, RUNNING
from usv_core.sprint_task import SprintConfig, SprintTask
from usv_core.world_map import latlon, MapConfig, WorldMap

CFG = NavConfig()
ORIGIN = (27.37, -82.45)
NUMBERED = [((-90.51, 47.51), 1, 'red'), ((-58.59, 35.51), 2, 'red'),
            ((-99.15, 15.19), 3, 'green')]
POLYFORMS = [((-76.67, 50.87), 'green'), ((-62.59, 46.63), 'white'),
             ((-81.63, 34.15), 'blue'), ((-97.07, 29.83), 'red'),
             ((-87.79, 20.39), 'yellow'), ((-75.31, 22.47), 'black')]
START = NUMBERED[2][0]
# From the marina (its start, facing north, 10 m before bay 2): the boat after docking
AFTER_MARINA = ((-71.34, 9.0), 270.0)
FLOAT_M = {'numbered': 0.24, 'polyform': 0.18}


def marina(misread):
    """
    Return the marina's three bay indicators (usv_sim/marina.py), 2 m apart, east of the boat.

    just_<colour> (no RoboBuoy under them); misread: the green one always reported as
    indicator_green, as YOLO may (fleet_s8: Azure took the green bay 2 for the START).
    """
    return [('indicator_green' if misread and c == 'green' else f'just_{c}',
             (-60.5, 4.3 + 2.0 * k), 0.07) for k, c in enumerate(('red', 'green', 'red'))]


# A Task 1 RoboBuoy (red beacon) on the way, which YOLO also takes for indicator_green
TASK1_MISREAD = [('beacon_red', (-82.0, 11.0), 0.24), ('indicator_green', (-82.0, 11.0), 0.0)]


def boat_speed(fwd):
    return (fwd - 1500) / 180.0 * 1.3 if fwd >= 1500 else (fwd - 1500) / 150.0 * 0.7


class World:

    def __init__(self, start, task, numbered=NUMBERED, polyforms=POLYFORMS, extra=(), seed=1):
        self.task = task
        self.rng = random.Random(seed)
        self.map = WorldMap(MapConfig(drift_tau_s=1.0, copy_merge_radius_m=2.0))
        self.map.set_origin(*ORIGIN)
        self.xy = start[0]
        self.ctx = RunContext(now=0.0, boat_xy=start[0], heading=start[1], speed=0.0,
                              map_origin=ORIGIN, memory={'start_xy': start[0],
                                                         'start_heading': start[1]})
        # (class, place, float radius): what the camera can report and the hull can touch
        self.things = []
        for xy, n, color in numbered:
            self.things += [(f'indicator_{color}', xy, FLOAT_M['numbered'])]
        self.things += [(f'buoy_{color}', xy, FLOAT_M['polyform']) for xy, color in polyforms]
        self.things += list(extra)
        self.gap, self.gap_at, self.track = 99.0, None, []

    def centre(self):
        h = math.radians(self.ctx.heading)
        return (self.xy[0] + 0.46 * math.sin(h), self.xy[1] + 0.46 * math.cos(h))

    def look(self):
        ctx, rng = self.ctx, self.rng
        ctx.detections, ctx.detections_time = [], ctx.now
        for name, xy, _ in self.things:
            d = math.dist(xy, self.xy)
            off = (math.degrees(math.atan2(xy[0] - self.xy[0], xy[1] - self.xy[1]))
                   - ctx.heading + 180.0) % 360.0 - 180.0
            if d > 12.0 or abs(off) > 55.0 or d < 0.5 or rng.random() > min(0.95, 6.0 / d):
                continue
            k = 1.0 + rng.gauss(0.0, 0.0033 * d)
            p = (self.xy[0] + (xy[0] - self.xy[0]) * k, self.xy[1] + (xy[1] - self.xy[1]) * k)
            lat, lon = latlon(p[0], p[1], *ORIGIN)
            ctx.detections.append({'class_name': name, 'position_ok': True, 'lat': lat,
                                   'lon': lon, 'distance_m': d, 'edge': abs(off) > 51.0})
        self.map.add_frame(ctx.detections, ctx.now)
        ctx.landmarks = self.map.snapshot()

    def run(self, seconds=400.0, dt=0.04):
        ctx, state = self.ctx, RUNNING
        self.task.start(ctx)
        while ctx.now < seconds:
            ctx.boat_xy = self.xy
            self.look()
            state, cmd = self.task.step(ctx)
            if state != RUNNING:
                break
            fwd, yaw = cmd or (1500, 0)
            rate = max(-60.0, min(60.0, yaw * 0.25))
            ctx.heading = (ctx.heading + rate * dt) % 360.0
            v, h = boat_speed(fwd), math.radians(ctx.heading)
            self.xy = (self.xy[0] + v * math.sin(h) * dt, self.xy[1] + v * math.cos(h) * dt)
            ctx.speed, ctx.now = v, ctx.now + dt
            c = self.centre()
            self.track.append((ctx.now, c, self.task.phase, v))
            for name, xy, r in self.things:
                if not r:
                    continue
                dx, dy = xy[0] - c[0], xy[1] - c[1]
                along = dx * math.sin(h) + dy * math.cos(h)
                across = dx * math.cos(h) - dy * math.sin(h)
                gap = math.hypot(max(abs(along) - 0.85, 0.0), max(abs(across) - 0.39, 0.0)) - r
                if gap < self.gap:
                    self.gap, self.gap_at = gap, (name, self.task.phase, round(ctx.now, 1))
        return state


def swept_round(track, xy, phases=('circle',)):
    """Return the angle (deg) the hull went round xy during these phases."""
    total, last = 0.0, None
    for _, c, phase, _ in track:
        if phase not in phases:
            continue
        a = math.degrees(math.atan2(c[1] - xy[1], c[0] - xy[0]))
        if last is not None:
            total += (a - last + 180.0) % 360.0 - 180.0
        last = a
    return total


def hint_for(start, xy):
    """Return (ahead, left) of xy from a start ((x, y), compass heading)."""
    (x0, y0), hdg = start
    h = math.radians(hdg)
    dx, dy = xy[0] - x0, xy[1] - y0
    return (dx * math.sin(h) + dy * math.cos(h), -dx * math.cos(h) + dy * math.sin(h))


def check(state, w, color='blue'):
    assert state == DONE, (w.task.phase, w.ctx.now, w.task.result)
    assert w.gap > 0.05, w.gap_at
    target = [xy for xy, c in POLYFORMS if c == color][0]
    assert swept_round(w.track, target) > 340.0         # counter-clockwise, once round
    out = [c for _, c, phase, _ in w.track if phase == 'out']
    assert 2.0 < math.dist(out[-1], START) < 5.0        # out past the START, beside it
    # t2_s1: the way out ended straight behind the START and went round it, 1.6 m off
    assert abs(swept_round(w.track, START, ('out',))) < 120.0
    # nor round and round it going in (marina test, the point beside it moving: 25 s)
    assert sum(1 for _, c, phase, _ in w.track
               if phase == 'start' and math.dist(c, START) < 6.0) * 0.04 < 15.0
    assert w.task.result['sprint_s'] > 0.0
    reports = w.task.take_reports()
    assert [r['fields']['color'] for r in reports] == [color]


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_with_the_hint_it_goes_round_the_blue_and_out_past_the_start(seed):
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = World(AFTER_MARINA, task, seed=seed)
    check(w.run(), w)


def test_without_a_hint_it_finds_the_start_by_looking():
    w = World(AFTER_MARINA, SprintTask(CFG))
    check(w.run(), w)


def test_another_colour_asked_goes_round_that_one():
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START), color='red'))
    w = World(AFTER_MARINA, task)
    check(w.run(), w, color='red')


@pytest.mark.parametrize('docked, misread', [(True, True), (False, True), (False, False)])
def test_the_marinas_green_bay_is_not_the_start(docked, misread):
    """fleet_s8; within ZONE_M of the marina's just_* or MARINA_M of where it docked."""
    start = ((-64.5, 6.3), 90.0)        # backed out of bay 2, still facing it: seen first
    task = SprintTask(CFG, SprintConfig(hint=hint_for(start, START)))
    w = World(start, task, extra=marina(misread))
    if docked:
        w.ctx.memory['marina_xy'] = (-61.5, 6.3)
    state = w.run()
    check(state, w)
    assert math.dist(task.start_xy, START) < 2.0


def test_a_task1_robobuoy_taken_for_a_green_indicator_is_not_the_start():
    """Within ZONE_M of a confirmed beacon: Task 1's (the same pyramid)."""
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = World(AFTER_MARINA, task, extra=TASK1_MISREAD)
    check(w.run(), w)
    assert math.dist(task.start_xy, START) < 2.0


def test_the_legs_to_the_target_and_out_are_faster_than_the_rest():
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = World(AFTER_MARINA, task)
    check(w.run(), w)
    top = {p: max([v for _, _, phase, v in w.track if phase == p] or [0.0])
           for p in ('find', 'start', 'target', 'out')}
    assert top['out'] > 1.5 and top['out'] > max(top['find'], top['start']) + 0.3


def test_waits_while_the_other_boat_goes_round_the_target():
    """Decided 2026-12-10: both boats in Task 2 at once; 5 m off the other one's ring."""
    blue = [xy for xy, c in POLYFORMS if c == 'blue'][0]
    other = (blue[0] + 2.5, blue[1])               # on the ring round it
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = World(AFTER_MARINA, task)
    w.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': other, 'age_s': 0.3}]
    # Finding the blue takes 40-180 s, by the luck of where it looks first
    assert w.run(seconds=200.0) == RUNNING and task.phase == 'target'
    assert task.result.get('waited')
    assert min(math.dist(c, other) for _, c, _, _ in w.track) > 5.0
    w.ctx.peers = []                               # gone: round it and out
    task.start = lambda ctx: None
    check(w.run(seconds=500.0), w)


def test_one_wrong_box_beside_the_start_does_not_make_it_the_marinas():
    """fleet_s10: a window box seen once 0.9 m off the START; only confirmed ones count."""
    task = SprintTask(CFG)
    task.memory = {}
    green = {'kind': 'indicator', 'color': 'green', 'confirmed': True, 'east': 0.0,
             'north': 0.0}
    window = {'kind': 'window', 'color': 'off', 'confirmed': False, 'east': 0.9,
              'north': 0.0}
    ctx = RunContext(now=0.0, boat_xy=(10.0, 0.0), heading=0.0, landmarks=[green, window])
    assert not task._taken(ctx, (0.0, 0.0))
    window['confirmed'] = True
    assert task._taken(ctx, (0.0, 0.0))


def test_where_it_began_goes_to_the_other_boat_and_it_looks_there_first():
    """Decided 2026-12-14: the START it began at is noted; the other boat goes there."""
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = World(AFTER_MARINA, task)
    check(w.run(), w)
    found = w.ctx.memory['found']['task2']
    assert math.dist(found, START) < 1.0
    # The other boat, no hint of its own, from where the course hint would not take it
    other = SprintTask(CFG)
    w2 = World(((-60.0, 0.0), 180.0), other, seed=2)
    w2.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': None, 'age_s': 99.0,
                     'found': {'task2': found}}]
    check(w2.run(), w2)
    alone = World(((-60.0, 0.0), 180.0), SprintTask(CFG), seed=2)
    alone.run()
    assert w2.task.result['start'] < alone.task.result.get('start', 1e9)


class OffMap(World):
    """The map's places all OFF_M away from the real ones (mapped while the GPS drifted, D8)."""

    OFF_M = (-1.0, 3.0)

    def look(self):
        super().look()
        e, n = self.OFF_M
        self.ctx.landmarks = [dict(lm, east=lm['east'] + e, north=lm['north'] + n)
                              for lm in self.ctx.landmarks]


@pytest.mark.parametrize('seed', [1, 2])
def test_the_field_off_on_the_map_it_goes_round_the_real_target(seed):
    """rally_s3: Task 2 3 m off on Azure's map, round the map's blue, 0.8 m from the real one."""
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    w = OffMap(AFTER_MARINA, task, seed=seed)
    check(w.run(), w)
    assert task.result['shift_m'] > 2.0


def test_far_off_on_the_map_and_the_map_says_so():
    """shift_s1: 6 m off. The place told the other boat is the GPS's, not this boat's map's."""
    class Told(OffMap):
        OFF_M = (3.2, -5.5)

        def look(self):
            super().look()
            self.ctx.map_drift = (-3.2, 5.5)
    w = Told(AFTER_MARINA, SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START))))
    check(w.run(), w)
    assert math.dist(w.ctx.memory['found']['task2'], START) < 1.0


def test_no_sprint_while_a_new_way_is_still_searched_for():
    """badge_s5: on the old way at speed while the new one took seconds, it touched the yellow."""
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)))
    start = task.start

    def slow_search(ctx):
        start(ctx)
        task.side.searching_s = lambda now: 2.0
    task.start = slow_search
    w = World(AFTER_MARINA, task)
    check(w.run(), w)
    assert max(v for _, _, phase, v in w.track if phase == 'out') < 1.5
    assert task.result.get('slowed')
