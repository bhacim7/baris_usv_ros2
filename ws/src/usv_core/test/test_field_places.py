"""
usv_core.field_places: the field's buoys by the camera, and Task 2 driven with real errors.

test_sprint_task's boat knows its place and heading exactly. Here they are as measured on the
boat and in Gazebo: a fix twice a second, 0.1 s late, wandering ~1 m over a minute; a heading
0.35 s behind while turning. The seeds are those where the code before touched a buoy. The
readiness video's gates are driven by the same boat.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_field_places.py -v
"""

import math

import pytest
from test_sprint_task import (AFTER_MARINA, boat_speed, CFG, hint_for, ORIGIN, POLYFORMS,
                              START, swept_round, World)
from usv_core.field_places import FieldPlaces, HEADING_LAG_S
from usv_core.roboboat_course import CourseModel
from usv_core.roboboat_run import (DONE, FINISHED, RoboBoatRun, RunConfig, RunContext,
                                   RUNNING)
from usv_core.roboboat_tasks import default_phases
from usv_core.sprint_task import SprintConfig, SprintTask
from usv_core.world_map import latlon, MapConfig, WorldMap

FIX_S, LATE_S = 0.5, 0.1
BLUE = POLYFORMS[2][0]


def box(name, xy):
    lat, lon = latlon(xy[0], xy[1], *ORIGIN)
    return {'class_name': name, 'position_ok': True, 'lat': lat, 'lon': lon}


def mark(i, kind, xy):
    return {'id': i, 'kind': kind, 'color': '', 'east': xy[0], 'north': xy[1],
            'confirmed': True}


def feed(places, field, boxes, seconds=4.0, t0=0.0, heading=lambda t: 0.0, boat=(0.0, 0.0),
         wide=()):
    """Give the places frames of the same boxes at 25 Hz from a boat lying still."""
    for k in range(int(seconds * 25)):
        t = t0 + k * 0.04
        ctx = RunContext(now=t, boat_xy=boat, heading=heading(t) % 360.0, map_origin=ORIGIN)
        ctx.detections, ctx.detections_time = boxes(t), t
        places.update(ctx, places.reckon(ctx), field, wide)


def test_a_buoy_out_of_view_moves_with_those_seen():
    field = [mark(1, 'buoy_red', (0.0, 6.0)), mark(2, 'buoy_blue', (5.0, 0.0))]
    places = FieldPlaces()
    feed(places, field, lambda t: [box('buoy_red', (1.5, 6.0))])
    assert places.at(field[0]) == pytest.approx((1.5, 6.0), abs=0.1)
    assert places.at(field[1]) == pytest.approx((6.5, 0.0), abs=0.25)


def test_each_buoy_keeps_its_own_place():
    field = [mark(1, 'buoy_red', (0.0, 6.0)), mark(2, 'buoy_blue', (5.0, 5.0))]
    places = FieldPlaces()
    feed(places, field, lambda t: [box('buoy_red', (0.5, 6.0)), box('buoy_blue', (4.5, 5.0))])
    # Then the GPS drifts 1 m east, only the red in view
    feed(places, field, lambda t: [box('buoy_red', (1.5, 6.0))], seconds=20.0, t0=4.0)
    assert places.at(field[0]) == pytest.approx((1.5, 6.0), abs=0.2)
    assert places.at(field[1]) == pytest.approx((5.5, 5.0), abs=0.35)


def test_boxes_in_a_turn_are_turned_back_by_the_lag():
    """Turning at 30 deg/s the heading is 10 deg behind and the box as much aside."""
    field, d = [mark(1, 'buoy_red', (0.0, 8.0))], 8.0

    def lagging(t):
        return 30.0 * (t - HEADING_LAG_S)

    def boxes(t):
        aside = math.radians(-30.0 * HEADING_LAG_S)
        return [box('buoy_red', (d * math.sin(aside), d * math.cos(aside)))]
    places = FieldPlaces()
    feed(places, field, boxes, heading=lagging)
    assert places.at(field[0]) == pytest.approx((0.0, 8.0), abs=0.15)


def test_the_maps_copies_of_a_buoy_end_up_on_it():
    """thorough_s3: two blues on the map, 2.8 m apart, the target the wrong one."""
    field = [mark(1, 'buoy_blue', (0.0, 6.0)), mark(2, 'buoy_blue', (2.8, 6.0))]
    places = FieldPlaces()
    feed(places, field, lambda t: [box('buoy_blue', (0.0, 6.0))], wide={2})
    for lm in field:
        assert math.dist(places.at(lm), (0.0, 6.0)) < 0.5


def test_the_boat_is_reckoned_on_between_two_fixes():
    places = FieldPlaces()
    for k in range(11):
        ctx = RunContext(now=k * 0.04, boat_xy=(0.0, 0.0), heading=90.0, speed=1.5)
        here = places.reckon(ctx)
    assert here == pytest.approx((1.5 * (0.4 + LATE_S), 0.0), abs=0.01)
    # No fix for long: no further than FIX_GONE_S of it (the navigator stops the boat)
    ctx.now = 60.0
    assert places.reckon(ctx)[0] == pytest.approx(1.5 * 1.5, abs=0.01)


class RealSensors(World):
    """The boat and camera of test_sprint_task with the errors of the GPS and the heading."""

    def __init__(self, start, task, seed=1):
        super().__init__(start, task, seed=seed)
        self.map = WorldMap(MapConfig(drift_tau_s=1.0, copy_merge_radius_m=2.0,
                                      heading_lag_s=0.25, new_landmark_max_turn_dps=20.0))
        self.map.set_origin(*ORIGIN)
        self.bias = [self.rng.gauss(0.0, 1.0), self.rng.gauss(0.0, 1.0)]
        self.next_fix, self.fix, self.was = 0.0, None, []
        self.yaw, self.yaw_noise, self.turn, self.v = start[1], 0.0, 0.0, 0.0

    def sense(self, dt):
        ctx, rng = self.ctx, self.rng
        for i in (0, 1):
            self.bias[i] += -self.bias[i] * dt / 60.0 + rng.gauss(0.0, math.sqrt(dt / 30.0))
        self.was = (self.was + [(ctx.now, self.xy)])[-10:]
        if ctx.now >= self.next_fix:
            self.next_fix += FIX_S
            old = [xy for t, xy in self.was if t <= ctx.now - LATE_S + 1e-6] or [self.xy]
            self.fix = tuple(old[-1][i] + self.bias[i] + rng.gauss(0.0, 0.15) for i in (0, 1))
        self.yaw_noise += -self.yaw_noise * dt / 3.0 + rng.gauss(0.0, 1.5 * math.sqrt(dt / 1.5))
        behind = (self.yaw + self.yaw_noise - ctx.heading + 180.0) % 360.0 - 180.0
        ctx.heading = (ctx.heading + dt / 0.35 * behind) % 360.0
        ctx.boat_xy = self.fix

    def centre(self):
        h = math.radians(self.yaw)
        return (self.xy[0] + 0.46 * math.sin(h), self.xy[1] + 0.46 * math.cos(h))

    def look(self):
        ctx, rng = self.ctx, self.rng
        ctx.detections, ctx.detections_time = [], ctx.now
        for name, xy, _ in self.things:
            d = math.dist(xy, self.xy)
            off = (math.degrees(math.atan2(xy[0] - self.xy[0], xy[1] - self.xy[1]))
                   - self.yaw + 180.0) % 360.0 - 180.0
            if d > 12.0 or abs(off) > 55.0 or d < 0.5 or rng.random() > min(0.95, 6.0 / d):
                continue
            r, b = d * (1.0 + rng.gauss(-0.01, 0.0033 * d)), math.radians(ctx.heading + off)
            ctx.detections.append(dict(
                box(name, (self.fix[0] + r * math.sin(b), self.fix[1] + r * math.cos(b))),
                distance_m=d, edge=abs(off) > 51.0))
        self.map.add_frame(ctx.detections, ctx.now, self.turn)
        ctx.landmarks = self.map.snapshot()

    def run(self, seconds=300.0, dt=0.04):
        ctx, state, step = self.ctx, RUNNING, 0
        self.sense(dt)
        self.task.start(ctx)
        while ctx.now < seconds:
            self.sense(dt)
            if step % 2 == 0:
                self.look()
            step += 1
            state, cmd = self.task.step(ctx)
            if state != RUNNING:
                break
            fwd, yaw = cmd or (1500, 0)
            self.turn += dt / 0.4 * (max(-60.0, min(60.0, yaw * 0.25)) - self.turn)
            self.v += dt / 0.8 * (boat_speed(fwd) - self.v)
            self.yaw = (self.yaw + self.turn * dt) % 360.0
            h = math.radians(self.yaw)
            self.xy = (self.xy[0] + self.v * math.sin(h) * dt,
                       self.xy[1] + self.v * math.cos(h) * dt)
            ctx.speed, ctx.now = abs(self.v) + self.rng.gauss(0.0, 0.05), ctx.now + dt
            c = self.centre()
            self.track.append((ctx.now, c, self.task.phase, self.v))
            for name, xy, r in self.things:
                dx, dy = xy[0] - c[0], xy[1] - c[1]
                along = dx * math.sin(h) + dy * math.cos(h)
                across = dx * math.cos(h) - dy * math.sin(h)
                gap = math.hypot(max(abs(along) - 0.85, 0.0), max(abs(across) - 0.39, 0.0)) - r
                if gap < self.gap:
                    self.gap, self.gap_at = gap, (name, self.task.phase, round(ctx.now, 1))
        return state


@pytest.mark.parametrize('seed', [1, 36, 63, 72, 75, 86])
def test_task2_with_real_sensors_touches_nothing(seed):
    task = SprintTask(CFG, SprintConfig(hint=hint_for(AFTER_MARINA, START)),
                      log=lambda m: None)
    w = RealSensors(AFTER_MARINA, task, seed=seed)
    assert w.run() == DONE
    assert abs(swept_round(w.track, BLUE)) >= 340.0
    assert w.gap > 0.25, w.gap_at


@pytest.mark.parametrize('seed', [2, 5])
def test_without_a_hint_the_search_stays_round_where_it_began(seed):
    task = SprintTask(CFG, SprintConfig(), log=lambda m: None)
    w = RealSensors(AFTER_MARINA, task, seed=seed)
    w.run()
    assert 'start' in task.result, 'START not found'
    assert max(math.dist(c, AFTER_MARINA[0]) for _, c, phase, _ in w.track
               if phase == 'find') < 45.0


class Readiness:
    """The readiness run as the navigator drives it, for the boat above."""

    phase = 'run'

    def start(self, ctx):
        self.run = RoboBoatRun(RunConfig(task_order=(), gates_back=False),
                               default_phases(CFG, ends_there=True))
        self.model, self.began = CourseModel(), ctx.boat_xy

    def step(self, ctx):
        ctx.course = self.model.view(ctx.landmarks,
                                     self.run.memory.get('start_xy') or self.began,
                                     self.run.memory.get('t1_heading'))
        cmd = self.run.step(ctx, True)
        return (DONE if self.run.phase == FINISHED else RUNNING), cmd


def through_the_gates(width, spacing, seed, second=True):
    """Drive the Proof of Readiness gates (2027 Primer page 11) from 8 m before the first."""
    task = Readiness()
    w = RealSensors(((0.7 * (seed % 3 - 1), -8.0), 5.0 * (seed % 5 - 2)), task, seed=seed)
    w.things = [('pole_red', (-width / 2.0, y), 0.23) for y in (0.0, spacing)[:1 + second]]
    w.things += [('pole_green', (width / 2.0, y), 0.23) for y in (0.0, spacing)[:1 + second]]
    state = w.run(seconds=120.0)
    crossed = [[a[1][0] for a, b in zip(w.track, w.track[1:]) if (a[1][1] < y) != (b[1][1] < y)]
               for y in (0.0, spacing)]
    return state, w, crossed, [(k, d.get('phase')) for _, k, d in task.run.events]


@pytest.mark.parametrize('spacing', [7.62, 15.0, 30.5])
@pytest.mark.parametrize('width', [2.5, 3.05])
def test_through_both_primer_gates_and_stopped_past_them(width, spacing):
    """Until 2026-12-23 a 2.5 m gate was no gate and one 20 m on was never found."""
    for seed in range(3):
        state, w, crossed, events = through_the_gates(width, spacing, seed)
        assert state == DONE and ('phase_done', 'T1_ENTRY') in events
        assert [len(c) for c in crossed] == [1, 1]           # in through both, once
        assert all(abs(c[0]) < width / 2.0 - 0.39 for c in crossed)
        assert w.gap > 0.1, w.gap_at
        assert 3.0 < w.centre()[1] - spacing < 8.0


def test_no_second_gate_the_run_ends_instead_of_waiting():
    state, w, _, events = through_the_gates(2.5, 60.0, 1, second=False)
    assert state == DONE and ('phase_skipped', 'T1_ENTRY') in events
    assert w.ctx.now < 60.0
