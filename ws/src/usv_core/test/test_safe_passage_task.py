"""
usv_core.safe_passage_task: Task 1 from start to end, on a rough boat model.

The boat: speed from the forward PWM, turn rate from the yaw PWM, as in test_roboboat_drive.
The map grows as the boat looks: a beacon appears once it has been within 12 m and 55 deg of
the bow while the boat turned slower than 20 deg/s, its light known 2.5 s of watching later
(red and green 1.2 s: a few lit frames tell). `drift`: the GPS is off by this (east, north)
from some time on, and so are the boxes, not what was mapped before.
The referee (side_path.Referee) watches the true hull centre; the side rule holds for the
transit (on a lap round the ENTRY or EXIT buoys come abeam on both sides).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_safe_passage_task.py -v
"""

import math

import pytest
from usv_core import side_path
from usv_core.nav_config import NavConfig
from usv_core.roboboat_drive import BACK_PWM, peer_marks
from usv_core.roboboat_run import DONE, RunContext, RUNNING
from usv_core.safe_passage_task import Coverage, Placer, SafePassage, SafePassageConfig, \
    SHIFT_MAX_M, SideDrive
from usv_core.side_path import Referee
from usv_core.world_map import latlon

CFG = NavConfig()
ORIGIN = (27.37, -82.45)
LIGHT = {'entry': 'blue_flashing', 'exit': 'blue_steady', 'red': 'red', 'green': 'green',
         'off': 'off'}
# courses/roboboat_2027.yaml, Task 1 as the Primer draws it, and the competition start
PRIMER = [((-138.27, 39.59), 'entry'), ((-111.31, 29.43), 'exit'),
          ((-137.23, 47.35), 'green'), ((-123.71, 50.15), 'off'), ((-114.19, 46.79), 'red'),
          ((-127.47, 39.59), 'red'), ((-109.15, 39.03), 'green'), ((-137.23, 29.19), 'red'),
          ((-121.15, 31.03), 'green'), ((-128.11, 22.79), 'off')]
PRIMER_START = ((-145.63, 31.42), 42.0)
# task1_field.py, 30 x 22 m, seeds 2 and 56; the boat 11 m before the ENTRY
FIELDS = {
    2: [((0.0, 0.0), 'entry'), ((30.0, -4.6), 'exit'), ((22.0, 6.2), 'green'),
        ((16.4, 9.1), 'green'), ((27.0, 8.2), 'off'), ((13.4, 3.8), 'red'),
        ((21.1, 0.6), 'red'), ((5.3, -5.9), 'off'), ((8.6, 1.1), 'red'),
        ((7.8, 7.3), 'green')],
    56: [((0.0, 0.0), 'entry'), ((30.0, 0.3), 'exit'), ((29.8, -6.4), 'off'),
         ((19.7, 7.7), 'green'), ((13.1, 3.8), 'red'), ((4.7, 8.8), 'off'),
         ((9.1, 7.8), 'green'), ((18.8, 3.7), 'red'), ((8.4, 1.1), 'red'),
         ((14.2, 8.1), 'green')],
}
FIELD_START = ((-7.4, -8.2), 42.0)


def boat_speed(fwd):
    return (fwd - 1500) / 180.0 * 1.3 if fwd >= 1500 else (fwd - 1500) / 150.0 * 0.7


class World:
    """The true field and boat, and the map the boat has built of it."""

    def __init__(self, buoys, start, task, changes=(), drift=None):
        self.buoys, self.task = list(buoys), task
        self.drift, self.off = drift, (0.0, 0.0)     # drift: (from when, (east, north))
        self.changes = list(changes)          # (within_m, point, {index: new role})
        self.xy = start[0]                           # the antenna, truly
        self.ctx = RunContext(now=0.0, boat_xy=start[0], heading=start[1], speed=0.0,
                              map_origin=ORIGIN, memory={})
        self.watched, self.known, self.last_seen, self.places = {}, {}, {}, {}
        self.referee, self.nearest, self.reports, self.lost = Referee(), 99.0, [], []
        self.turned, self._angle = {'entry': 0.0, 'exit': 0.0}, None   # ccw +, per lap

    def centre(self):
        h = math.radians(self.ctx.heading)
        return (self.xy[0] + 0.46 * math.sin(h), self.xy[1] + 0.46 * math.cos(h))

    def look(self, dt, rate):
        ctx = self.ctx
        ctx.detections, ctx.detections_time = [], ctx.now
        for i, (xy, role) in enumerate(self.buoys):
            d = math.dist(xy, self.xy)
            off = (math.degrees(math.atan2(xy[0] - self.xy[0], xy[1] - self.xy[1]))
                   - ctx.heading + 180.0) % 360.0 - 180.0
            if d > 12.0 or abs(off) > 55.0:
                continue
            lat, lon = latlon(xy[0] + self.off[0], xy[1] + self.off[1], *ORIGIN)
            ctx.detections.append({'class_name': 'beacon_off', 'position_ok': True,
                                   'lat': lat, 'lon': lon})
            if abs(rate) > 20.0 and i not in self.watched:
                continue
            self.last_seen[i] = ctx.now
            self.places.setdefault(i, (xy[0] + self.off[0], xy[1] + self.off[1]))
            if self.known.get(i) not in (None, role):
                self.watched[i] = 0.0                       # it changed: 2.5 s to notice
            self.known.setdefault(i, None)
            self.watched[i] = self.watched.get(i, 0.0) + dt
            if self.watched[i] >= (1.2 if role in ('red', 'green') else 2.5):
                self.known[i] = role
        ctx.landmarks = []
        for i in self.watched:
            xy, role = self.places[i], self.known[i]
            lat, lon = latlon(xy[0], xy[1], *ORIGIN)
            ctx.landmarks.append({
                'id': i, 'kind': 'beacon', 'color': LIGHT.get(role, ''), 'east': xy[0],
                'north': xy[1], 'lat': lat, 'lon': lon, 'confirmed': True,
                'sightings': 30, 'last_seen': self.last_seen[i]})

    @property
    def wrong(self):
        return [p for p in self.referee.wrong if p['at'][0] == 'transit']

    def run(self, seconds=300.0, dt=0.04):
        ctx, rate, state = self.ctx, 0.0, RUNNING
        self.task.start(ctx)
        while ctx.now < seconds:
            if self.drift is not None and ctx.now >= self.drift[0]:
                self.off = self.drift[1]
            ctx.boat_xy = (self.xy[0] + self.off[0], self.xy[1] + self.off[1])
            c = self.centre()
            for ch in list(self.changes):
                if math.dist(c, ch[1]) <= ch[0]:
                    self.changes.remove(ch)
                    for i, role in ch[2].items():
                        self.buoys[i] = (self.buoys[i][0], role)
            self.look(dt, rate)
            state, cmd = self.task.step(ctx)
            self.reports += self.task.take_reports()
            if state != RUNNING:
                break
            fwd, yaw = cmd or (1500, 0)
            rate = max(-60.0, min(60.0, yaw * 0.25))
            ctx.heading = (ctx.heading + rate * dt) % 360.0
            v, h = boat_speed(fwd), math.radians(ctx.heading)
            self.xy = (self.xy[0] + v * math.sin(h) * dt, self.xy[1] + v * math.cos(h) * dt)
            ctx.speed, ctx.now = v, ctx.now + dt
            c = self.centre()
            self.referee.update((*c, math.radians(90.0 - ctx.heading)),
                                [(i, xy, role) for i, (xy, role) in enumerate(self.buoys)],
                                at=(self.task.phase, round(ctx.now, 1)))
            self.nearest = min([self.nearest] + [math.dist(c, xy) for xy, _ in self.buoys])
            self.turn(c)
        return state

    def turn(self, c):
        """Add up the angle round the buoy of the lap being sailed, from its true place."""
        lap = self.task.phase
        if lap not in self.turned:
            self._angle = None
            return
        xy = [xy for xy, role in self.buoys if role == lap][-1]
        a = math.degrees(math.atan2(c[1] - xy[1], c[0] - xy[0]))
        if self._angle is not None:
            self.turned[lap] += (a - self._angle + 180.0) % 360.0 - 180.0
        self._angle = a


def passage(buoys, start, hint=(11.0, 0.0), changes=(), seconds=300.0, drift=None):
    w = World(buoys, start, SafePassage(CFG, SafePassageConfig(entry_hint=hint)), changes,
              drift)
    return w.run(seconds), w


def check(state, w):
    assert state == DONE, (w.task.phase, w.ctx.now, w.ctx.boat_xy)
    assert not w.wrong
    assert w.nearest > 0.9                          # 0.65 m touches
    assert w.turned['entry'] <= -355.0              # clockwise
    assert w.turned['exit'] >= 355.0                # counter-clockwise
    assert 'no_way' not in w.task.result


def test_the_primer_field():
    state, w = passage(PRIMER, PRIMER_START)
    check(state, w)
    assert w.ctx.now < 200.0
    points = {r['fields']['point']: r for r in w.reports if 'point' in r.get('fields', {})}
    assert set(points) == {'entry', 'exit'}
    lat, lon = latlon(*PRIMER[1][0], *ORIGIN)
    assert points['exit']['lat'] == pytest.approx(lat)
    events = [r['fields']['event'] for r in w.reports if r['type'] == 'passage']
    assert events == ['entry_circled', 'exit_circled']
    objects = [r['fields']['id'] for r in w.reports if r['type'] == 'object']
    assert len(objects) == len(set(objects)) >= 5   # each beacon once


@pytest.mark.parametrize('seed', sorted(FIELDS))
def test_random_fields(seed):
    check(*passage(FIELDS[seed], FIELD_START))


def test_without_a_hint_and_with_a_wrong_one():
    check(*passage(FIELDS[2], FIELD_START, hint=None))
    check(*passage(FIELDS[2], ((-7.4, -8.2), 150.0), hint=None))     # looking the other way
    check(*passage(FIELDS[2], FIELD_START, hint=(8.0, 9.0)))


@pytest.mark.parametrize('when', [3.0, 45.0, 70.0])
def test_the_gps_drifting_while_it_goes(when):
    # sp_s1: the GPS 2.7 m off what it was; the buoys in view put it right again
    check(*passage(FIELDS[2], FIELD_START, drift=(when, (1.2, -1.6))))


@pytest.mark.parametrize('off, left', [((5.5, -2.0), 0.0), ((9.0, 0.0), 9.0 - SHIFT_MAX_M)])
def test_the_map_is_moved_as_far_as_the_gps_drifted(off, left):
    """lidar_s1: mapped at one GPS error, 5.5 m from the next; more than the limit stays off."""
    mapped = {1: (0.0, 6.0), 2: (3.0, 8.0)}
    ctx = RunContext(now=0.0, boat_xy=(0.0, 0.0), heading=0.0, speed=0.0, map_origin=ORIGIN,
                     memory={})
    ctx.landmarks = [{'id': i, 'kind': 'beacon', 'color': 'red', 'east': xy[0],
                      'north': xy[1], 'confirmed': True} for i, xy in mapped.items()]
    placer = Placer()
    for k in range(900):
        part = min(1.0, k / 600.0)                  # over 40 s, 15 frames a second
        drift = (off[0] * part, off[1] * part)
        ctx.now = ctx.detections_time = k / 15.0
        ctx.boat_xy = drift
        ctx.detections = []
        for x, y in mapped.values():
            lat, lon = latlon(x + drift[0], y + drift[1], *ORIGIN)
            ctx.detections.append({'class_name': 'beacon_red', 'position_ok': True,
                                   'lat': lat, 'lon': lon})
        placer.update(ctx)
    assert max(map(abs, placer.shift)) <= SHIFT_MAX_M
    for i, (x, y) in mapped.items():
        now = (x + off[0], y + off[1])
        if left:
            assert i not in placer.at or math.dist(placer.at[i], now) > left - 2.6
        else:
            assert math.dist(placer.at[i], now) < 0.3


def test_the_placer_goes_by_the_maps_own_drift_while_it_sees_nothing():
    """shift_s1 (2026-12-26): 6 m off, further than a box is matched; now the map says so."""
    ctx = RunContext(now=0.0, boat_xy=(0.0, 0.0), heading=0.0, speed=0.0, map_origin=ORIGIN,
                     map_drift=(3.0, -5.0), memory={})
    ctx.landmarks = [{'id': 1, 'kind': 'beacon', 'color': 'red', 'east': 0.0, 'north': 9.0,
                      'confirmed': True}]

    def step(seconds, box=None):
        for _ in range(int(seconds * 15)):
            ctx.now += 1.0 / 15.0
            ctx.detections, ctx.detections_time = [], ctx.now
            if box is not None:
                lat, lon = latlon(*box, *ORIGIN)
                ctx.detections = [{'class_name': 'beacon_red', 'position_ok': True,
                                   'lat': lat, 'lon': lon}]
            placer.update(ctx)
    placer = Placer()
    step(0.1)
    assert placer.at[1] == (3.0, 4.0)
    step(6.0, box=(3.8, 4.0))                   # the camera knows better: its word
    assert math.dist(placer.at[1], (3.8, 4.0)) < 0.2
    ctx.map_drift = (4.5, -5.0)
    step(1.0)                                   # ... which holds for a moment
    assert placer.shift[0] < 4.0
    step(2.0)
    assert placer.shift == (4.5, -5.0)


def test_a_blue_light_that_never_says_which_it_is_does_not_hold_the_boat():
    """passage_sim (2026-12-26): a buoy mapped twice; the boat stood by it for good."""
    LIGHT['blue?'] = 'blue'
    still = [0.0, 0.0]                          # standing for so long now, at most

    class Watched(World):
        def turn(self, c):
            super().turn(c)
            waits = self.task.phase == 'transit' and abs(self.ctx.speed) < 0.1
            still[0] = still[0] + 0.04 if waits else 0.0
            still[1] = max(still)
    try:
        never = [(xy, 'blue?' if role == 'exit' else role) for xy, role in FIELDS[2]]
        w = Watched(never, FIELD_START, SafePassage(CFG, SafePassageConfig(entry_hint=(11, 0))))
        assert w.run(170.0) == RUNNING and w.task.phase == 'transit'
    finally:
        del LIGHT['blue?']
    assert w.task.result['blue_left'] >= 1 and w.nearest > 0.9
    assert 8.0 < still[1] < 15.0


def test_a_flashing_entry_seen_for_steady_is_not_circled_again():
    w = World(FIELDS[2], FIELD_START, SafePassage(CFG, SafePassageConfig((11.0, 0.0))))
    w.run(seconds=40.0)
    assert w.ctx.memory['task1']['entry_circled']
    w.buoys[0] = (w.buoys[0][0], 'exit')               # what a short look might say
    w.known[0] = 'exit'
    state = w.run(seconds=200.0)
    assert state == DONE and math.dist(w.task.move.target, w.buoys[1][0]) < 1.0


def test_the_exit_moves_and_colours_swap_on_the_way():
    buoys = list(FIELDS[56])
    buoys[2] = ((29.8, -9.4), 'off')
    change = (6.0, (15.0, 0.0), {1: 'off', 2: 'exit', 7: 'green', 3: 'red'})
    state, w = passage(buoys, FIELD_START, changes=[change])
    assert state == DONE and w.turned['exit'] >= 355.0
    # (a buoy that swaps as the boat is beside it is wrong at once; 9e)


def test_put_aside_after_the_entry_it_goes_on_from_there():
    w = World(FIELDS[2], FIELD_START, SafePassage(CFG, SafePassageConfig((11.0, 0.0))))
    w.run(seconds=60.0)
    while not w.ctx.memory['task1'].get('entry_circled'):
        w.run(seconds=w.ctx.now + 5.0)
    turned = w.turned['entry']
    w.task.start(w.ctx)
    assert w.task.phase == 'transit'
    assert w.run(seconds=w.ctx.now + 200.0) == DONE
    assert w.turned['entry'] == turned              # the ENTRY is not circled again


def test_coverage_is_what_the_camera_saw():
    cover = Coverage()
    cover.look(0.0, (0.0, 0.0), 0.0)                # facing north
    assert cover.cell((0.0, 8.0)) in cover.seen and cover.cell((0.0, -8.0)) not in cover.seen
    n = len(cover.seen)
    cover.look(0.2, (0.0, 0.0), 90.0)               # swung there: too fast to map anything
    assert len(cover.seen) == n
    point = cover.next_point((0.0, 0.0), (0.0, 0.0), [(0.0, 9.0)])
    assert math.dist(point, (0.0, 9.0)) <= 10.0 and cover.cell(point) not in cover.seen


def test_the_lap_is_smaller_where_another_buoy_stands_near():
    buoys = list(FIELDS[2])
    buoys[4] = ((30.0, -0.6), 'off')                # 4 m from the EXIT
    state, w = passage(buoys, FIELD_START)
    check(state, w)
    assert w.task.move.radius_m == 2.5


def test_turning_back_it_stops_and_turns_on_the_spot():
    side = SideDrive(CFG, lambda ctx: [])
    ctx = RunContext(now=0.0, boat_xy=(0.0, 0.0), heading=0.0, speed=1.3, map_origin=ORIGIN)
    side.start(ctx)
    side.aim((0.0, -12.0))                          # straight behind
    commands, turned = [], 0.0
    while ctx.now < 12.0 and abs(turned) < 150.0:
        state, cmd = side.step(ctx)
        assert state == RUNNING
        commands.append(cmd)
        rate = max(-60.0, min(60.0, cmd[1] * 0.25))
        turned += rate * 0.04
        ctx.heading = (ctx.heading + rate * 0.04) % 360.0
        ctx.now += 0.04
    assert commands[0] == (BACK_PWM, 0)             # stops first
    spin = [c for c in commands if c[0] == CFG.base_pwm and abs(c[1]) == CFG.spot_turn_pwm]
    assert len(spin) > 40 and len({c[1] for c in spin}) == 1     # one way round


def test_the_way_keeps_off_the_other_boat():
    """fleet_s2: the side path keeps off a boat heard lately ('boat'), not off a stale one."""
    state, w = passage(PRIMER, PRIMER_START)
    w.ctx.peers = [{'name': 'azure', 'number': 1, 'xy': (3.0, 4.0), 'age_s': 0.3},
                   {'name': 'old', 'number': 3, 'xy': (9.0, 9.0), 'age_s': 9.0}]
    keep = w.task._keep_off(w.ctx)
    assert ((3.0, 4.0), 'boat') in keep and not [r for xy, r in keep if xy == (9.0, 9.0)]
    assert len(keep) == len(w.task._buoys(w.ctx)) + 1


def test_leaving_beside_the_other_boat_the_turn_does_not_cut_into_it():
    """
    Leaving beside the other boat, the turn onto the path does not cut into it.

    fleet_s3 (2026-12-03), at 1064 s: Marine 4.5 m north of Azure, facing it (167 deg), off
    to Task 1's ENTRY 30 m south-west; with 2.4 m the path ran along that edge, the turn onto
    it cut inside and Marine drove into Azure.
    """
    azure = (0.0, 0.0)
    ctx = RunContext(now=0.0, boat_xy=(0.2, 4.5), heading=167.0, speed=0.0, map_origin=ORIGIN,
                     memory={}, peers=[{'name': 'azure', 'number': 1, 'xy': azure,
                                        'age_s': 0.3}])
    side = SideDrive(CFG, peer_marks, lookahead_m=2.0)
    side.start(ctx)
    side.aim((-24.0, -14.0), 2.5, clockwise=True)
    near, dt = [], 0.04
    while ctx.now < 60.0:
        state, cmd = side.step(ctx)
        if state != RUNNING:
            break
        fwd, yaw = cmd or (1500, 0)
        # Turning under way as slowly as Marine did there (167 to 205 deg in 10 s); with the
        # old 2.4 m this comes within 1.35 m (fleet_s3: 1.2 m, touching)
        ctx.heading = (ctx.heading + max(-60.0, min(60.0, yaw * 0.05)) * dt) % 360.0
        v, h = boat_speed(fwd), math.radians(ctx.heading)
        ctx.boat_xy = (ctx.boat_xy[0] + v * math.sin(h) * dt,
                       ctx.boat_xy[1] + v * math.cos(h) * dt)
        ctx.speed, ctx.now = v, ctx.now + dt
        near.append(math.dist(side.here(ctx), azure))
    assert state == DONE
    assert min(near) > 2.4, min(near)            # hull centre to antenna: two hulls apart


def _legs(points):
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, round(math.dist(a, b)))
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0] + k / n * (b[0] - a[0]), a[1] + k / n * (b[1] - a[1]), h)
                for k in range(n)]
    return out + [(*points[-1], out[-1][2])]


def _planned(start, goal, buoys, prefer):
    p = side_path.Planner(start, goal, buoys, prefer=prefer)
    while not p.run():
        pass
    return p


@pytest.mark.parametrize('up, more, held', [
    (2.0, [], True),                               # the other side, about as long: kept
    (8.0, [], False),                              # going on is 8.8 m longer: the new way
    (2.0, [((10.0, 2.5), 'off')], False),          # a buoy now known on the way: the new way
])
def test_a_new_plan_round_the_other_side_is_taken_only_if_much_shorter(up, more, held):
    """
    A new plan round the other side of a buoy is taken only if much shorter.

    fleet_s5 (2026-12-03), 263-311 s: by the EXIT two ways cost about the same, the
    cheaper one changed as the boat moved, and every change was a stop and a turn.
    """
    buoys = [((10.0, 0.05), 'off')] + more
    side = SideDrive(CFG, lambda ctx: buoys, hold_m=6.0)
    side.start(RunContext(now=0.0, boat_xy=(0.0, 0.0), heading=0.0, speed=1.0,
                          map_origin=ORIGIN))
    side.poses = _legs([(0, 0), (5, up), (15, up), (20, 0)])
    pose = (0.0, 0.0, side.poses[0][2])
    below = _legs([(0, 0), (5, -2), (15, -2), (20, 0)])
    planner = _planned(pose, (20.0, 0.0), buoys, below)
    assert min(y for x, y, _ in planner.path if 9.0 < x < 11.0) < -1.0
    rest = side._hold(pose, planner, planner.path)
    assert (rest is not None) == held
    if held:
        assert rest == side.poses


class FarCamera(World):
    """The camera also boxes the blue lights 12-20 m off, which the map does not take."""

    def look(self, dt, rate):
        super().look(dt, rate)
        ctx = self.ctx
        for xy, role in self.buoys:
            d = math.dist(xy, self.xy)
            off = (math.degrees(math.atan2(xy[0] - self.xy[0], xy[1] - self.xy[1]))
                   - ctx.heading + 180.0) % 360.0 - 180.0
            if role in ('entry', 'exit') and 12.0 < d <= 20.0 and abs(off) <= 55.0:
                lat, lon = latlon(xy[0] + self.off[0], xy[1] + self.off[1], *ORIGIN)
                ctx.detections.append({'class_name': 'beacon_blue', 'position_ok': True,
                                       'lat': lat, 'lon': lon})


@pytest.mark.parametrize('buoys, start', [(PRIMER, PRIMER_START)] +
                         [(FIELDS[k], FIELD_START) for k in sorted(FIELDS)])
def test_the_exit_seen_far_off_is_where_it_looks(buoys, start):
    """rally_s3: Marine saw the EXIT at 17 m, searched beyond green_b, passed it wrong."""
    w = FarCamera(buoys, start, SafePassage(CFG, SafePassageConfig(entry_hint=(11.0, 0.0))))
    check(w.run(), w)
    exit_xy = [xy for xy, role in buoys if role == 'exit'][0]
    assert math.dist(w.ctx.memory['found']['task1_exit'], exit_xy) < 1.0   # for the other boat


def test_the_far_light_and_the_other_boats_exit():
    task = SafePassage(CFG)
    ctx = RunContext(now=0.0, boat_xy=(0.0, 0.0), heading=0.0, map_origin=ORIGIN,
                     memory={})
    ctx.memory['task1'] = {'reported': {}, 'entry_circled': True}
    task.start(ctx)
    assert task.phase == 'transit'                    # far lights are taken only there
    task.memory['entry_xy'] = (0.0, -5.0)
    peer_exit = (10.0, 20.0)
    ctx.peers = [{'found': {'task1_exit': peer_exit}}]
    assert task._far_exit(ctx) == peer_exit           # nothing seen: the other boat's

    def frame(t, *places):
        ctx.now = ctx.detections_time = t
        ctx.detections = [{'class_name': 'beacon_blue', 'position_ok': True,
                           'lat': latlon(*p, *ORIGIN)[0], 'lon': latlon(*p, *ORIGIN)[1]}
                          for p in places]
        task._see_far(ctx)

    frame(0.1, (0.0, -12.0))                           # by the ENTRY, behind: not it
    frame(0.2, (5.0, 5.0))                             # within the map's reach: not far
    assert task.far is None
    for k in range(3):
        frame(0.3 + 0.1 * k, (2.0, 16.0))
    assert math.dist(task._far_exit(ctx), (2.0, 16.0)) < 0.1     # its own, seen, first
    ctx.boat_xy = (2.0, 14.0)                          # there and no EXIT on the map
    assert task._far_exit(ctx) == peer_exit
    ctx.boat_xy = (10.0, 18.5)
    assert task._far_exit(ctx) is None                 # nor there


def test_the_entry_seen_far_off_is_not_taken_for_the_exit():
    """rally_s4: the ENTRY's light seen far while finding it; after its lap, 28 s held."""
    (x, y), hdg = FIELD_START
    h = math.radians(hdg)
    start = ((x - 8.0 * math.sin(h), y - 8.0 * math.cos(h)), hdg)     # 19 m before it
    w = FarCamera(FIELDS[2], start, SafePassage(CFG, SafePassageConfig(entry_hint=(19.0, 0.0))))
    check(w.run(), w)
    assert w.ctx.now < 150.0


def test_forget_keeps_where_the_entry_was_and_nothing_else():
    from usv_core.safe_passage_task import SafePassage
    memory = {'task1': {'entry_circled': True, 'entry_xy': (3.0, 4.0), 'entry_id': 7,
                        'hint': (1.0, 1.0), 'reported': {5: 'red'}}, 'other': 1}
    SafePassage.forget(memory)
    assert memory == {'task1': {'reported': {5: 'red'}, 'hint': (3.0, 4.0)}, 'other': 1}


def test_a_leg_ending_on_the_other_boat_is_moved_out_of_its_room():
    """badge_s4: Marine's leg to the marina ended on Azure at Task 2's START; it stood 15 s."""
    from usv_core import side_path
    from usv_core.safe_passage_task import leg_clear, LEG_CLEAR_M
    r = side_path.KEEPS_M[0] + side_path.BOAT_EXTRA_M + LEG_CLEAR_M
    moved = leg_clear((0.0, 20.0), [((1.0, 20.0), 'boat'), ((5.0, 5.0), 'red')])
    assert abs(math.dist(moved, (1.0, 20.0)) - r) < 1e-6 and moved[0] < 0.0
    assert leg_clear((0.0, 20.0), [((0.0, 30.0), 'boat'), ((0.0, 20.5), 'red')]) == (0.0, 20.0)
