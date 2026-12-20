"""
Task 2, Emergency Response Sprint, Core (RoboBoat 2027, step 12).

  find    the START: the numbered RoboBuoy whose indicator is green, indicator_green (Baris's
          label: the RoboBuoy and its indicator one box; 2026-12-10). The marina's indicator
          is the same cylinder without the RoboBuoy (just_green), but YOLO may take it for
          indicator_green (fleet_s8 took the marina's green bay for the START), and Task 1's
          RoboBuoys are the same pyramid. So, as Baris put it (2026-12-10), a green indicator
          within ZONE_M of what is the marina's (just_*, its windows, MARINA_M of where the
          boat docked) or Task 1's (a confirmed beacon) is theirs and not looked at; of the
          others the one nearest the hint (else the boat) is taken, and dropped if it turns
          out to be in such a zone (the boat then looks at the next). Towards the hint if
          there is one (ahead, left of where the run started), else where the camera has
          not looked yet
  start   to START_PASS_M beside it, on the side the target lies (or the field: the other
          Task 2 buoys seen); the sprint's clock starts there
  target  to the ring round the Polyform buoy of the colour asked (decided 2026-12-09:
          a parameter, blue by default, as the Primer drawing goes round the blue one;
          RoboCommand may say it later). Until it is on the map: where the camera has not
          looked yet, away from the START into the field
  circle  once round it (Circle, LAPS for the GPS drift), counter-clockwise by default
  out     back past the START, START_PASS_M on its far side from the target (decided
          2026-12-09: the drawing comes back down that way); the sprint's clock stops

Where the field is: the map's places moved by what the camera sees (`shift`). rally_s3
(2026-12-14): Azure's map had Task 2 3 m off (mapped while the GPS drifted, D8); it went
round the map's blue and came 0.8 m from the real one. The boxes of the START and of the
target near their map places (CAMERA_M: one of each in the field) give the shift; the
START, the target, the ring round it and the field's buoys go by it.

Driven by side_path with every buoy an obstacle passed on either side (no colour rule
here). To the target once it is on the map, and out, at sprint_share of the cruise PWM: the
task is a sprint (the Primer: "with speed"; how it is scored is a handbook question).

A report at the end: object task2, the target's colour, the sprint's time. ROS-free, unit
tested (test/test_sprint_task.py).
"""

from dataclasses import dataclass
import math

from usv_core.roboboat_drive import (AVOID_RANGE_M, Circle, detections_xy, DriveTo,
                                     found_here, OBSTACLE_RADIUS_M, peer_found, peer_marks,
                                     peer_near, placed_objects, seen_objects)
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.safe_passage_task import Coverage, SideDrive

START_PASS_M = 3.0            # passed this far beside the START (going in and out)
OUT_PAST_M = 2.0              # going out, on this far past the START's line
LAPS = 1.08                   # a whole turn and what the GPS drift may take off it
LEG_M = 20.0                  # far goals planned to in legs this long
NO_WAY_S = 10.0               # no path this long: DriveTo round the obstacles instead
FIELD_M = 30.0                # the field: Task 2 buoys this near the START
ZONE_M = 3.0                  # a green indicator this near the marina's or Task 1's is theirs
MARINA_M = 5.0                # ... or this near where the boat docked (memory marina_xy)
FIX_M = 8.0                   # the point beside the START is fixed once this near it
PEER_M = 5.0                  # the other boat this near the ring round the target: wait ...
WAIT_M = 8.0                  # ... stopped, once this far out of the ring (decided 2026-12-10)
SEARCH_SLOW_S = 1.0           # a new way searched for this long: cruise, not sprint
PEER_SLOW_M = 10.0            # the other boat this near: cruise, not sprint (badge_s3: 1.4 m)
CAMERA_M = 6.0                # a box of the START's or the target's class this near its place
SHIFT_TAU_S = 1.0             # the shift follows the boxes this fast
STEADY_DPS = 40.0             # turning faster, the heading lags and the boxes land aside
START_CLASS = 'indicator_green'


@dataclass(frozen=True)
class SprintConfig:
    """
    Settings (navigator.yaml roboboat.sprint.*).

    hint: where the START is, (ahead, left) of the run's start; None = look for it.
    """

    hint: tuple = None
    color: str = 'blue'
    ring_m: float = 2.5
    clockwise: bool = False
    sprint_share: float = 1.6


class SprintTask:
    """The Task 2 Core behaviour; see the module's text."""

    def __init__(self, cfg, task_cfg=None, drive=None, log=None):
        self.cfg, self.drive_cfg = cfg, drive
        self.task = task_cfg or SprintConfig()
        self.log = log or (lambda msg: None)
        self.reports = []
        self.result = {}
        self.phase = None

    # ------------------------------------------------------------------ task interface
    def start(self, ctx):
        self.memory = ctx.memory
        self.cover = Coverage()
        self.look_at = None
        self.start_map = None         # the START on the map
        self.target_map = None
        self.start_xy = None          # ... and where they are, by the camera (shift)
        self.target_xy = None
        self.shift = (0.0, 0.0)
        self._frame = None            # the last frame measured, (time, heading) then
        self.placed = {}              # placed_objects' memory (the ring)
        self.sprint_from = None
        self.out_xy = None            # where the way out ends (its side fixed when it begins,
        self.out_rel = None           # ... then kept this far from the START as it moves)
        self.in_xy = None             # beside the START going in (fixed FIX_M from it)
        self.seen = []                # seen_objects' memory
        self.side = SideDrive(self.cfg, self._keep_off, self.drive_cfg, leg_m=LEG_M,
                              open_cost=0.0)
        self.fallback = None
        self.move = None
        self.result = {}
        self._enter(ctx, 'find')

    def step(self, ctx):
        if ctx.boat_xy is None:
            return RUNNING, None
        self.cover.look(ctx.now, ctx.boat_xy, ctx.heading)
        # Until it goes round the target: a green taken before what is round it was seen
        if self.start_map is not None and self.phase in ('find', 'start', 'target') \
                and self._taken(ctx, self.start_map):
            self.log("task2: that green was the marina's or Task 1's, not the START")
            self.start_map = None
            found_here(ctx, 'task2', None)
            self._enter(ctx, 'find')
        if self.start_map is None or self.phase == 'find':
            self.start_map = self._start_buoy(ctx) or self.start_map
        self.target_map = self._find_target(ctx) or self.target_map
        self._measure(ctx)
        self.start_xy, self.target_xy = self._moved(self.start_map), self._moved(self.target_map)
        return getattr(self, '_' + self.phase)(ctx)

    def take_reports(self):
        out, self.reports = self.reports, []
        return out

    def summary(self, ctx):
        parts = [self.phase] + [f'{k} {v}' for k, v in sorted(self.result.items())]
        return ', '.join(parts)

    # ------------------------------------------------------------------ phases
    def _enter(self, ctx, phase):
        self.phase, self.entered = phase, ctx.now
        self.log(f'task2: {phase}')
        self.side.goal = None
        self.side.start(ctx)
        self.side.cruise_offset = self._sprint() if phase == 'out' else None
        self.fallback = None
        self.look_at = None

    def _find(self, ctx):
        if self.start_xy is not None:
            self._enter(ctx, 'start')
            return RUNNING, None
        hint = self._hint(ctx)
        if hint is not None and self.cover.cell(hint) not in self.cover.seen:
            goal = hint
        else:
            if self.look_at is None or self.cover.cell(self.look_at) in self.cover.seen:
                self.look_at = self.cover.next_point(ctx.boat_xy, hint or ctx.boat_xy, [],
                                                     heading=ctx.heading)
            goal = self.look_at
        if goal is None:
            return RUNNING, None
        state, cmd = self._go(ctx, goal)
        if state == DONE:
            self.cover.seen.add(self.cover.cell(goal))
            self.look_at = None
        return RUNNING, cmd if state == RUNNING else None

    def _start(self, ctx):
        # Fixed once near: it moved as more of the field was seen and the boat went round
        # and round it (marina test: 25 s within 6 m of the START)
        goal = self.in_xy or self._beside_start(ctx, toward=True)
        if self.in_xy is None and math.dist(ctx.boat_xy, self.start_xy) < FIX_M:
            self.in_xy = goal
        state, cmd = self._go(ctx, goal)
        if state == RUNNING:
            return RUNNING, cmd
        self.sprint_from = ctx.now
        self.result['start'] = round(ctx.now, 1)
        found_here(ctx, 'task2', self.start_map)         # for the other boat
        self._enter(ctx, 'target')
        return RUNNING, None

    def _find_target(self, ctx):
        """Return where the Polyform buoy of the colour asked is on the map, or None."""
        kind = 'buoy_' + self.task.color
        found = [lm for lm in ctx.landmarks if lm['confirmed'] and lm['kind'] == kind]
        if not found:
            return None
        near = self.start_map or ctx.boat_xy
        lm = min(found, key=lambda m: math.dist((m['east'], m['north']), near))
        return (lm['east'], lm['north'])

    def _sprint(self):
        return int(self.cfg.cruise_pwm * self.task.sprint_share)

    def _target(self, ctx):
        # At speed only once the target is known: looking for it among buoys not all mapped
        # yet, a turn at speed is wide (80 test runs: 12 within 0.5 m, all while looking)
        self.side.cruise_offset = self._sprint() if self.target_xy is not None else None
        if self.target_xy is not None:
            ring = self.task.ring_m
            if peer_near(ctx, self.target_xy, ring + PEER_M) is not None and \
                    math.dist(ctx.boat_xy, self.target_xy) < ring + WAIT_M:
                if 'waited' not in self.result:
                    self.log('task2: the other boat is going round the target, waiting')
                self.result['waited'] = 1
                return RUNNING, None
            self.side.aim(self.target_xy, self.task.ring_m, self.task.clockwise)
            state, cmd = self._go(ctx, None)
            if state == RUNNING:
                return RUNNING, cmd
            self._enter(ctx, 'circle')
            self.move = Circle(self.cfg, self.target_xy, 'buoy_' + self.task.color,
                               self.task.ring_m, clockwise=self.task.clockwise, laps=LAPS,
                               drive=self.drive_cfg, avoid=True, place=self._round)
            self.move.start(ctx)
            return RUNNING, None
        # Not seen yet: into the field, away from the START
        if self.look_at is None or self.cover.cell(self.look_at) in self.cover.seen:
            centre = self.start_xy or ctx.boat_xy
            self.look_at = self.cover.next_point(ctx.boat_xy, centre, self._field(ctx),
                                                 self._along(ctx), ctx.heading)
        if self.look_at is None:
            self.cover.seen.clear()           # everything looked at: look again
            return RUNNING, None
        state, cmd = self._go(ctx, self.look_at)
        if state == DONE:
            self.cover.seen.add(self.cover.cell(self.look_at))
            self.look_at = None
        return RUNNING, cmd if state == RUNNING else None

    def _circle(self, ctx):
        state, cmd = self.move.step(ctx)
        if state == RUNNING:
            return RUNNING, cmd
        self.result['circled'] = round(self.move.swept)
        self._enter(ctx, 'out')
        return RUNNING, None

    def _out(self, ctx):
        if self.out_rel is None:
            end = self._way_out(ctx)
            self.out_rel = (end[0] - self.start_xy[0], end[1] - self.start_xy[1])
        # With the START as the camera moves it (thorough_s3, 2026-12-20: the shift moved the
        # START 3 m onto the end fixed when the way out began; 43 s round the START)
        self.out_xy = (self.start_xy[0] + self.out_rel[0], self.start_xy[1] + self.out_rel[1])
        state, cmd = self._go(ctx, self.out_xy)
        if state == RUNNING:
            return RUNNING, cmd
        took = ctx.now - (self.sprint_from or ctx.now)
        self.result['sprint_s'] = round(took, 1)
        self.log(f'task2: out past the START, sprint {took:.1f} s')
        self.reports.append({'type': 'emergency_sprint', 'lat': ctx.lat or None,
                             'lon': ctx.lon or None,
                             'fields': {'color': self.task.color, 'time_s': f'{took:.1f}'}})
        return DONE, None

    # ------------------------------------------------------------------ helpers
    def _go(self, ctx, goal):
        """Step the side drive towards goal (None: as aimed); DriveTo after NO_WAY_S."""
        if goal is not None:
            self.side.aim(goal)
        since = self.side.no_way_since
        if self.fallback is None and since is not None and ctx.now - since > NO_WAY_S:
            self.result['no_way'] = self.result.get('no_way', 0) + 1
            self.log('task2: no planned path, driving round the obstacles instead')
            ring = self.side.ring_m
            self.fallback = DriveTo(self.cfg, self.side.goal, drive=self.drive_cfg,
                                    arrive_m=ring + 0.5 if ring else 1.5)
            self.fallback.start(ctx)
        if self.fallback is not None:
            state, cmd = self.fallback.step(ctx)
            if state == RUNNING:
                return RUNNING, cmd
            self.fallback = None
            self.side.start(ctx)
            return (DONE if state == DONE else RUNNING), None
        fast = self.side.cruise_offset
        # Not at speed with the other boat near, nor on an old way while a new one is still
        # searched for (badge_s5, 2026-12-16: the yellow seen 1.2 m off its map place, the
        # search for a way round it took seconds; at speed on the old way, the hull touched it)
        if fast is not None and (peer_near(ctx, ctx.boat_xy, PEER_SLOW_M) is not None or
                                 self.side.searching_s(ctx.now) > SEARCH_SLOW_S):
            self.side.cruise_offset = None    # this step only
            self.result['slowed'] = self.result.get('slowed', 0) + 1
        state, cmd = self.side.step(ctx)
        self.side.cruise_offset = fast
        if state == SKIPPED:                  # held too often: start over, bumps forgotten
            self.result['stuck'] = self.result.get('stuck', 0) + 1
            self.side.start(ctx)
            return RUNNING, None
        return state, cmd

    def _start_buoy(self, ctx):
        """Return the START on the map (see the module's text), or None."""
        found = [(lm['east'], lm['north']) for lm in ctx.landmarks
                 if lm['confirmed'] and lm['kind'] == 'indicator' and lm['color'] == 'green']
        found = [xy for xy in found if not self._taken(ctx, xy)]
        if not found:
            return None
        near = self._hint(ctx) or ctx.boat_xy
        return min(found, key=lambda xy: math.dist(xy, near))

    def _taken(self, ctx, xy):
        """Return whether a green indicator at xy is the marina's or Task 1's (ZONE_M)."""
        marina = self.memory.get('marina_xy')
        if marina is not None and math.dist(xy, marina) < MARINA_M:
            return True
        for lm in ctx.landmarks:
            p = (lm['east'], lm['north'])
            # Confirmed only: fleet_s10 one wrong window box 0.9 m off the START (1 sighting)
            # made it the marina's, Azure dropped it at 3 m and never found it again
            if lm['confirmed'] and lm['kind'] in ('just', 'window', 'beacon'):
                if math.dist(xy, p) < ZONE_M:
                    return True
        return False

    def _field(self, ctx):
        """Return the other Task 2 buoys on the map (Polyforms, numbered RoboBuoys)."""
        out = []
        for lm in ctx.landmarks:
            xy = (lm['east'], lm['north'])
            if not lm['confirmed'] or (self.start_map and math.dist(xy, self.start_map) < 1.5):
                continue
            if lm['kind'].startswith('buoy_') or lm['kind'] == 'indicator':
                if math.dist(xy, self.start_map or ctx.boat_xy) <= FIELD_M:
                    out.append(self._moved(xy))
        return out

    def _moved(self, xy):
        """Return a map place of the field moved by the camera's shift."""
        return None if xy is None else (xy[0] + self.shift[0], xy[1] + self.shift[1])

    def _in_field(self, xy):
        centre = self.start_map or self.target_map
        return centre is not None and math.dist(xy, centre) <= FIELD_M

    def _measure(self, ctx):
        """
        Move the shift towards what this frame's boxes of the START and the target say.

        Each box nearest its place now within CAMERA_M; while turning fast, not at all.
        """
        frame = ctx.detections_time
        if ctx.map_origin is None or ctx.now - frame > 0.5 or \
                (self._frame is not None and frame == self._frame[0]):
            return
        last, self._frame = self._frame, (frame, ctx.heading)
        if last is None or frame <= last[0]:
            return
        dt = min(0.5, frame - last[0])
        if abs((ctx.heading - last[1] + 180.0) % 360.0 - 180.0) / dt > STEADY_DPS:
            return
        boxes = detections_xy(ctx)
        offs = []
        for place, name in ((self.start_map, START_CLASS),
                            (self.target_map, 'buoy_' + self.task.color)):
            if place is None:
                continue
            at = self._moved(place)
            near = [xy for n, xy in boxes if n == name and math.dist(xy, at) <= CAMERA_M]
            if near:
                box = min(near, key=lambda xy: math.dist(xy, at))
                offs.append((box[0] - place[0], box[1] - place[1]))
        if not offs:
            return
        want = (sum(o[0] for o in offs) / len(offs), sum(o[1] for o in offs) / len(offs))
        g = 1.0 - math.exp(-dt / SHIFT_TAU_S)
        self.shift = (self.shift[0] + g * (want[0] - self.shift[0]),
                      self.shift[1] + g * (want[1] - self.shift[1]))
        if math.hypot(*self.shift) > 1.0 and 'shift_m' not in self.result:
            self.log('task2: the field is off where the map has it, going by the camera')
        self.result['shift_m'] = round(math.hypot(*self.shift), 1)

    def _round(self, ctx):
        """Return Circle's place(ctx): the target where the camera has it and the rest."""
        reach = self.task.ring_m + AVOID_RANGE_M
        others = [(xy, OBSTACLE_RADIUS_M.get(kind, 0.25))
                  for kind, xy in placed_objects(ctx, self.shift, self.placed)
                  if not kind.startswith('digit_')
                  and 1.0 < math.dist(xy, self.target_xy) <= reach]
        return self.target_xy, others

    def _along(self, ctx):
        """Return the unit direction from the START into the field, or None."""
        if self.start_xy is None:
            return None
        aim = self.target_xy
        if aim is None:
            field = self._field(ctx)
            if not field:
                return None
            aim = (sum(p[0] for p in field) / len(field), sum(p[1] for p in field) / len(field))
        d = math.dist(aim, self.start_xy)
        if d < 1.0:
            return None
        return ((aim[0] - self.start_xy[0]) / d, (aim[1] - self.start_xy[1]) / d)

    def _beside_start(self, ctx, toward):
        """Return the point START_PASS_M from the START into the field (toward: True)."""
        along = self._along(ctx)
        if along is None:                     # no field known: on past it, the way the boat goes
            d = math.dist(ctx.boat_xy, self.start_xy)
            along = ((self.start_xy[0] - ctx.boat_xy[0]) / max(d, 0.1),
                     (self.start_xy[1] - ctx.boat_xy[1]) / max(d, 0.1))
        return (self.start_xy[0] + START_PASS_M * along[0],
                self.start_xy[1] + START_PASS_M * along[1])

    def _way_out(self, ctx):
        """
        Return where the way out ends: the START START_PASS_M to one side, OUT_PAST_M on.

        On the boat's side of the line from the target to the START: straight behind the
        START (t2_s1) the boat had to go round it to get there (10 s, 1.6 m off it).
        """
        along = self._along(ctx) or (0.0, 1.0)
        side = (-along[1], along[0])
        rel = (ctx.boat_xy[0] - self.start_xy[0], ctx.boat_xy[1] - self.start_xy[1])
        k = START_PASS_M if rel[0] * side[0] + rel[1] * side[1] >= 0.0 else -START_PASS_M
        return (self.start_xy[0] + k * side[0] - OUT_PAST_M * along[0],
                self.start_xy[1] + k * side[1] - OUT_PAST_M * along[1])

    def _hint(self, ctx):
        peer = peer_found(ctx, 'task2')           # the other boat's START: there first
        if peer is not None:
            if self.memory.get('task2_hint') != peer:
                self.log('task2: the other boat found the START, looking there first')
            self.memory['task2_hint'] = peer
            return peer
        if 'task2_hint' not in self.memory:
            self.memory['task2_hint'] = None
            start = self.memory.get('start_xy') or ctx.boat_xy
            heading = self.memory.get('start_heading', ctx.heading)
            if self.task.hint is not None:
                ahead, left = self.task.hint
                h = math.radians(heading)
                self.memory['task2_hint'] = (
                    start[0] + ahead * math.sin(h) - left * math.cos(h),
                    start[1] + ahead * math.cos(h) + left * math.sin(h))
        return self.memory['task2_hint']

    def _keep_off(self, ctx):
        """
        Return what the way keeps off: every confirmed landmark and the other boats.

        The START and the target with more room ('wide'): the way out runs past the one and
        sets off at speed from beside the other (80 test runs: closest 0.17 m, mostly those);
        at speed everything (the follower cuts corners more: 18 of 80 within 0.5 m of the
        yellow on the way out).
        """
        mine = [p for p in (self.start_map, self.target_map) if p is not None]
        fast = self.side.cruise_offset is not None
        out = []
        for lm in ctx.landmarks:
            if not lm['confirmed'] or lm['kind'].startswith('digit_'):
                continue
            xy = (lm['east'], lm['north'])
            wide = fast or any(math.dist(xy, p) < 0.5 for p in mine)
            out.append((self._moved(xy) if self._in_field(xy) else xy,
                        'wide' if wide else 'object'))
        placed = [('', xy) for xy, _ in out]
        out += [(xy, 'object') for _, xy in seen_objects(ctx, placed, self.seen)]
        return out + peer_marks(ctx)
