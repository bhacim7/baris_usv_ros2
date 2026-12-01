"""
Task 1, Safe Passage (RoboBoat 2027, step 9c), as a task of the mission manager.

  find     the ENTRY (flashing blue). Wait a little where the boat is (a light must be
           watched to be known), then go towards the hint if there is one, then explore
  circle   go to the ENTRY's ring and once round it clockwise, slowly: turning faster than
           20 deg/s the map takes no new buoys (world_map D4), and this lap is the boat's
           look at the field
  transit  to the EXIT (steady blue) by side_path: red to starboard, green to port. The
           EXIT is further than the map reaches (12 m), so until it is known the boat goes
           where it has not looked yet, near the buoys it knows and away from the ENTRY,
           under the same rule; planned again every REPLAN_S with what the map has by then
           (colours included: the Advanced and Disruptive levels change them)
  exit     once round the EXIT counter-clockwise; done

Planning is spread over the navigator's cycles (side_path.Planner.run). No path at all for
NO_WAY_S: the boat waits neutral meanwhile, then drives there round the buoys without the
side rule (said in the log and in result 'no_way') rather than not finish.

Every beacon whose light is known is reported (object: light_beacon, colour, place; the
ENTRY and EXIT as such), again if it becomes something else. memory 'task1' keeps that the
ENTRY has been circled: put aside by an urgent request, the task goes on from there.

ROS-free, unit tested (test/test_safe_passage_task.py).
"""

from dataclasses import dataclass
import math

from usv_core import safe_passage, side_path
from usv_core.roboboat_drive import Circle, detections_xy, DriveTo, Move, placed_objects
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED

WATCH_S = 3.5                 # at the start, if the ENTRY is not known yet
REPLAN_S = 1.0
EXPANSIONS = 400              # of the search, per navigator cycle
NO_WAY_S = 15.0
REPORT_S = 1.0                # a beacon is reported once it has been the same this long
PATH_JUMP_M = 3.0             # a new path this much longer is another way: not "stuck"
WAIT_M = 8.0                  # a beacon not known yet this near ahead: wait ...
WAIT_S = 3.0                  # ... this long for its light (2 s is a whole flash)
NEW_M = 2.0                   # a box this far from every landmark is something new
COLORS = {'entry': 'blue', 'exit': 'blue', 'red': 'red', 'green': 'green', 'off': 'black'}
# Exploring: what the camera has covered, in cells
CELL_M = 2.0
LOOK_M = 10.0                 # less than the map's 12 m: a buoy there has been mapped
LOOK_DEG = 50.0               # half the camera's view is 55
LOOK_DPS = 20.0               # turning faster, the map takes no new buoys
REACH_M = 10.0                # unseen cells this near a known buoy are looked at first
AHEAD_GAIN = 1.5              # along the field counts this much against the way there
ASIDE_COST = 0.5
FIELD_M = 40.0                # and none further than this from the ENTRY (or the hint)


@dataclass(frozen=True)
class SafePassageConfig:
    """
    Settings (navigator.yaml roboboat.safe_passage.*).

    entry_hint: where the ENTRY is, (ahead, left) of the boat where the task first starts,
    as someone on the shore would say it; None = look for it. ring_m: the circles' radius
    (hull centre to buoy); look_share: share of the cruise PWM on the ENTRY's lap (0.6 at
    3 m is ~15 deg/s).
    """

    entry_hint: tuple = None
    ring_m: float = 3.0
    look_share: float = 0.6
    lookahead_m: float = 2.0


class Coverage:
    """Which cells of the water the camera has looked at."""

    def __init__(self):
        self.seen = set()
        self._last = None             # (time, heading)

    @staticmethod
    def cell(xy):
        return (round(xy[0] / CELL_M), round(xy[1] / CELL_M))

    def look(self, now, xy, heading):
        """Mark what the camera covers from here (heading: compass, degrees)."""
        last, self._last = self._last, (now, heading)
        if last is not None and now > last[0]:
            turn = abs((heading - last[1] + 180.0) % 360.0 - 180.0)
            if turn / (now - last[0]) > LOOK_DPS:
                return
        cx, cy = self.cell(xy)
        n = int(LOOK_M / CELL_M) + 1
        for i in range(cx - n, cx + n + 1):
            for j in range(cy - n, cy + n + 1):
                dx, dy = i * CELL_M - xy[0], j * CELL_M - xy[1]
                off = (math.degrees(math.atan2(dx, dy)) - heading + 180.0) % 360.0 - 180.0
                if math.hypot(dx, dy) <= LOOK_M and abs(off) <= LOOK_DEG:
                    self.seen.add((i, j))

    def next_point(self, here, centre, buoys, along=None):
        """
        Return the unseen point to look at next, or None.

        Near the known buoys first, else anywhere within FIELD_M of centre. along: the unit
        direction the field lies in from centre: far that way, near its line and near the
        boat; None: near the boat and near centre.
        """
        n = int(FIELD_M / CELL_M)
        cx, cy = self.cell(centre)
        cells = [(i * CELL_M, j * CELL_M) for i in range(cx - n, cx + n + 1)
                 for j in range(cy - n, cy + n + 1) if (i, j) not in self.seen]
        cells = [c for c in cells if math.dist(c, centre) <= FIELD_M]
        by_buoys = [c for c in cells
                    if any(math.dist(c, b) <= REACH_M for b in buoys)
                    and all(math.dist(c, b) >= side_path.KEEPS_M[0] for b in buoys)]

        def score(c):
            if along is None:
                return (math.dist(c, here) + math.dist(c, centre), c)
            dx, dy = c[0] - centre[0], c[1] - centre[1]
            ahead, aside = dx * along[0] + dy * along[1], dx * along[1] - dy * along[0]
            return (math.dist(c, here) - AHEAD_GAIN * ahead + ASIDE_COST * abs(aside), c)
        return min(by_buoys or cells, default=None, key=score)


class SideDrive(Move):
    """
    Follow side_path plans to a goal that may move, planning again as the field changes.

    aim(goal, ring_m, clockwise) sets where to; buoys(ctx) -> [(xy, role)]. DONE when
    there. `no_way_since` is set while the last search found no path.
    """

    def __init__(self, cfg, buoys, drive=None, lookahead_m=2.0):
        super().__init__(cfg, drive, lookahead_m=lookahead_m)
        self.buoys = buoys
        self.goal, self.ring_m, self.clockwise = None, 0.0, False

    def start(self, ctx):
        super().start(ctx)
        self.path = self.planner = None
        self.planned_at = -math.inf
        self.no_way_since = None

    def aim(self, goal, ring_m=0.0, clockwise=False):
        moved = self.goal is None or math.dist(goal, self.goal) > 1.0
        if moved or (ring_m, clockwise) != (self.ring_m, self.clockwise):
            self.planner, self.planned_at = None, -math.inf
            self.no_way_since = None
            self._progress = None
        self.goal, self.ring_m, self.clockwise = goal, ring_m, clockwise

    def replan_now(self):
        self.path = self.planner = None
        self.planned_at = -math.inf

    def progress(self, ctx):
        return -self._left(ctx)

    def _left(self, ctx):
        here = self.here(ctx)
        if not self.path:
            return math.dist(here, self.goal)
        k = min(range(len(self.path)), key=lambda i: math.dist(self.path[i], here))
        return math.dist(here, self.path[k]) + sum(
            math.dist(a, b) for a, b in zip(self.path[k:], self.path[k + 1:]))

    def step(self, ctx):
        dt = self._dt(ctx)
        if ctx.boat_xy is None or self.goal is None:
            return RUNNING, None
        pose = (*self.here(ctx), math.radians(90.0 - ctx.heading))
        # The plan comes in along the ring; however the boat got there, Circle goes on from it
        near = self.ring_m + side_path.RING_SLACK_M if self.ring_m > 0.0 else side_path.GOAL_M
        if math.dist(pose[:2], self.goal) <= near:
            return DONE, None
        self._plan(ctx, pose)
        if self.path is None:
            return RUNNING, None
        return self._guard(ctx, self._follow(self.path, ctx, dt), dt)

    def _plan(self, ctx, pose):
        if self.planner is None and ctx.now - self.planned_at >= REPLAN_S:
            self.planned_at = ctx.now
            buoys = self.buoys(ctx) + [(b, 'bump') for b in self.bumps]
            self.planner = side_path.Planner(pose, self.goal, buoys, self.ring_m,
                                             self.path, self.clockwise)
        if self.planner is None or not self.planner.run(EXPANSIONS):
            return
        found, level = self.planner.path, self.planner.level
        self.planner = None
        if found is None:
            if self.no_way_since is None:
                self.no_way_since = ctx.now
            self.path = None
            return
        self.no_way_since = None
        self.result['level'] = max(level, self.result.get('level', 0))
        before = self._left(ctx)
        self.path = [p[:2] for p in found]
        if len(self.path) == 1:                # there already, but for the heading
            x, y, h = found[0]
            self.path.append((x + math.cos(h), y + math.sin(h)))
        if self._left(ctx) > before + PATH_JUMP_M:
            self._progress = None


class SafePassage:
    """The Task 1 behaviour; see the module's text."""

    def __init__(self, cfg, task_cfg=None, drive=None, log=None):
        self.cfg, self.drive_cfg = cfg, drive
        self.task = task_cfg or SafePassageConfig()
        self.log = log or (lambda msg: None)
        self.reports = []
        self.result = {}
        self.phase = None
        self.move = None
        self.view = safe_passage.FieldView()

    # ------------------------------------------------------------------ task interface
    def start(self, ctx):
        self.memory = ctx.memory.setdefault('task1', {'reported': {}})
        self.cover = Coverage()
        self.hint = self.memory.get('hint')
        self.placed = {}
        self.waited = {}                      # landmark id -> waited to see it since
        self.since = {}                       # landmark id -> (role, since when)
        self.target = None                    # the beacon being circled (x, y)
        self.look_at = None                   # the unseen point being gone to
        self.looked_at = None                 # when the coverage was last updated
        self.circled_exit = None
        self.side = SideDrive(self.cfg, self._buoys, self.drive_cfg, self.task.lookahead_m)
        self.started = ctx.now
        self._enter(ctx, 'transit' if self.memory.get('entry_circled') else 'find')

    def step(self, ctx):
        if ctx.boat_xy is None:
            return RUNNING, None
        self._place_hint(ctx)
        self.view = safe_passage.view(ctx.landmarks, self.hint)
        placed_objects(ctx, memory=self.placed)     # where the camera has them this frame
        self._report(ctx)
        if self.looked_at is None or ctx.now - self.looked_at >= 0.2:
            self.looked_at = ctx.now
            self.cover.look(ctx.now, ctx.boat_xy, ctx.heading)
        return getattr(self, '_' + self.phase)(ctx)

    def take_reports(self):
        out, self.reports = self.reports, []
        return out

    def summary(self, ctx):
        parts = [self.phase] + [f'{k} {v}' for k, v in sorted(self.result.items())]
        return ', '.join(parts)

    # ------------------------------------------------------------------ phases
    def _enter(self, ctx, phase):
        self.phase = phase
        self.entered = ctx.now
        self.log(f'task1: {phase}')
        if phase in ('find', 'approach', 'transit'):
            self.move = self.side
            self.look_at = None
            self.side.goal = None
            self.side.start(ctx)

    def _find(self, ctx):
        if self.view.entry is not None:
            self._enter(ctx, 'approach')
            return RUNNING, None
        if ctx.now - self.entered < WATCH_S:
            return RUNNING, None
        blue = self.view.of('blue')
        if blue:                              # perhaps the ENTRY: look at it from nearer
            near = min(blue, key=lambda b: math.dist(b.xy, ctx.boat_xy))
            if math.dist(near.xy, ctx.boat_xy) < 8.0:
                return RUNNING, None          # it will show which in a moment
            self.side.aim(self._at(near))
        elif self.hint is not None and self.cover.cell(self.hint) not in self.cover.seen:
            self.look_at = None
            self.side.aim(self.hint)
        else:
            self._aim_unseen(ctx, self.hint or self._start(ctx))
        _, cmd = self._drive(ctx)             # there and nothing yet: the next point
        return RUNNING, cmd

    def _approach(self, ctx):
        if self.view.entry is None:
            self._enter(ctx, 'find')
            return RUNNING, None
        self.side.aim(self._at(self.view.entry), self.task.ring_m, clockwise=True)
        state, cmd = self._drive(ctx)
        if state == RUNNING:
            return state, cmd
        self._enter(ctx, 'entry')
        self.move = Circle(self.cfg, self._at(self.view.entry), 'beacon', self.task.ring_m,
                           clockwise=True, drive=self.drive_cfg, avoid=True,
                           cruise_share=self.task.look_share)
        self.move.start(ctx)
        return RUNNING, None

    def _entry(self, ctx):
        state, cmd = self.move.step(ctx)
        if state == RUNNING:
            return state, cmd
        self.result['entry_deg'] = round(self.move.swept)
        if state == DONE:
            self._note(ctx, 'entry_circled')
        # Held four times on the way round: go on, the rest of the task still counts
        self.memory['entry_circled'] = True
        self.memory['entry_xy'] = self.move.target
        self._enter(ctx, 'transit')
        return RUNNING, None

    def _transit(self, ctx):
        if self._waits_to_see(ctx):
            return RUNNING, None
        goal = self.view.way_out
        if goal is None:
            blue = self.view.of('blue')       # lit blue, not known which: the EXIT perhaps
            goal = min(blue, key=lambda b: math.dist(b.xy, ctx.boat_xy)) if blue else None
        if goal is not None:
            self.side.aim(self._at(goal), self.task.ring_m)
        else:
            self._aim_unseen(ctx, self.memory.get('entry_xy') or self._start(ctx), field=True)
        state, cmd = self._drive(ctx)
        if state == RUNNING or goal is None or self.view.way_out is None:
            return RUNNING, cmd
        self._enter(ctx, 'exit')
        self.circled_exit = self.view.way_out.landmark_id
        self.move = Circle(self.cfg, self._at(self.view.way_out), 'beacon', self.task.ring_m,
                           clockwise=False, drive=self.drive_cfg, avoid=True)
        self.move.start(ctx)
        return RUNNING, None

    def _exit(self, ctx):
        # The EXIT moved while it was being circled: go to the new one
        now = self.view.way_out
        if now is not None and now.landmark_id != self.circled_exit and \
                math.dist(now.xy, self.move.target) > 2.0:
            self.result['exit_moved'] = True
            self._enter(ctx, 'transit')
            return RUNNING, None
        state, cmd = self.move.step(ctx)
        if state == RUNNING:
            return state, cmd
        self.result['exit_deg'] = round(self.move.swept)
        if state == DONE:
            self._note(ctx, 'exit_circled')
        return state, None

    # ------------------------------------------------------------------ helpers
    def _drive(self, ctx):
        """Step the side drive; after NO_WAY_S without any path, plain DriveTo instead."""
        since = self.side.no_way_since
        if self.look_at is not None and since is not None:
            self.cover.seen.add(self.cover.cell(self.look_at))     # not reachable: another
            self.look_at = None
            return RUNNING, None
        if self.move is self.side and since is not None and ctx.now - since > NO_WAY_S:
            self.result['no_way'] = self.result.get('no_way', 0) + 1
            self.log('task1: no path keeps the side rule, driving round the buoys without it')
            self.move = DriveTo(self.cfg, self.side.goal, drive=self.drive_cfg,
                                arrive_m=self.task.ring_m + 0.5 if self.side.ring_m else 1.5)
            self.move.start(ctx)
        state, cmd = self.move.step(ctx)
        if state == DONE and self.look_at is not None:
            self.cover.seen.add(self.cover.cell(self.look_at))     # been there
        if state != RUNNING and self.move is not self.side:
            self.move = self.side             # there (or stuck): from here by the rule again
            self.side.start(ctx)
            return (DONE if state == DONE and self.side.ring_m else RUNNING), None
        if state == SKIPPED:                  # held too often: start over, bumps forgotten
            self.side.start(ctx)
            return RUNNING, None
        return state, cmd

    def _waits_to_see(self, ctx):
        """
        Return True while a beacon ahead and near is not known yet: wait for its light.

        Passing it first would be a guess. At most WAIT_S for each.
        """
        for b in self.view.of('unknown') + self.view.of('blue'):
            xy = self._at(b)
            off = math.degrees(math.atan2(xy[0] - ctx.boat_xy[0], xy[1] - ctx.boat_xy[1]))
            off = (off - ctx.heading + 180.0) % 360.0 - 180.0
            if math.dist(xy, ctx.boat_xy) > WAIT_M or abs(off) > LOOK_DEG:
                continue
            since = self.waited.setdefault(b.landmark_id, ctx.now)
            if ctx.now - since < WAIT_S:
                return True
        return False

    def _aim_unseen(self, ctx, centre, field=False):
        """Aim at water not looked at yet; field: on through the field, away from centre."""
        if self.look_at is None or self.cover.cell(self.look_at) in self.cover.seen:
            buoys = [self._at(b) for b in self.view.buoys if b.role != 'entry']
            along = None
            if field and buoys:               # the buoys lie on this side of the ENTRY
                e = sum(b[0] - centre[0] for b in buoys)
                n = sum(b[1] - centre[1] for b in buoys)
                if math.hypot(e, n) > 1.0:
                    along = (e / math.hypot(e, n), n / math.hypot(e, n))
            here = ctx.boat_xy
            self.look_at = self.cover.next_point(here, centre, buoys, along)
            if self.look_at is None:          # everything looked at: look again
                self.cover.seen.clear()
                self.look_at = self.cover.next_point(here, centre, buoys, along)
        self.side.aim(self.look_at)

    def _buoys(self, ctx):
        """Return [(xy, role)] of all that is known: beacons by role, the rest 'object'."""
        roles = {b.landmark_id: b.role for b in self.view.buoys}
        out = [(self.placed.get(lm['id'], (lm['east'], lm['north'])),
                roles.get(lm['id'], 'object')) for lm in ctx.landmarks if lm['confirmed']]
        # What the camera sees now and the map has not got yet (it takes nothing new in a
        # turn) is an obstacle all the same
        for _, xy in detections_xy(ctx):
            if math.dist(xy, ctx.boat_xy) <= LOOK_M and \
                    all(math.dist(xy, p) > NEW_M for p, _ in out):
                out.append((xy, 'object'))
        return out

    def _at(self, buoy):
        return self.placed.get(buoy.landmark_id, buoy.xy)

    def _start(self, ctx):
        return self.memory.setdefault('start_xy', ctx.boat_xy)

    def _place_hint(self, ctx):
        """Turn the hint (ahead, left of the boat as the task first starts) into a place."""
        if 'hint' not in self.memory:
            self.memory['hint'] = None
            if self.task.entry_hint is not None:
                ahead, left = self.task.entry_hint
                h = math.radians(ctx.heading)
                e, n = self._start(ctx)
                self.memory['hint'] = (e + ahead * math.sin(h) - left * math.cos(h),
                                       n + ahead * math.cos(h) + left * math.sin(h))
            self.hint = self.memory['hint']

    def _note(self, ctx, event):
        self.log(f'task1: {event}')
        self.reports.append({'type': 'passage', 'lat': ctx.lat or None, 'lon': ctx.lon or None,
                             'fields': {'event': event}})

    def _report(self, ctx):
        """Report each beacon once its role has held REPORT_S, and when it changes."""
        by_id = {lm['id']: lm for lm in ctx.landmarks}
        for b in self.view.buoys:
            if b.role not in COLORS:
                self.since.pop(b.landmark_id, None)
                continue
            role, since = self.since.get(b.landmark_id, (None, None))
            if role != b.role:
                self.since[b.landmark_id] = (b.role, ctx.now)
                continue
            if ctx.now - since < REPORT_S or \
                    self.memory['reported'].get(b.landmark_id) == b.role:
                continue
            self.memory['reported'][b.landmark_id] = b.role
            lm = by_id[b.landmark_id]
            fields = {'object': 'light_beacon', 'color': COLORS[b.role], 'id': b.landmark_id}
            if b.role in ('entry', 'exit'):
                fields['point'] = b.role
            self.reports.append({'type': 'object', 'lat': lm.get('lat'), 'lon': lm.get('lon'),
                                 'fields': fields})
