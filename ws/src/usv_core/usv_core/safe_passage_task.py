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
from usv_core.classes import INDICATOR_COLOR, JUST_COLOR
from usv_core.roboboat_drive import (BACK_PWM, Circle, detections_xy, DriveTo, found_here,
                                     Move, peer_found, peer_marks)
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.world_map import kind_of

WATCH_S = 3.5                 # at the start, if the ENTRY is not known yet
REPLAN_S = 1.0
EXPANSIONS = 400              # of the search, per navigator cycle
LOOK_AGAIN_S = 0.2            # a light that changed is planned for this soon
NO_WAY_S = 15.0
PIVOT_DEG = 50.0              # a path beginning this far from the bow: stop, turn, go on
PIVOT_DONE_DEG = 20.0
PIVOT_MAX_S = 12.0
BRAKE_S = 1.0                 # astern this long from BRAKE_MPS
BRAKE_MPS = 1.3
REPORT_S = 1.0                # a beacon is reported once it has been the same this long
PATH_JUMP_M = 3.0             # a new path this much longer is another way: not "stuck"
# A new plan that goes round a buoy on the other side, or wants a turn on the spot the path
# followed does not, is taken only if it costs this much less than going on (fleet_s5: two
# ways of about the same cost by the EXIT, the cheaper one changing as the boat moved: stop,
# turn, go, again and again)
HOLD_M = 6.0
HOLD_ON_M = 2.0               # the boat this near the path followed: it is on it
HOLD_GOAL_M = 3.0             # a goal moved this far: the path followed, then straight on
WAIT_M = 8.0                  # a beacon not known yet this near ahead: wait ...
WAIT_S = 3.0                  # ... this long for its light (2 s is a whole flash)
NEW_M = 1.5                   # a box this far from everything known is something new
# Placer
FRAME_AGE_S = 0.5
SURE_M = 1.5                  # the next landmark it could be is this much further
FIT_M = 0.6                   # a box this near a landmark, once shifted, is on it
# The most the camera may move the map, east and north, from where the map says it is now.
# lidar_s1 (2026-12-26), before the map told its drift: 5.5 m were needed, it was held at 3,
# and Marine's bow ran onto the EXIT, known 2.4 m off
SHIFT_MAX_M = 6.0
BLUE_WAIT_S = 10.0            # beside a blue light not known which: its light this long ...
BLUE_AGAIN_S = 60.0           # ... then elsewhere, and back to it no sooner than this
LOST_S = 2.0                  # nothing recognised this long: with the map's own drift
MATCH_M = 2.5                 # a box this near a landmark's place now is that landmark
SHIFT_TAU_S = 1.0
BIAS_TAU_S = 5.0
STEADY_DPS = 40.0
GONE_S = 2.5
GONE_M = 8.0
LEG_M = 20.0                  # goals further than this are planned to in legs
LEG_CLEAR_M = 0.5             # a leg's end this far outside another boat's room
ENTRY_M = 8.0                 # a blue light this near the circled ENTRY is the ENTRY
# The EXIT seen further than the map takes boxes (12 m): looked for there, not elsewhere.
# rally_s3 (2026-12-14): Marine saw it at 17 m (65 boxes) and searched beyond green_b
# instead, passing it on the wrong side; it was mapped only 40 s later
FAR_M = 11.0
FAR_SAME_M = 5.0              # far boxes this near each other are one light
FAR_BOXES = 3                 # ... seen in this many frames
FAR_ALPHA = 0.2
FAR_THERE_M = 3.0             # there and still no EXIT: not it
RING_MIN_M = 2.5              # the smallest lap, whatever stands near
NEAR_LAP_M = 1.7              # room kept between the lap and another buoy's centre
LAPS = 1.08                   # a whole turn and what the GPS drift may take off it
BUOY_M = 0.26                 # a RoboBuoy's float
COLORS = {'entry': 'blue', 'exit': 'blue', 'red': 'red', 'green': 'green', 'off': 'black'}
# Exploring: what the camera has covered, in cells
CELL_M = 2.0
LOOK_M = 10.0                 # less than the map's 12 m: a buoy there has been mapped
LOOK_DEG = 50.0               # half the camera's view is 55
LOOK_DPS = 20.0               # turning faster, the map takes no new buoys
REACH_M = 10.0                # unseen cells this near a known buoy are looked at first
AHEAD_GAIN = 1.5              # along the field counts this much against the way there
ASIDE_COST = 0.5
BEHIND_M = 12.0               # straight behind the boat counts as this much further
FIELD_M = 40.0                # and none further than this from the ENTRY (or the hint)


@dataclass(frozen=True)
class SafePassageConfig:
    """
    Settings (navigator.yaml roboboat.safe_passage.*).

    entry_hint: where the ENTRY is, (ahead, left) of the boat where the task first starts,
    as someone on the shore would say it; None = look for it. ring_m: the circles' radius
    (hull centre to buoy); look_share: share of the cruise PWM on the ENTRY's lap (0.75 at
    4 m is ~14 deg/s).
    """

    entry_hint: tuple = None
    ring_m: float = 4.0
    look_share: float = 0.75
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

    def next_point(self, here, centre, buoys, along=None, heading=None):
        """
        Return the unseen point to look at next, or None.

        Near the known buoys first, else anywhere within FIELD_M of centre. along: the unit
        direction the field lies in from centre: far that way, near its line and near the
        boat; None: near the boat and near centre. heading (degrees): ahead of the boat
        rather than behind it.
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
            turn = 0.0
            if heading is not None:
                off = math.degrees(math.atan2(c[0] - here[0], c[1] - here[1])) - heading
                turn = BEHIND_M * abs((off + 180.0) % 360.0 - 180.0) / 180.0
            if along is None:
                return (math.dist(c, here) + math.dist(c, centre) + turn, c)
            dx, dy = c[0] - centre[0], c[1] - centre[1]
            ahead, aside = dx * along[0] + dy * along[1], dx * along[1] - dy * along[0]
            return (math.dist(c, here) + turn - AHEAD_GAIN * ahead + ASIDE_COST * abs(aside),
                    c)
        return min(by_buoys or cells, default=None, key=score)


class Placer:
    """
    Where the map's beacons are for the boat now: the GPS drift taken out.

    The GPS drifts (metres, over a minute), so a landmark and the boat's present fix carry
    different errors, and round the ENTRY or the EXIT, which is out of the camera's view
    abeam, the boat would circle a place metres off (sp_s1: 2.7 m during the EXIT's lap, the
    hull touched it). Every beacon the camera sees now says how far the map is off at this
    moment; that shift, common to all, moves also the ones out of view. `bias` is what one
    landmark is off by itself (it was mapped while the drift was another).

    While the camera recognises nothing (at first, and after LOST_S) it is the drift the map
    itself says (ctx.map_drift, world_map D8): a box must be within MATCH_M of where a
    landmark is believed to be, and shift_s1's marina (2026-12-26) was 6 m off. passage_sim
    (GPS 1.5 m, 45 s mapping at the start), without -> with it, 270 runs: touches 19 -> 7,
    not finished 6 -> 0, a lap short 21 -> 0.

    A landmark that should be in view and has not been seen for GONE_S of looking is not
    there (a second copy of a buoy, mapped with another drift): left out until it is seen.

    colored: kinds whose boxes go only to landmarks of their colour (the marina's
    indicators: fleet_s5, 2026-12-03, with the marina mapped 2.8 m off along its row the
    nearest indicator box to the green one was its red neighbour's, and Azure docked there).
    A landmark whose colour is not known yet takes a box of any colour.
    """

    def __init__(self, kinds=('beacon',), consensus=False, forget=True, colored=()):
        self.kinds = kinds            # the map kinds it places (the marina: indicators, windows)
        self.colored = colored        # ... of which these by colour too
        self.consensus = consensus    # match by the offset most boxes agree on (_match)
        self.forget = forget          # leave out what should be seen and is not (GONE_S)
        self.shift = (0.0, 0.0)
        self._sure_at = -math.inf     # when the camera last said where the map is
        self.bias = {}                # landmark id -> (east, north)
        self.missed = {}              # landmark id -> seconds looked at and not seen
        self.at = {}                  # landmark id -> (east, north) now
        self.new = []                 # boxes of this frame that no landmark accounts for
        self._frame = None
        self._heading = None          # (time, heading) of the last frame

    def update(self, ctx):
        beacons = {lm['id']: lm for lm in ctx.landmarks
                   if lm['kind'] in self.kinds and lm['confirmed']}
        if ctx.now - self._sure_at > LOST_S:
            self.shift = ctx.map_drift
        frame = ctx.detections_time
        if ctx.map_origin is not None and frame != self._frame \
                and ctx.now - frame <= FRAME_AGE_S:
            dt = 0.0 if self._frame is None else max(0.0, min(0.5, frame - self._frame))
            self._frame = frame
            self._look(ctx, beacons, dt)
        self.at = {i: self._where(lm) for i, lm in beacons.items()
                   if self.missed.get(i, 0.0) < GONE_S}

    def _where(self, lm):
        b = self.bias.get(lm['id'], (0.0, 0.0))
        return (lm['east'] + self.shift[0] + b[0], lm['north'] + self.shift[1] + b[1])

    def _fits(self, lm, key):
        """Return whether a box (key: kind, colour) may be this landmark."""
        kind, color = key
        return lm['kind'] == kind and (kind not in self.colored or not lm.get('color')
                                       or lm['color'] == color)

    def _look(self, ctx, beacons, dt):
        boxes = detections_xy(ctx)
        light = [((kind_of(name), {**INDICATOR_COLOR, **JUST_COLOR}.get(name, '')), xy)
                 for name, xy in boxes
                 if kind_of(name) in self.kinds]
        if self.consensus:
            mine = sure = self._match(light, beacons)
        else:
            mine, sure = self._nearest(light, beacons)
        steady = self._steady(ctx)
        if sure and steady:
            off = []
            for i, xy in sure.items():
                at = self._where(beacons[i])
                off.append((xy[0] - at[0], xy[1] - at[1]))
            mean = (sum(o[0] for o in off) / len(off), sum(o[1] for o in off) / len(off))
            g = 1.0 - math.exp(-dt / SHIFT_TAU_S)
            self._sure_at = ctx.now
            self.shift = tuple(d + max(-SHIFT_MAX_M, min(SHIFT_MAX_M, s + g * m - d))
                               for d, s, m in zip(ctx.map_drift, self.shift, mean))
            g = 1.0 - math.exp(-dt / BIAS_TAU_S)
            for i, o in zip(sure, off):
                b = self.bias.get(i, (0.0, 0.0))
                self.bias[i] = (b[0] + g * (o[0] - mean[0]), b[1] + g * (o[1] - mean[1]))
        for i, lm in beacons.items():
            if i in mine:
                self.missed[i] = 0.0
                continue
            xy = self._where(lm)
            aside = math.degrees(math.atan2(xy[0] - ctx.boat_xy[0], xy[1] - ctx.boat_xy[1]))
            aside = (aside - ctx.heading + 180.0) % 360.0 - 180.0
            if self.forget and steady and 2.0 <= math.dist(xy, ctx.boat_xy) <= GONE_M \
                    and abs(aside) <= 40.0:
                self.missed[i] = self.missed.get(i, 0.0) + dt
        taken = {tuple(xy) for xy in mine.values()}
        self.new = [xy for _, xy in light if tuple(xy) not in taken] + \
            [xy for name, xy in boxes if kind_of(name) not in self.kinds]

    def _nearest(self, boxes, landmarks):
        """
        Return ({landmark id: box}, those of them sure) for this frame.

        Each box goes to the nearest landmark of its kind within MATCH_M; sure when no other
        landmark is within SURE_M more (a wrong one drags the drift off, and then the next
        are matched wrong).
        """
        pairs = sorted((math.dist(self._where(lm), xy), i, n) for i, lm in landmarks.items()
                       for n, (k, xy) in enumerate(boxes) if self._fits(lm, k))
        mine, taken, sure = {}, set(), {}
        for d, i, n in pairs:
            if d <= MATCH_M and i not in mine and n not in taken:
                mine[i] = boxes[n][1]
                taken.add(n)
                if not any(nn == n and ii != i and dd < d + SURE_M for dd, ii, nn in pairs):
                    sure[i] = boxes[n][1]
        return mine, sure

    def _match(self, boxes, landmarks):
        """
        Return {landmark id: box} for the boxes of this frame that are landmarks.

        The offset (box - landmark, same kind, within MATCH_M) that puts the most boxes on
        a landmark of their kind, each within FIT_M, is the drift now; one box alone counts
        only if no other landmark of its kind is near enough to be it instead (SURE_M): with
        the marina's indicators 2 m apart and its windows 0.5 m, a box on its own says
        nothing about which one it is.
        """
        places = {i: self._where(lm) for i, lm in landmarks.items()}
        kinds = {i: lm['kind'] for i, lm in landmarks.items()}
        tries = [(xy[0] - places[i][0], xy[1] - places[i][1]) for k, xy in boxes
                 for i in places if self._fits(landmarks[i], k)
                 and math.dist(xy, places[i]) <= MATCH_M]
        best = {}
        for r in sorted(tries, key=lambda r: math.hypot(*r)):
            pairs = sorted((math.dist((xy[0] - r[0], xy[1] - r[1]), places[i]), i, n)
                           for n, (k, xy) in enumerate(boxes) for i in places
                           if self._fits(landmarks[i], k))
            got, used = {}, set()
            for d, i, n in pairs:
                if d <= FIT_M and i not in got and n not in used:
                    got[i] = boxes[n][1]
                    used.add(n)
            if len(got) > len(best):
                best = got
        if len(best) == 1:
            (i, xy), = best.items()
            box = next(k for k, b in boxes if b == xy)
            if any(j != i and kinds[j] == kinds[i] and self._fits(landmarks[j], box)
                   and math.dist(xy, places[j]) < math.dist(xy, places[i]) + SURE_M
                   for j in places):
                return {}
        return best

    def _steady(self, ctx):
        """Return False while turning fast: the heading lags and the boxes land aside."""
        last, self._heading = self._heading, (ctx.now, ctx.heading)
        if last is None or ctx.now <= last[0]:
            return False
        turn = abs((ctx.heading - last[1] + 180.0) % 360.0 - 180.0)
        return turn / (ctx.now - last[0]) <= STEADY_DPS


def leg_clear(goal, buoys):
    """
    Move a leg's end out of the room kept round the other boats ('boat' marks).

    badge_s4 (2026-12-16): Marine's first leg to the marina ended on Azure waiting at Task 2's
    START; no way to a point inside its 5 m, so Marine stood 15 s until Azure left.
    """
    r = side_path.KEEPS_M[0] + side_path.BOAT_EXTRA_M + LEG_CLEAR_M
    for _ in range(4):
        near = [p for p, role in buoys if role == 'boat' and math.dist(p, goal) < r]
        if not near:
            break
        p = min(near, key=lambda q: math.dist(q, goal))
        d = math.dist(p, goal)
        if d < 1e-3:
            goal = (goal[0] + r, goal[1])
        else:
            goal = (p[0] + (goal[0] - p[0]) * r / d, p[1] + (goal[1] - p[1]) * r / d)
    return goal


class SideDrive(Move):
    """
    Follow side_path plans to a goal that may move, planning again as the field changes.

    aim(goal, ring_m, clockwise) sets where to; buoys(ctx) -> [(xy, role)]; walls(ctx) ->
    side_path walls. DONE when there. `no_way_since` is set while the last search found no
    path. leg_m: a goal further than this is planned to in legs of that length. hold_m: a
    new plan that goes another way is taken only if it costs this much less (_hold); None =
    always the new plan (the marina's search turns on the spot to look on purpose).
    """

    def __init__(self, cfg, buoys, drive=None, lookahead_m=2.0, walls=None, leg_m=None,
                 open_cost=side_path.OPEN_COST, hold_m=None):
        super().__init__(cfg, drive, lookahead_m=lookahead_m)
        self.buoys = buoys
        self.leg_m = leg_m            # a goal further than this: planned to a point this far
        self.open_cost = open_cost
        self.hold_m = hold_m
        self.walls = walls or (lambda ctx: [])          # walls(ctx) -> side_path walls
        self.goal, self.ring_m, self.clockwise = None, 0.0, False

    def start(self, ctx):
        super().start(ctx)
        self.path = self.planner = self.colors = None
        self.poses = None             # the path followed, with headings (side_path)
        self.pivot = None             # (heading to turn to on the spot, since when)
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
        here = self.here(ctx)
        if self.leg_m is not None and math.dist(here, self.goal) > self.leg_m:
            # Planned in legs, the path left is always about a leg: how near the goal now
            return -math.dist(here, self.goal)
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
        if self.pivot is not None:
            cmd = self._turn(ctx)
            if cmd is not None:
                self.last_t = ctx.now
                return RUNNING, cmd
        return self._guard(ctx, self._follow(self.path, ctx, dt), dt)

    def searching_s(self, now):
        """How long a new way has been searched for (0: not searching)."""
        return now - self.planned_at if self.planner is not None else 0.0

    def _plan(self, ctx, pose):
        due = ctx.now - self.planned_at >= REPLAN_S and self.pivot is None
        if due or ctx.now - self.planned_at >= LOOK_AGAIN_S:
            buoys = self.buoys(ctx) + [(b, 'bump') for b in self.bumps]
            # A light changed, or one is known at last: what is being planned is out of date
            colors = sorted(role for _, role in buoys if role in ('red', 'green'))
            if colors != self.colors:
                self.planner, due = None, True
        if self.planner is None and due:
            self.colors = colors
            self.planned_at = ctx.now
            goal, ring = self.goal, self.ring_m
            d = math.dist(pose[:2], goal)
            if self.leg_m is not None and d > self.leg_m:
                # Far (the marina 50 m on from Task 1: one search over all that water runs out
                # of expansions): a point leg_m on the way, the next as the boat gets there
                k = self.leg_m / d
                goal, ring = leg_clear((pose[0] + k * (goal[0] - pose[0]),
                                        pose[1] + k * (goal[1] - pose[1])), buoys), 0.0
            self.planner = side_path.Planner(pose, goal, buoys, ring, self.path,
                                             self.clockwise, self.walls(ctx),
                                             self.open_cost)
        if self.planner is None or not self.planner.run(EXPANSIONS):
            return
        planner = self.planner
        found, level = planner.path, planner.level
        self.planner = None
        if found is None:
            if self.no_way_since is None:
                self.no_way_since = ctx.now
            self.path = None
            return
        self.no_way_since = None
        self.result['level'] = max(level, self.result.get('level', 0))
        held = self._hold(pose, planner, found)
        if held is not None:
            found = held
        before = self._left(ctx)
        self.poses = list(found)
        self.path = [p[:2] for p in found]
        turn = math.remainder(found[0][2] - pose[2], 2.0 * math.pi)
        if abs(math.degrees(turn)) > PIVOT_DEG:
            if self.pivot is None:
                self.follower.reset()
                self.pivot = (0.0, ctx.now, min(BRAKE_S, BRAKE_S * ctx.speed / BRAKE_MPS))
            self.pivot = (math.degrees(math.pi / 2.0 - found[0][2]) % 360.0,) + self.pivot[1:]
        else:
            self.pivot = None
        if len(self.path) == 1:                # there already, but for the heading
            x, y, h = found[0]
            self.path.append((x + math.cos(h), y + math.sin(h)))
        if self._left(ctx) > before + PATH_JUMP_M:
            self._progress = None

    def _hold(self, pose, planner, found):
        """
        Return the rest of the path followed when it is to be kept instead of found, else None.

        Kept while it is still allowed (no step breaks the rule or comes too near, with what
        is known now) and found goes another way (round a buoy on the other side, or a turn
        on the spot where the path followed needs none) without costing hold_m less.
        """
        if self.hold_m is None or not self.poses or self.pivot is not None:
            return None
        k = min(range(len(self.poses)), key=lambda i: math.dist(self.poses[i][:2], pose[:2]))
        if math.dist(self.poses[k][:2], pose[:2]) > HOLD_ON_M:
            return None
        rest = self.poses[k:]
        goal, ring = planner.goal, planner.ring_m
        gap = math.dist(rest[-1][:2], goal)
        if ring > 0.0:
            if gap > ring + side_path.RING_SLACK_M:
                return None
        elif gap > HOLD_GOAL_M:
            return None
        elif gap > side_path.GOAL_M:
            # The goal moved a little (a point to look from): straight on to it at the end
            h = math.atan2(goal[1] - rest[-1][1], goal[0] - rest[-1][0])
            n = math.ceil(gap / side_path.STEP_M)
            x, y = rest[-1][:2]
            rest = rest + [(x + (goal[0] - x) * i / n, y + (goal[1] - y) * i / n, h)
                           for i in range(1, n + 1)]
        cost = planner.cost_of(pose, rest)
        if not math.isfinite(cost) or planner.cost < cost - self.hold_m:
            return None
        spot_new = abs(math.remainder(found[0][2] - pose[2], 2.0 * math.pi))
        first = rest[1] if len(rest) > 1 and math.dist(rest[0][:2], pose[:2]) < 0.3 else rest[0]
        way = math.atan2(first[1] - pose[1], first[0] - pose[0]) \
            if math.dist(first[:2], pose[:2]) > 0.3 else first[2]
        spot_old = abs(math.remainder(way - pose[2], 2.0 * math.pi))
        pivot = math.radians(PIVOT_DEG)
        if (spot_new > pivot) == (spot_old > pivot) and \
                side_path.same_way([pose] + rest, found, planner.points):
            return None
        return rest

    def _turn(self, ctx):
        """
        Return the command that turns to the path's first heading on the spot; None when there.

        The plan turns where the boat is; under way it would turn in an arc and take the
        buoy beside it on the wrong side (Disruptive: a light swaps just ahead). So: stop
        first (astern for a moment), then turn.
        """
        heading, since, brake = self.pivot
        err = (heading - ctx.heading + 180.0) % 360.0 - 180.0
        if abs(err) < PIVOT_DONE_DEG or ctx.now - since > PIVOT_MAX_S:
            self.pivot = None
            return None
        if ctx.now - since < brake:
            return BACK_PWM, 0
        return self.cfg.base_pwm, int(math.copysign(self.cfg.spot_turn_pwm, err))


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
        self.placer = Placer()
        self.entry_id = self.memory.get('entry_id')
        self.waited = {}                      # landmark id -> waited to see it since
        self.beside = {}              # undecided blue lights: beside them since
        self.not_now = {}             # ... and left alone until
        self.since = {}                       # landmark id -> (role, since when)
        self.target = None                    # the beacon being circled (x, y)
        self.look_at = None                   # the unseen point being gone to
        self.looked_at = None                 # when the coverage was last updated
        self.circled_exit = None
        self.far = None                       # ((x, y), frames) of a far blue light
        self.far_frame = None
        self.far_gone = []                    # far places gone to with no EXIT there
        # Far goals in legs: badge_s1 (2026-12-15) Marine began Task 1 from the marina, 80 m
        # from the ENTRY; one search ran out of expansions, 29 s without moving
        self.side = SideDrive(self.cfg, self._keep_off, self.drive_cfg, self.task.lookahead_m,
                              hold_m=HOLD_M, leg_m=LEG_M)
        self.started = ctx.now
        self._enter(ctx, 'transit' if self.memory.get('entry_circled') else 'find')

    @staticmethod
    def forget(memory):
        """
        Forget what this run did of Task 1, to do it all again (the judges ask for it).

        The ENTRY's place is kept as where to look for it first.
        """
        was = memory.get('task1') or {}
        memory['task1'] = {'reported': was.get('reported', {}),
                           'hint': was.get('entry_xy') or was.get('hint')}

    def step(self, ctx):
        if ctx.boat_xy is None:
            return RUNNING, None
        self._place_hint(ctx)
        self.placer.update(ctx)
        self.view = safe_passage.view(
            [lm for lm in ctx.landmarks
             if lm['kind'] != 'beacon' or lm['id'] in self.placer.at], self.hint)
        self._keep_entry()
        self._see_far(ctx)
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
        self.entry_id = self.memory['entry_id'] = self.view.entry.landmark_id
        self.ring = self._ring_for(self._at(self.view.entry), ctx)
        self.side.aim(self._at(self.view.entry), self.ring, clockwise=True)
        state, cmd = self._drive(ctx)
        if state == RUNNING:
            return state, cmd
        self._enter(ctx, 'entry')
        self.move = Circle(self.cfg, self._at(self.view.entry), 'beacon', self.ring,
                           clockwise=True, laps=LAPS, drive=self.drive_cfg, avoid=True,
                           cruise_share=self.task.look_share, place=self._round(
                               self.view.entry.landmark_id, self._at(self.view.entry)))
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
        found_here(ctx, 'task1', self.move.target)      # for the other boat
        self._enter(ctx, 'transit')
        return RUNNING, None

    def _transit(self, ctx):
        if self._waits_to_see(ctx):
            return RUNNING, None
        goal = self.view.way_out
        if goal is None:
            # Lit blue, not known which: the EXIT perhaps
            blue = [b for b in self.view.of('blue')
                    if ctx.now >= self.not_now.get(b.landmark_id, -math.inf)]
            goal = min(blue, key=lambda b: math.dist(b.xy, ctx.boat_xy)) if blue else None
        if goal is not None:
            self.ring = self._ring_for(self._at(goal), ctx)
            self.side.aim(self._at(goal), self.ring)
        else:
            far = self._far_exit(ctx)
            if far is not None:
                self.side.aim(far)
            else:
                self._aim_unseen(ctx, self.memory.get('entry_xy') or self._start(ctx),
                                 field=True)
        state, cmd = self._drive(ctx)
        if state == RUNNING or goal is None:
            return RUNNING, cmd
        if self.view.way_out is None:
            # There, and still not known which. Without an end to it the boat stood here for
            # the rest of the task (passage_sim, 1 of 440 runs: a buoy mapped twice)
            since = self.beside.setdefault(goal.landmark_id, ctx.now)
            if ctx.now - since > BLUE_WAIT_S:
                del self.beside[goal.landmark_id]
                self.not_now[goal.landmark_id] = ctx.now + BLUE_AGAIN_S
                self.result['blue_left'] = self.result.get('blue_left', 0) + 1
                self.log('task1: the blue light here does not say which it is: looking on')
            return RUNNING, cmd
        self._enter(ctx, 'exit')
        found_here(ctx, 'task1_exit', self._at(self.view.way_out))    # for the other boat
        self.circled_exit = self.view.way_out.landmark_id
        self.move = Circle(self.cfg, self._at(self.view.way_out), 'beacon', self.ring,
                           clockwise=False, laps=LAPS, drive=self.drive_cfg, avoid=True,
                           place=self._round(self.circled_exit,
                                             self._at(self.view.way_out)))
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
                                arrive_m=self.side.ring_m + 0.5 if self.side.ring_m else 1.5)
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

    def _see_far(self, ctx):
        """
        Keep where a blue light is seen beyond the map's reach (not the ENTRY): self.far.

        In the transit only: before it the far blue light is the ENTRY (rally_s4, 2026-12-14:
        seen far while finding it, Azure took the ENTRY for the EXIT, 28 s without a path).
        """
        if self.phase != 'transit' or ctx.detections_time == self.far_frame or \
                ctx.boat_xy is None:
            return
        self.far_frame = ctx.detections_time
        entry = self.placer.at.get(self.entry_id) or self.memory.get('entry_xy')
        for name, xy in detections_xy(ctx):
            if name != 'beacon_blue' or math.dist(xy, ctx.boat_xy) <= FAR_M or \
                    (entry is not None and math.dist(xy, entry) <= ENTRY_M) or \
                    any(math.dist(xy, g) <= FAR_THERE_M for g in self.far_gone):
                continue
            if self.far is not None and math.dist(xy, self.far[0]) <= FAR_SAME_M:
                at, n = self.far
                self.far = ((at[0] + FAR_ALPHA * (xy[0] - at[0]),
                             at[1] + FAR_ALPHA * (xy[1] - at[1])), n + 1)
            elif self.far is None or self.far[1] < FAR_BOXES:
                self.far = (xy, 1)

    def _far_exit(self, ctx):
        """
        Return where to look for the EXIT the map does not have yet, or None.

        A blue light seen far (_see_far), else where the other boat circled its EXIT; there
        and no EXIT on the map: not it.
        """
        far = self.far[0] if self.far is not None and self.far[1] >= FAR_BOXES else None
        entry = self.placer.at.get(self.entry_id) or self.memory.get('entry_xy')
        if far is not None and entry is not None and math.dist(far, entry) <= ENTRY_M:
            self.far = far = None
        if far is not None and math.dist(ctx.boat_xy, far) <= FAR_THERE_M:
            self.far_gone.append(far)
            self.far = far = None
        mine = far is not None
        if far is None:
            far = peer_found(ctx, 'task1_exit')
            if far is not None and math.dist(ctx.boat_xy, far) <= FAR_THERE_M:
                self.far_gone.append(far)
            if far is not None and any(math.dist(far, g) <= FAR_THERE_M for g in self.far_gone):
                far = None
        if far is None:
            return None
        if self.result.get('far') != ('seen' if mine else 'peer'):
            self.result['far'] = 'seen' if mine else 'peer'
            self.log('task1: a blue light far off, the EXIT perhaps: going to look' if mine
                     else 'task1: looking for the EXIT where the other boat found it')
        return far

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
            self.look_at = self.cover.next_point(here, centre, buoys, along,
                                                 ctx.heading)
            if self.look_at is None:          # everything looked at: look again
                self.cover.seen.clear()
                self.look_at = self.cover.next_point(here, centre, buoys, along,
                                                     ctx.heading)
        self.side.aim(self.look_at)

    def _keep_entry(self):
        """
        Keep the ENTRY the ENTRY once found.

        A short look at a flashing light can show it steady or only blue; taken for the EXIT,
        the boat would circle the ENTRY twice.
        """
        place = self.placer.at.get(self.entry_id) or self.memory.get('entry_xy')
        if place is None:
            return
        v = self.view
        for b in v.buoys:
            if b.landmark_id == self.entry_id or (
                    b.role in ('entry', 'exit', 'blue')
                    and math.dist(self._at(b), place) <= ENTRY_M):
                if v.way_out is b:
                    v.way_out = None
                b.role = 'entry'
                if v.entry is None or b.landmark_id == self.entry_id:
                    v.entry = b

    def _ring_for(self, at, ctx):
        """Return the lap's radius: ring_m, less when another buoy stands near (NEAR_LAP_M)."""
        others = [math.dist(xy, at) for xy, _ in self._buoys(ctx) if math.dist(xy, at) > NEW_M]
        ring = min(others, default=math.inf) - NEAR_LAP_M
        # In steps: the goal must not change with every centimetre a buoy is moved
        return max(RING_MIN_M, min(self.task.ring_m, 0.5 * math.floor(2.0 * ring))) \
            if math.isfinite(ring) else self.task.ring_m

    def _round(self, landmark_id, at):
        """Return Circle's place(ctx): the landmark's place now and everything else's."""
        last = [at]

        def place(ctx):
            last[0] = self.placer.at.get(landmark_id, last[0])
            return last[0], [(xy, BUOY_M) for xy, _ in self._buoys(ctx)
                             if math.dist(xy, last[0]) > NEW_M]
        return place

    def _keep_off(self, ctx):
        """Return what the way between buoys keeps off: the buoys and the other boats."""
        return self._buoys(ctx) + peer_marks(ctx)

    def _buoys(self, ctx):
        """Return [(xy, role)] of all that is known: beacons by role, the rest 'object'."""
        out = [(self._at(b), b.role) for b in self.view.buoys]
        # The ENTRY is out of view right after its lap, the drift as it was then: more room
        out += [(xy, 'wide') for xy, role in out if role == 'entry']
        sx, sy = self.placer.shift
        out += [((lm['east'] + sx, lm['north'] + sy), 'object') for lm in ctx.landmarks
                if lm['confirmed'] and lm['kind'] != 'beacon']
        # What the camera sees now and the map has not got yet (it takes nothing new in a
        # turn) is an obstacle all the same
        if ctx.now - ctx.detections_time <= FRAME_AGE_S:
            for xy in self.placer.new:
                if math.dist(xy, ctx.boat_xy) <= LOOK_M and \
                        all(math.dist(xy, p) > NEW_M for p, _ in out):
                    out.append((xy, 'object'))
        return out

    def _at(self, buoy):
        return self.placer.at.get(buoy.landmark_id, buoy.xy)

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
        peer = peer_found(ctx, 'task1')           # the other boat's ENTRY: looked at first
        if peer is not None and self.hint != peer:
            self.log('task1: the other boat found the ENTRY, looking there first')
            self.hint = peer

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
