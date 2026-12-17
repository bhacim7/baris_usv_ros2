"""
Paths that pass red buoys to starboard and green ones to port (RoboBoat 2027 Task 1).

The rule (RobotX 2026, which the 2027 Primer follows): a buoy counts as passed when it is
the closest buoy on that side when directly abeam; a counted red must be to starboard, a
counted green to port. Port and starboard are the boat's own, whichever way it is heading
then: the Primer's drawn path winds and partly doubles back, so walls drawn for the
direction ENTRY -> EXIT would forbid it. On top of the rule (decided 2026-12-01): a red or
green passed within NEAR_M must be on its side even if another buoy is closer, so that no
judge has to measure.

  Referee   watches a moving boat and notes every pass, right or wrong (the planner's
            tests, the run report)
  Search    A* over place and heading: poses STEP_M apart, the heading turning at most one
            of HEADINGS sectors a step (a circle of 2.5 m radius, which the boat can do
            under way). A step that breaks the rule or comes within `keep` of a buoy is
            not taken. The first heading is free (the boat turns on the spot), at a cost.
            run(n) does n expansions and can be called again: the navigator spreads a
            search over its cycles
  Planner   the searches in order of preference until one finds a path: WIDE_M instead of
            NEAR_M, then NEAR_M, then less room round the buoys, then the bare rule

Walls (segments with their own clearance, e.g. the marina's dock) may be given too.

A buoy here is (xy, role): role red, green, or anything else (off, unknown, entry, exit),
which may be passed on either side. Map east / north metres, headings in radians
counter-clockwise from east. Pure geometry, no numpy; ROS-free, unit tested
(test/test_side_path.py).
"""

import heapq
import math

NEAR_M = 7.0
WIDE_EXTRA_M = 0.8            # more room round a buoy given as role 'wide'
# Round another boat (role 'boat'): 5 m off its antenna (decided 2026-12-10: the boats do
# the same tasks at once, 5 m apart; was 3.2 m); fleet_s3: 2.4 m was the path's edge, the
# turn onto it cut inside and they met
BOAT_EXTRA_M = 3.4
WIDE_M = 10.0                 # tried first: room for what the map has wrong
HEADINGS = 16
SECTOR = 2.0 * math.pi / HEADINGS
STEP_M = 1.0
CELL_M = 0.5                  # poses in one cell with one heading are one state
TURN_COST_M = 0.1             # a step that turns costs this much more
SPOT_COST_M = 0.4             # per sector turned on the spot at the start
SWING_M = 2.2                 # beside a buoy that turn costs SWING_FACTOR times as much
SWING_FACTOR = 5.0
# ... and if that turn brings a buoy abeam on its wrong side (only a turn on the very spot
# would not pass it):
SWEEP_COST_M = 20.0
# Off the field: no buoy within OPEN_M. Going round the whole field breaks no rule and is
# no passage either (Task 1). It makes the straight-line estimate A* steers by too low over
# open water, so a long way there takes many more expansions: 0 where that is not wanted
OPEN_M = 6.0
OPEN_COST = 1.5               # share more per step there
STRAY_COST = 0.15             # share more per step away from the path followed so far
STRAY_M = 1.0
MARGIN_M = 8.0                # searched this far outside the buoys, the start and the goal
GOAL_M = 1.0
GOAL_DEEP_M = 0.5             # a goal deeper than this in a keep is moved to its edge ...
GOAL_EDGE_M = 0.05            # ... this far outside
RING_SLACK_M = 1.0            # a ring is reached this near it
# Hull centre to buoy centre: 0.26 m float + 0.39 m half beam is a touch. The second is for
# gaps the first does not fit through (GPS and map errors are then in the margin)
KEEPS_M = (1.6, 1.2)
PIVOT_M = 1.2                 # the Referee: a tighter turn than this is on the spot
MAX_EXPANSIONS = 40000
SLACK_M = 1.0                 # the planner's margin on NEAR_M and on "closest"


def relative(pose, points):
    """Return each point's (ahead, left) seen from pose (x, y, heading)."""
    x, y, h = pose
    c, s = math.cos(h), math.sin(h)
    return [((px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c) for px, py in points]


def is_wrong(role, left):
    """Return True when a buoy of this role must not be abeam on this side."""
    return (role == 'red' and left) or (role == 'green' and not left)


def closest_on_side(i, rel, slack_m=0.0):
    """Return True when no buoy on its side is closer than buoy i (by more than slack_m)."""
    left = rel[i][1] > 0.0
    d = math.hypot(*rel[i])
    return all(j == i or (r[1] > 0.0) != left or math.hypot(*r) >= d - slack_m
               for j, r in enumerate(rel))


def when_abeam(i, before, after):
    """Return every buoy's (ahead, left) at the moment buoy i is abeam between two poses."""
    f = before[i][0] / (before[i][0] - after[i][0])
    return [(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            for a, b in zip(before, after)]


def _segment_dist(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    n2 = ax * ax + ay * ay
    u = 0.0 if n2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n2))
    return math.hypot(p[0] - a[0] - u * ax, p[1] - a[1] - u * ay)


def winding(path, xy):
    """Return the angle (rad, + counter-clockwise) a path [(x, y, ...)] sweeps round xy."""
    total, last = 0.0, None
    for p in path:
        a = math.atan2(p[1] - xy[1], p[0] - xy[0])
        if last is not None:
            total += math.remainder(a - last, 2.0 * math.pi)
        last = a
    return total


def same_way(a, b, points, near_m=15.0):
    """
    Return True when two paths with (about) the same ends go round every point on one side.

    Their windings round a point within near_m of either path differ by less than half a
    turn (a path round the other side of a buoy differs by about a whole one).
    """
    for xy in points:
        if min(math.dist(p[:2], xy) for p in list(a) + list(b)) > near_m:
            continue
        if abs(winding(a, xy) - winding(b, xy)) > math.pi:
            return False
    return True


def arrived(pose, goal, ring_m=0.0, clockwise=False):
    """Return True at the goal: the point, or its ring with the goal on the inner side."""
    d = math.dist(pose[:2], goal)
    if ring_m <= 0.0:
        return d <= GOAL_M
    left = relative(pose, [goal])[0][1]
    return d <= ring_m + RING_SLACK_M and (-left if clockwise else left) > 0.5


class Referee:
    """Note every pass of a boat through the field, pose by pose."""

    def __init__(self, near_m=NEAR_M):
        self.near_m = near_m
        self.passes = []          # dicts: id, role, side, distance, counted, wrong, at
        self._last = None         # the last pose

    def update(self, pose, buoys, at=None):
        """
        Take the boat's next pose and the buoys [(id, xy, role)] as they are now.

        Turning on the spot passes nothing: a pose within 0.1 m of the last is skipped, and
        so is what comes abeam while the boat turns tighter than PIVOT_M.
        """
        if self._last is not None and math.dist(pose[:2], self._last[:2]) < 0.1:
            return
        if self._last is not None and abs(math.remainder(
                pose[2] - self._last[2], 2.0 * math.pi)) * PIVOT_M \
                <= math.dist(pose[:2], self._last[:2]):
            points = [xy for _, xy, _ in buoys]
            before, after = relative(self._last, points), relative(pose, points)
            for i, (bid, _, role) in enumerate(buoys):
                if (before[i][0] > 0.0) == (after[i][0] > 0.0):
                    continue
                rel = when_abeam(i, before, after)
                left, d = rel[i][1] > 0.0, math.hypot(*rel[i])
                counted = closest_on_side(i, rel)
                self.passes.append({
                    'id': bid, 'role': role, 'side': 'port' if left else 'starboard',
                    'distance': d, 'counted': counted, 'at': at,
                    'wrong': is_wrong(role, left) and (counted or d < self.near_m)})
        self._last = pose

    @property
    def wrong(self):
        return [p for p in self.passes if p['wrong']]


class Search:
    """
    One A* search; see run().

    goal: a point, or with ring_m the ring of that radius round it, reached going round it
    counter-clockwise (the goal to port) or clockwise (to starboard).
    """

    def __init__(self, start, goal, buoys, keep=KEEPS_M[0], near_m=NEAR_M, ring_m=0.0,
                 prefer=None, clockwise=False, walls=(), open_cost=OPEN_COST):
        self.goal, self.ring_m, self.keep, self.near_m = goal, ring_m, keep, near_m
        self.open_cost = open_cost
        self.clockwise = clockwise
        self.walls = list(walls)      # [((x, y), (x, y), clearance)]: e.g. the marina's dock
        self.points = [xy for xy, _ in buoys]
        self.roles = [role for _, role in buoys]
        self.colored = [i for i, r in enumerate(self.roles) if r in ('red', 'green')]
        # The goal's own buoy is kept off by its ring, not by keep
        self.obstacles = [(p, keep + {'wide': WIDE_EXTRA_M, 'boat': BOAT_EXTRA_M}.get(role, 0.0))
                          for p, role in buoys
                          if not (ring_m > 0.0 and math.dist(p, goal) < 0.5)]
        self.unreachable = False
        if ring_m == 0.0:
            self.goal = self._reachable(goal, start)
            self.unreachable = not self._room_at(self.goal)
        xs = [p[0] for p in self.points] + [start[0], goal[0]]
        ys = [p[1] for p in self.points] + [start[1], goal[1]]
        self.box = (min(xs) - MARGIN_M, max(xs) + MARGIN_M,
                    min(ys) - MARGIN_M, max(ys) + MARGIN_M)
        self.prefer = None
        if prefer:
            self.prefer = set()
            for p in prefer:
                self.prefer.update(self._around(p[0], p[1]))
        self.path = None              # [(x, y, heading)] once found
        self.cost = math.inf          # and what it cost
        self.failed = False
        self.expanded = 0
        self._cost, self._came, self._done, self._heap = {}, {}, set(), []
        self._count = 0
        self._push(tuple(start), 0.0, None)
        for way in (1, -1):
            for k in range(1, HEADINGS // 2 + 1):
                self._push(*self._spot(start, way, k))

    def _reachable(self, goal, start):
        """
        Return the goal, moved to the edge of a keep it lies deeper in than GOAL_DEEP_M.

        No pose that keeps it is within GOAL_M of such a goal: the search ran to
        MAX_EXPANSIONS for nothing, level after level (badge_s5..s7, 2026-12-16: a copy of the
        target or the START on the map, the other boat beside the goal; 200-400 navigator
        cycles, the boat stood 16 s or sprinted on along its old way into the yellow).
        """
        for _ in range(4):
            deep = [(keep - math.dist(p, goal), p, keep) for p, keep in self.obstacles
                    if math.dist(p, goal) < keep - GOAL_DEEP_M]
            if not deep:
                break
            _, p, keep = max(deep)
            d = math.dist(p, goal)
            if d > 1e-3:
                u = ((goal[0] - p[0]) / d, (goal[1] - p[1]) / d)
            else:                             # on it: out on the start's side
                e = math.dist(p, start[:2]) or 1.0
                u = ((start[0] - p[0]) / e, (start[1] - p[1]) / e)
            goal = (p[0] + u[0] * (keep + GOAL_EDGE_M), p[1] + u[1] * (keep + GOAL_EDGE_M))
        return goal

    def _room_at(self, goal):
        """Whether any spot within GOAL_M of the goal keeps every keep (else: no arriving)."""
        spots = [goal] + [(goal[0] + r * math.cos(a), goal[1] + r * math.sin(a))
                          for r in (0.3, 0.6, 0.9)
                          for a in (2.0 * math.pi * k / 12 for k in range(12))]
        return any(all(math.dist(p, q) >= keep for p, keep in self.obstacles) and
                   all(_segment_dist(q, a, b) >= keep for a, b, keep in self.walls)
                   for q in spots)

    def _spot(self, start, way, sectors):
        """Return (pose, cost) after turning so many sectors on the spot at the start."""
        # Turned on the spot beside a buoy, the bow or the stern swings onto it
        beside = any(math.dist(p, start[:2]) < SWING_M for p in self.points)
        cost, pose = 0.0, tuple(start)
        for k in range(1, sectors + 1):
            turned = (start[0], start[1], start[2] + way * k * SECTOR)
            cost += SPOT_COST_M * (SWING_FACTOR if beside else 1.0)
            if self._breaks_rule(relative(pose, self.points), relative(turned, self.points)):
                cost += SWEEP_COST_M
            pose = turned
        return pose, cost, None

    def _step_cost(self, pose, nxt, turned, length=STEP_M):
        """Return what a step costs, or None when it is not allowed (too near, the rule)."""
        if not self._allowed(nxt, pose):
            return None
        rel1 = relative(nxt, self.points)
        if self._breaks_rule(relative(pose, self.points), rel1):
            return None
        step = length + (TURN_COST_M if turned else 0.0)
        if self.open_cost and rel1 and min(a * a + b * b for a, b in rel1) > OPEN_M ** 2:
            step += self.open_cost
        if self.prefer is not None and (round(nxt[0] / STRAY_M),
                                        round(nxt[1] / STRAY_M)) not in self.prefer:
            step += STRAY_COST
        return step

    def cost_of(self, start, poses):
        """
        Return what going from start along poses [(x, y, heading)] costs this search.

        The same costs as a path it finds: the turn on the spot to the first leg, then
        step by step. math.inf when a step breaks the rule or comes too near a buoy.
        """
        if not poses:
            return math.inf
        first = poses[0]
        if math.dist(start[:2], first[:2]) > 0.3:
            first = (start[0], start[1],
                     math.atan2(first[1] - start[1], first[0] - start[0]))
            poses = [first] + list(poses)
        turn = math.remainder(first[2] - start[2], 2.0 * math.pi)
        sectors = round(abs(turn) / SECTOR)
        cost = self._spot(start, 1 if turn > 0.0 else -1, sectors)[1] if sectors else 0.0
        pose = (start[0], start[1], first[2])
        for nxt in poses[1:]:
            turned = abs(math.remainder(nxt[2] - pose[2], 2.0 * math.pi)) > 0.1
            step = self._step_cost(pose, nxt, turned, math.dist(pose[:2], nxt[:2]))
            if step is None:
                return math.inf
            cost, pose = cost + step, nxt
        return cost

    @staticmethod
    def _around(x, y):
        cx, cy = round(x / STRAY_M), round(y / STRAY_M)
        return [(cx + i, cy + j) for i in (-1, 0, 1) for j in (-1, 0, 1)]

    @staticmethod
    def _key(pose):
        return (round(pose[0] / CELL_M), round(pose[1] / CELL_M),
                round(pose[2] / SECTOR) % HEADINGS)

    def _push(self, pose, cost, came):
        key = self._key(pose)
        if key in self._done or cost >= self._cost.get(key, math.inf):
            return
        self._cost[key] = cost
        left = max(0.0, math.dist(pose[:2], self.goal) - self.ring_m)
        # The pose, its cost and where it came from travel together: two poses of one cell
        # may wait here, and the one that comes off first is the one the path must hold
        self._count += 1
        heapq.heappush(self._heap, (cost + left, self._count, key, pose, cost, came))

    def _arrived(self, pose):
        return arrived(pose, self.goal, self.ring_m, self.clockwise)

    def _allowed(self, pose, start):
        """Return True when a pose is in the box and off the buoys (or moving off one)."""
        x, y, _ = pose
        x0, x1, y0, y1 = self.box
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return False
        if self.ring_m > 0.0:
            d = math.dist((x, y), self.goal)
            if d < 0.75 * self.ring_m and d <= math.dist(start[:2], self.goal):
                return False
        for a, b, keep in self.walls:
            d = _segment_dist((x, y), a, b)
            if d < keep and d <= _segment_dist(start[:2], a, b):
                return False
        for p, keep in self.obstacles:
            if abs(p[0] - x) < keep and abs(p[1] - y) < keep:
                d = math.dist(p, (x, y))
                if d < keep and d <= math.dist(p, start[:2]):
                    return False
        return True

    def _breaks_rule(self, rel0, rel1):
        for i in self.colored:
            if (rel0[i][0] > 0.0) == (rel1[i][0] > 0.0):
                continue
            rel = when_abeam(i, rel0, rel1)
            if is_wrong(self.roles[i], rel[i][1] > 0.0) and (
                    math.hypot(*rel[i]) < self.near_m + (SLACK_M if self.near_m else 0.0)
                    or closest_on_side(i, rel, SLACK_M)):
                return True
        return False

    def run(self, expansions=MAX_EXPANSIONS):
        """Expand up to so many poses; returns True when finished (self.path or failed)."""
        if self.unreachable:              # no room at the goal: this level at once, not later
            self.failed = True
            return True
        for _ in range(expansions):
            while self._heap and self._heap[0][2] in self._done:
                heapq.heappop(self._heap)
            if not self._heap or self.expanded >= MAX_EXPANSIONS:
                self.failed = True
                return True
            _, _, key, pose, cost, came = heapq.heappop(self._heap)
            self._done.add(key)
            self._came[key] = came
            self.expanded += 1
            if self._arrived(pose):
                self.cost = cost
                self.path = [pose]
                while self._came[key] is not None:
                    key, pose = self._came[key]
                    self.path.append(pose)
                self.path.reverse()
                return True
            for turn in (-1, 0, 1):
                mid = pose[2] + 0.5 * turn * SECTOR
                nxt = (pose[0] + STEP_M * math.cos(mid), pose[1] + STEP_M * math.sin(mid),
                       pose[2] + turn * SECTOR)
                if self._key(nxt) in self._done:
                    continue
                step = self._step_cost(pose, nxt, turn != 0)
                if step is not None:
                    self._push(nxt, cost + step, (key, pose))
        return False


class Planner:
    """The searches for one start and goal, in order of preference, over several cycles."""

    def __init__(self, start, goal, buoys, ring_m=0.0, prefer=None, clockwise=False,
                 walls=(), open_cost=OPEN_COST):
        self._args = (start, goal, buoys)
        self._ring, self._prefer, self._clockwise = ring_m, prefer, clockwise
        self._walls, self._open_cost = walls, open_cost
        self._levels = [(KEEPS_M[0], WIDE_M)] + [(keep, NEAR_M) for keep in KEEPS_M] \
            + [(KEEPS_M[-1], 0.0)]
        self.level = -1               # the one being searched / that found the path
        self.path = None
        self.cost = math.inf
        self.finished = False
        self.expanded = 0
        self._next()

    def _next(self):
        self.level += 1
        if self.level >= len(self._levels):
            self.finished = True
            return
        keep, near = self._levels[self.level]
        self._search = Search(*self._args, keep=keep, near_m=near, ring_m=self._ring,
                              prefer=self._prefer, clockwise=self._clockwise,
                              walls=self._walls, open_cost=self._open_cost)

    def run(self, expansions=MAX_EXPANSIONS):
        """Search on; returns True when finished (path, or None: no way)."""
        while not self.finished and expansions > 0:
            before = self._search.expanded
            if self._search.run(expansions):
                if self._search.path is not None:
                    self.path, self.finished = self._search.path, True
                    self.cost = self._search.cost
                else:
                    self._next()
                    expansions -= 1
            spent = max(0, self._search.expanded - before)
            self.expanded += spent
            expansions -= max(1, spent)
        return self.finished

    @property
    def goal(self):
        return self._args[1]

    @property
    def ring_m(self):
        return self._ring

    @property
    def points(self):
        return [xy for xy, _ in self._args[2]]

    def cost_of(self, start, poses):
        """Return what start -> poses costs at the level that found the path (Search)."""
        return self._search.cost_of(start, poses)


def plan(start, goal, buoys, ring_m=0.0, prefer=None, clockwise=False, walls=()):
    """Return the path [(x, y, heading)] found at once, or None."""
    p = Planner(start, goal, buoys, ring_m, prefer, clockwise, walls)
    while not p.run():
        pass
    return p.path
