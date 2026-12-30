"""
The first tasks of the 2027 mission manager (step 6c): rally, hold, home.

  rally  go to a point and keep station there (2027 Task 5 Core: "rally at the GPS point
         RoboCommand gives"). Parameters lat, lon (degrees); hold_s (optional, s): DONE
         after holding that long (factories' default: RALLY_HOLD_S); 0 = it holds until
         the manager moves on (the next request, the task's or the run's timeout)
  hold   keep station where the boat is when the task starts
  to_<task>  go to the point near a task that the operator's list gives (usv_core.task_list):
         metres ahead and right of the boat as the run started. DONE once there, no holding
  home   back to where the run started (memory start_xy) and keep station there: what
         the boat does when nothing is left or time is up (decided 2026-11-11)

Keeping station (Hold): the boat has no brakes and drifts, so it is a band, not a point:
inside hold_m the thrusters are neutral; drifted out past leave_m it drives back (DriveTo,
round obstacles on the map and the other boats, and with see what the camera sees that
the map does not explain) to within hold_m. ASSUMED 2.0 / 4.0 m, to be measured.

Two boats at one rally point (2027 step 11b; whether RoboCommand sends both boats to one
point is not known yet, so it is allowed for): the boat that has not got there yet and finds
the other one heard within SHARE_M of the point and nearer it than itself holds SHARE_M off
the point instead, on its own side (yielded_to in the result). The first one there keeps
the point; the rule is the same on both boats, so they agree without a message. Once
that boat is gone (not heard for PEER_FRESH_S, or more than SHARE_M + BACK_M from the
point: fleet_s2 Azure held 5.8 m off for its whole hold after Marine had left) the point
is its own again: it drives there and the hold starts over (back_at in the result).
Every task here notes what happened in `result` (arrived, times driven back), for the
RoboCommand reports (step 6d). ROS-free, unit tested (test/test_mission_tasks.py).
"""

import math

from usv_core.roboboat_drive import DriveTo, PEER_FRESH_S
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.task_list import point as list_point, TASKS, TO
from usv_core.world_map import enu

HOLD_M = 2.0
APPROACH_M = 3.0              # a task's point is reached this near: from there it looks round
# A rally holds its point this long, then the interrupted task goes on (decided 2026-12-02;
# nothing says the judges will send an end)
RALLY_HOLD_S = 15.0
LEAVE_M = 4.0
SHARE_M = 5.0                 # a rally point another boat holds: this far off it
BACK_M = 2.0                  # that boat this much further off: the point is free again


class Hold:
    """Keep station at a point (map east / north metres), or where the boat is if None."""

    def __init__(self, cfg, point=None, hold_s=0.0, hold_m=HOLD_M, leave_m=LEAVE_M,
                 drive=None):
        self.cfg, self.drive_cfg = cfg, drive
        self.point, self.hold_s, self.hold_m, self.leave_m = point, hold_s, hold_m, leave_m
        self.move = None
        self.arrived_at = None
        self.result = {}
        self.reports = []

    def take_reports(self):
        """Return the reports made since the last call (the mission manager takes them)."""
        out, self.reports = self.reports, []
        return out

    def start(self, ctx):
        if self.point is None and ctx.boat_xy is not None:
            self.point = ctx.boat_xy
        self.move, self.arrived_at = None, None
        self.result = {'returns': 0}

    def step(self, ctx):
        if ctx.boat_xy is None or self.point is None:
            return RUNNING, None              # no map yet: wait, neutral
        d = math.dist(ctx.boat_xy, self.point)
        if self.move is None and (self.arrived_at is None or d > self.leave_m):
            if self.arrived_at is not None:
                self.result['returns'] += 1
            self.move = DriveTo(self.cfg, self.point, arrive_m=self.hold_m,
                                drive=self.drive_cfg, see=True)
            self.move.start(ctx)
        if self.move is not None:
            state, cmd = self.move.step(ctx)
            if state == RUNNING:
                return RUNNING, cmd
            self.move = None
            if self.arrived_at is None:
                self.arrived_at = ctx.now
                self.result['arrived_at'] = ctx.now
                self.reports.append({'type': 'arrived', 'lat': ctx.lat or None,
                                     'lon': ctx.lon or None})
        if self.hold_s > 0 and ctx.now - self.arrived_at >= self.hold_s:
            return DONE, None
        return RUNNING, None                  # in the band: neutral, drift

    def summary(self, ctx):
        if self.arrived_at is None:
            return 'not there yet'
        returns = self.result.get('returns', 0)
        gave = self.result.get('yielded_to')
        if gave and 'back_at' in self.result:
            gave = f', gave way to {gave} until it left'
        elif gave:
            gave = f', {SHARE_M:.0f} m off the point ({gave} was there)'
        return (f'held {ctx.now - self.arrived_at:.0f} s, driven back {returns} times'
                + (gave or ''))


class Rally(Hold):
    """Go to a latitude / longitude and keep station there (Task 5 Core)."""

    def __init__(self, cfg, lat, lon, hold_s=0.0, drive=None):
        super().__init__(cfg, None, hold_s, drive=drive)
        self.lat, self.lon = float(lat), float(lon)

    def start(self, ctx):
        super().start(ctx)
        self.point = self.own = None
        self.gave_way = None              # the peer's number while holding off for it
        self._place(ctx)

    def _place(self, ctx):
        if self.point is None and ctx.map_origin is not None:
            self.point = self.own = enu(self.lat, self.lon, *ctx.map_origin)

    def step(self, ctx):
        self._place(ctx)
        if self.point is None:
            return RUNNING, None              # no map origin yet: wait, neutral
        self._share(ctx)
        return super().step(ctx)

    def _share(self, ctx):
        """Give way to another boat already at the point: hold SHARE_M off it; back after."""
        if ctx.boat_xy is None:
            return
        fresh = {p.get('number'): p for p in ctx.peers or ()
                 if p.get('xy') is not None and p.get('age_s', 0.0) <= PEER_FRESH_S}
        if self.gave_way is not None:
            peer = fresh.get(self.gave_way)
            if peer is None or math.dist(peer['xy'], self.own) > SHARE_M + BACK_M:
                self.point, self.gave_way = self.own, None
                self.result['back_at'] = ctx.now
                self.move = self.arrived_at = None    # to the point; the hold starts over
            return
        if self.arrived_at is not None or 'back_at' in self.result:
            return
        mine = math.dist(ctx.boat_xy, self.point)
        for number, peer in fresh.items():
            theirs = math.dist(peer['xy'], self.point)
            if theirs < SHARE_M and theirs < mine:
                away = ((ctx.boat_xy[0] - self.point[0]) / (mine or 1.0),
                        (ctx.boat_xy[1] - self.point[1]) / (mine or 1.0))
                self.point = (self.point[0] + SHARE_M * away[0],
                              self.point[1] + SHARE_M * away[1])
                self.result['yielded_to'] = peer.get('name', '?')
                self.gave_way = number
                self.move = None              # plan to the new point
                return


class Home(Hold):
    """Back to where the run started (memory start_xy) and keep station there."""

    def start(self, ctx):
        super().start(ctx)
        self.point = ctx.memory.get('start_xy') or ctx.boat_xy


class Approach:
    """Go to the point near a task (ahead, right of the run's start) and be done there."""

    def __init__(self, cfg, ahead, right, drive=None):
        self.cfg, self.drive_cfg = cfg, drive
        self.ahead, self.right = float(ahead), float(right)
        self.move = self.goal = None

    def start(self, ctx):
        self.move = self.goal = None

    def step(self, ctx):
        if self.move is None:
            start = ctx.memory.get('start_xy') or ctx.boat_xy
            if start is None:
                return RUNNING, None              # no map yet: wait, neutral
            self.goal = list_point(start, ctx.memory.get('start_heading', ctx.heading),
                                   self.ahead, self.right)
            self.move = DriveTo(self.cfg, self.goal, arrive_m=APPROACH_M, drive=self.drive_cfg,
                                see=True)
            self.move.start(ctx)
        return self.move.step(ctx)

    def summary(self, ctx):
        left = f', {math.dist(ctx.boat_xy, self.goal):.1f} m from it' \
            if ctx.boat_xy is not None and self.goal is not None else ''
        return f'the point {self.ahead:g} m ahead, {self.right:g} m right of the start{left}'


class Refused:
    """A task whose parameters are wrong: skipped at once, saying why."""

    def __init__(self, why):
        self.why = why

    def start(self, ctx):
        pass

    def step(self, ctx):
        return SKIPPED, None

    def summary(self, ctx):
        return self.why


def factories(cfg, drive=None, rally_hold_s=RALLY_HOLD_S):
    """
    Return {name: factory(params)} for rally, hold and to_<task>, and the home factory.

    A rally holds its point rally_hold_s once there unless the request says how long
    (hold_s), then the task it interrupted goes on.
    """
    def rally(params):
        try:
            lat, lon = float(params['lat']), float(params['lon'])
        except (KeyError, TypeError, ValueError):
            return Refused('rally needs lat and lon')
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return Refused('rally needs lat and lon')
        return Rally(cfg, lat, lon, float(params.get('hold_s', rally_hold_s)), drive)

    def hold(params):
        return Hold(cfg, None, float(params.get('hold_s', 0.0)), drive=drive)

    def home(params):
        return Home(cfg, drive=drive)

    def approach(params):
        return Approach(cfg, params['ahead'], params['right'], drive)
    return {'rally': rally, 'hold': hold, **{TO + t: approach for t, _, _ in TASKS}}, home
