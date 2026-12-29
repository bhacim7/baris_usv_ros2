"""
Task 3, Navigate the Marina, Core (RoboBoat 2027, step 10): dock in the free bay.

  find      the marina (usv_core.marina_model, from the map): towards the hint if there is
            one (ahead, left of where the run started, as someone on the shore would say
            it), then where the camera has not looked yet. Once some of it is seen but not
            all three bays (a small indicator is not in every frame, one may be behind a
            vessel), or all three but not every colour, the boat stops SCAN_M off it and
            turns slowly to and fro to look, without going away; only after SCAN_S does it
            look elsewhere (or give up: no free bay)
  approach  to the chosen bay's centre line, before_m out beyond the fingers (side_path,
            the dock's fingers and edge as walls; nothing on the water is passed by colour)
  align     turn on the spot to face into the bay
  dock      slowly in along its centre line, bow first, until the bow is stop_m off the
            deck. The bay leaves 0.37 m each side and the GPS drifts metres; the map placed
            the bay up to 1.3 m off in Gazebo (mr_s1, mr_s2: the boat backed out three times
            while it was within 0.1 m of the line). So in the last metres the bay is
            measured from the boat: the camera's box of its indicator (or its two windows)
            minus the boat's fix, both from the same GPS, so the drift cancels; between
            boxes the boat's own motion carries it on. Only the bay's direction comes from
            the map. A hull more than off_line_m off the line going in backs out and tries
            again (at most tries times). Before the fingers the camera must have measured
            the bay in BAY_FRAMES frames, else there is no bay here: back, and look for the
            marina again. shift_s1 (2026-12-26): the map had it 6 m off, no box matched, and
            Marine docked in open water and reported it (18 true dockings: 149-316 frames)
  hold      hold_s still in the bay (decided 2026-12-02: 5 s), the docking reported
  out       astern, straight out, until clear of the fingers
  clear     on along the bay's line to CLEAR_M off the dock; done. A boat that waits next
            (for the other boat's task) waits there, not at the bays' mouth: thorough_s4
            (2026-12-20) Marine waited 60 s 4 m before the bays while its GPS moved 2 m

The bays' colours: from frames that show the three bays together (their indicators, or a
building's two windows for one whose indicator is hidden), ordered along the row. Within one
frame the boxes share the GPS's error, so the order holds; the map's colours do not: a boat
near the bays while its GPS moves a bay's pitch (2 m in a minute in Gazebo) adds a bay's
sightings to its neighbour's landmark (merge_radius_m 1.5) and the colour (its last 15
sightings) moves to the neighbour (thorough_s3/s4, 2026-12-20: the green moved to the next
bay; 'no free bay', the badge's marina skipped). A bay is chosen once the frames have read
the colours, looking round for at most SCAN_S, else by the map's.

An urgent request (a rally) while in the bay waits: the mission manager calls leave(), the
boat backs out, then the request takes over. Once the boat has docked (the docking reported,
memory marina_docked) the task is done, even if the hold was cut short: started again
later it ends at once (fleet_s1, 2026-12-03: a rally in the hold sent it back to the
marina, where the bay it had docked in now showed a lit window and it went into the
neighbour); before that it starts over (find).

The hull's real length is used here (1.18 m, decided 2026-12-02); the 1.7 m kept round
buoys elsewhere would not fit the 2 m bay. ROS-free, unit tested (test/test_marina_task.py).
"""

from collections import Counter, deque
from dataclasses import dataclass
import math

from usv_core import marina_model
from usv_core.roboboat_drive import (BACK_PWM, detections_xy, DriveTo, found_here,
                                     PathFollower, peer_found, peer_marks, peer_near,
                                     seen_objects)
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.safe_passage_task import Coverage, Placer, SideDrive
from usv_core.world_map import kind_of

MARINA_KINDS = ('indicator', 'just', 'window')
# An indicator is the marina's only this near its plain ones or its windows (YOLO may call
# the marina's indicator_*); elsewhere it is a numbered RoboBuoy, an obstacle. badge_s1
# (2026-12-15): Task 2's START, indicator_green, was left out of the way and Marine drove
# over it on its way to the marina
OWN_M = 3.0
WALL_M = 0.9                  # path to the dock's edges: half the real hull and a margin
ALIGN_DEG = 5.0
ALIGN_MAX_S = 15.0
OUT_CLEAR_M = 1.5             # backed out until the hull's centre is this far past the fingers
OUT_MAX_S = 15.0
LOOK_FIELD_M = 25.0           # the marina is looked for this near the hint
DOCK_LOOKAHEAD_M = 1.2
IN_BAY = ('dock', 'hold', 'retry', 'out')    # phases it must not be dropped in
LEG_M = 20.0                  # far goals are planned to in legs this long
NO_WAY_S = 10.0               # no path this long: DriveTo round the obstacles instead
SCAN_M = 7.0                  # stopped this far off what is seen of the marina to look at it
SCAN_DEG = 45.0               # turning this far either way of it
SCAN_SHARE = 0.35             # of the spot-turn PWM: slow enough for the map (20 deg/s)
SCAN_S = 30.0
BAY_MATCH_M = 1.0             # a box this near the bay's back (as now known) is of that bay
BAY_FRAMES = 15               # the bay measured in this many frames since align, or it is not here
BAY_ALPHA = 0.3               # a new measurement of the bay's back counts this much
FREE_CLASSES = ('just_green', 'indicator_green')   # YOLO may call it either
RECHOOSE_M = 2.6              # a green indicator this near (a bay's pitch and more) is ours
OFF_FOR_S = 0.6               # off the line this long (one frame can be 0.4 m off: mr_s2)
WINDOW_PAIR_M = (0.3, 0.7)    # two window boxes this far apart are one building's
FRAME_NEAR_M = 8.0            # a frame's box this near the map's middle bay may be the marina's
FRAME_OUT_M = 0.8             # a frame's three bays this near one line (across it)
FRAME_VOTES = 15              # a bay's colour: the most of its last this many frame readings
FRAME_MIN = 3                 # ... once it has this many
CLEAR_M = 12.0                # after docking, out to this far before the bays' line
CLEAR_MAX_S = 25.0
BUSY_M = 6.0                  # the other boat this near the bays' middle: it is docking there
# ... then wait (stopped) once this near the middle (decided 2026-12-10: the boats do the
# marina at once, 5 m apart)
WAIT_M = 10.0


@dataclass(frozen=True)
class MarinaConfig:
    """
    Settings (navigator.yaml roboboat.marina.*).

    hint: where the marina's bays are, (ahead, left) of the run's start; None = look for
    it. dock_share: share of the cruise PWM going into the bay.
    """

    hint: tuple = None
    before_m: float = 4.0
    hold_s: float = 5.0
    stop_m: float = 0.4
    hull_length_m: float = 1.182
    dock_share: float = 0.35
    off_line_m: float = 0.3
    tries: int = 3


class MarinaTask:
    """The Task 3 Core behaviour; see the module's text."""

    def __init__(self, cfg, task_cfg=None, drive=None, log=None):
        self.cfg, self.drive_cfg = cfg, drive
        self.task = task_cfg or MarinaConfig()
        self.log = log or (lambda msg: None)
        self.reports = []
        self.result = {}
        self.phase = None
        self.view = None

    # ------------------------------------------------------------------ task interface
    def start(self, ctx):
        self.memory = ctx.memory
        self.placer = Placer(MARINA_KINDS, consensus=True, forget=False,
                             colored=('indicator', 'just'))
        self.back = None              # the chosen bay's back as measured (map place)
        self.measured = 0             # frames that measured it since align
        self.scan = None              # (since when, which way)
        self._frame_at = None
        self.cover = Coverage()
        self.bay = None                       # the number of the bay chosen
        self.look_at = None
        self.tries = 0
        self.side = SideDrive(self.cfg, self._keep_off, self.drive_cfg, walls=self._walls,
                              leg_m=LEG_M, open_cost=0.0)
        self.fallback = None          # DriveTo while side_path finds no way
        self.seen = []                # seen_objects' memory (what the map does not explain)
        self.follower = PathFollower(self.cfg, DOCK_LOOKAHEAD_M)
        self.leaving = self._leave_now = False
        self.held_from = None
        self.votes = {n: deque(maxlen=FRAME_VOTES) for n in (1, 2, 3)}
        self._colour_at = None
        self._enter(ctx, 'find')
        if self.memory.get('marina_docked'):
            self.log('marina: docked already (put aside after docking): done')
            self.result['held_s'] = 0.0
            self._enter(ctx, 'done')

    @staticmethod
    def forget(memory):
        """
        Forget that this run docked, to do the marina all again (the judges ask for it).

        Where it docked stays as where to look first. thorough_s1 (2026-12-17): Azure's
        marina for the badge ended at once on marina_docked.
        """
        memory.pop('marina_docked', None)
        if memory.get('marina_xy') is not None:
            memory['marina_hint'] = memory['marina_xy']

    def step(self, ctx):
        if ctx.boat_xy is None:
            return RUNNING, None
        self.placer.update(ctx)
        self.view = marina_model.view(self._landmarks(ctx), ctx.boat_xy) or self.view
        self._read_colours(ctx)
        self.cover.look(ctx.now, ctx.boat_xy, ctx.heading)
        if self._leave_now:
            self._leave_now = False
            self._enter(ctx, 'out')
        waiting = self._wait_for_peer(ctx)
        if waiting is not None:
            return waiting
        if self._taken():
            self.log(f'marina: bay {self.bay} is not free now, looking again')
            self.result['taken'] = self.result.get('taken', 0) + 1
            self.bay = None
            self._enter(ctx, 'find')
            return RUNNING, None
        return getattr(self, '_' + self.phase)(ctx)

    def _taken(self):
        """Whether the bay gone to is not free now (before the boat is in it)."""
        if self.phase not in ('approach', 'align') or self.bay is None or self.view is None:
            return False
        return any(b.number == self.bay and (b.occupied or b.indicator == 'red')
                   for b in self.view.bays)

    def _read_colours(self, ctx):
        """Read the bays' colours from this frame (see the module's text) into the view."""
        v = self.view
        if v is None:
            return
        if ctx.now - ctx.detections_time <= 0.5 and ctx.detections_time != self._colour_at:
            self._colour_at = ctx.detections_time
            row = self._frame_row(ctx, v)
            if row is not None:
                for number, colour in zip((1, 2, 3), row):
                    if colour:
                        self.votes[number].append(colour)
        read = {n: Counter(c).most_common(1)[0][0] for n, c in self.votes.items()
                if len(c) >= FRAME_MIN}
        if not read:
            return
        if 'read' not in self.result:
            self.result['read'] = True
            self.log("marina: the bays' colours read in frames: " +
                     ', '.join(f'{n} {c}' for n, c in sorted(read.items())))
        for b in v.bays:
            b.indicator = read.get(b.number, '')      # not read: not free

    def _colours_read(self):
        """Whether the frames have read every bay's colour, or a green one."""
        read = [Counter(c).most_common(1)[0][0] for c in self.votes.values()
                if len(c) >= FRAME_MIN]
        return len(read) == 3 or 'green' in read

    def _frame_row(self, ctx, v):
        """
        Return the three bays' colours in this frame, bay 1 first ('' unseen), or None.

        Its indicator boxes and its buildings' window pairs (a bay whose indicator is
        hidden) near the map's middle, merged within MERGE_M: three, a pitch apart, along
        one line.
        """
        found = [(n, xy) for n, xy in detections_xy(ctx)
                 if kind_of(n) in MARINA_KINDS and math.dist(xy, v.middle) <= FRAME_NEAR_M]
        points = []
        for n, xy in found:
            if kind_of(n) in ('indicator', 'just') and n.endswith(('_red', '_green')):
                points.append([xy, n.rsplit('_', 1)[1]])
        wins = [xy for n, xy in found if kind_of(n) == 'window']
        for i, a in enumerate(wins):
            for b in wins[i + 1:]:
                if WINDOW_PAIR_M[0] <= math.dist(a, b) <= WINDOW_PAIR_M[1]:
                    points.append([((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0), ''])
        merged = []
        for xy, colour in points:
            near = next((m for m in merged if math.dist(m[0], xy) <= marina_model.MERGE_M),
                        None)
            if near is None:
                merged.append([xy, colour])
            elif colour and not near[1]:
                near[1] = colour
            elif colour and near[1] != colour:
                return None                           # two colours at one bay: not this frame
        if len(merged) != 3:
            return None
        local = sorted(((v.local(xy), colour) for xy, colour in merged),
                       key=lambda p: -p[0][0])       # bay 1 first: the furthest along
        gaps = [local[k][0][0] - local[k + 1][0][0] for k in (0, 1)]
        outs = [p[0][1] for p in local]
        if any(abs(g - marina_model.PITCH_M) > marina_model.PITCH_TOL_M for g in gaps) or \
                max(outs) - min(outs) > FRAME_OUT_M:
            return None
        return [colour for _, colour in local]

    def _wait_for_peer(self, ctx):
        """
        Return (RUNNING, command) while the other boat is at the bays, else None.

        Stopped once within WAIT_M of the marina's middle; further off, driven to the point
        WAIT_M out on this side (the hint is within 5 m of a boat docked in bay 2: no path).
        """
        if self.phase not in ('find', 'approach', 'align'):
            return None
        middle = self.view.middle if self.view is not None else self._hint(ctx)
        if middle is None or peer_near(ctx, middle, BUSY_M) is None:
            if self.result.get('waiting'):
                self.result['waiting'] = False
                self.side.start(ctx)
                self.log('marina: the other boat has left the bays')
            return None
        if not self.result.get('waiting'):
            self.result['waiting'] = True
            self.result['waited'] = self.result.get('waited', 0) + 1
            self.log('marina: the other boat is at the bays, waiting')
            self.side.start(ctx)
        d = math.dist(ctx.boat_xy, middle)
        if d <= WAIT_M + 1.0:
            return RUNNING, None
        k = WAIT_M / d
        state, cmd = self._go(ctx, (middle[0] + (ctx.boat_xy[0] - middle[0]) * k,
                                    middle[1] + (ctx.boat_xy[1] - middle[1]) * k))
        return RUNNING, cmd if state == RUNNING else None

    def safe_to_leave(self):
        """Return False while in or at a bay (the mission manager waits for leave())."""
        return self.phase not in IN_BAY

    def leave(self):
        """Get out of the bay for an urgent task: astern now, then wait in find."""
        self.leaving = True
        if self.phase in ('dock', 'hold', 'retry'):
            self.phase = 'out'                # entered at the next step
            self._leave_now = True

    def take_reports(self):
        out, self.reports = self.reports, []
        return out

    def summary(self, ctx):
        parts = [self.phase] + [f'{k} {v}' for k, v in sorted(self.result.items())]
        return ', '.join(parts)

    # ------------------------------------------------------------------ phases
    def _enter(self, ctx, phase):
        self.phase, self.entered = phase, ctx.now
        self.log(f'marina: {phase}' + (f' (bay {self.bay})' if self.bay else ''))
        if phase in ('find', 'approach'):
            self.side.goal = None
            self.side.start(ctx)
        if phase == 'align':
            self.measured = 0
        if phase == 'hold':
            self.held_from = ctx.now
        if phase == 'dock':
            self.off_since = None
            self.follower.reset()
            self.last_t = ctx.now

    def _find(self, ctx):
        v = self.view
        if v is not None and v.complete:
            best = v.best
            unknown = [b for b in v.bays if not b.indicator and not b.occupied]
            looking = self.scan is None or ctx.now - self.scan[0] < SCAN_S
            if looking and (not self._colours_read() or (best is None and unknown)):
                return self._scan(ctx, v.middle)      # a colour not read yet: look on
            if not self._colours_read() and 'map_colours' not in self.result:
                self.result['map_colours'] = True
                self.log("marina: the colours not read in frames, going by the map's")
            if best is None:
                self.result['no_free_bay'] = True
                self.log('marina: no free bay')
                return SKIPPED, None
            self.bay = best.number
            self.result['bay'] = self.bay
            self._enter(ctx, 'approach')
            return RUNNING, None
        hint = self._hint(ctx)
        seen = marina_model.evidence(self._landmarks(ctx))
        if seen is not None and (self.scan is None or ctx.now - self.scan[0] < SCAN_S):
            return self._scan(ctx, seen)
        if hint is not None and self.cover.cell(hint) not in self.cover.seen:
            goal = hint
        else:
            if self.look_at is None or self.cover.cell(self.look_at) in self.cover.seen:
                self.look_at = self.cover.next_point(
                    ctx.boat_xy, hint or ctx.boat_xy, [], heading=ctx.heading)
            goal = self.look_at
        if goal is None:
            return RUNNING, None
        state, cmd = self._go(ctx, goal)
        if state == DONE:
            if goal is self.look_at or goal == hint:
                self.cover.seen.add(self.cover.cell(goal))
            self.look_at = None
        return RUNNING, cmd if state == RUNNING else None

    def _go(self, ctx, goal):
        """Step towards goal: side_path; after NO_WAY_S without a path, DriveTo."""
        self.side.aim(goal)
        since = self.side.no_way_since
        if self.fallback is None and since is not None and ctx.now - since > NO_WAY_S:
            self.result['no_way'] = self.result.get('no_way', 0) + 1
            self.log('marina: no planned path, driving round the obstacles instead')
            self.fallback = DriveTo(self.cfg, goal, drive=self.drive_cfg)
            self.fallback.start(ctx)
        if self.fallback is not None:
            self.fallback.goal = goal
            state, cmd = self.fallback.step(ctx)
            if state == RUNNING:
                return RUNNING, cmd
            self.fallback = None              # there (or stuck): planned paths again
            self.side.start(ctx)
            return (DONE if state == DONE else RUNNING), None
        state, cmd = self.side.step(ctx)
        if state == SKIPPED:                  # held too often: start over, bumps forgotten
            self.result['stuck'] = self.result.get('stuck', 0) + 1
            self.side.start(ctx)
            return RUNNING, None
        return state, cmd

    def _scan(self, ctx, seen):
        """Stop SCAN_M off what is seen of the marina and turn slowly to and fro at it."""
        here = self._centre(ctx)
        d = math.dist(here, seen)
        if self.scan is None and abs(d - SCAN_M) > 2.0:
            # Nearer or further than that: there first (facing it comes with the scan)
            away = ((here[0] - seen[0]) / max(d, 0.1), (here[1] - seen[1]) / max(d, 0.1))
            state, cmd = self._go(ctx, (seen[0] + SCAN_M * away[0],
                                        seen[1] + SCAN_M * away[1]))
            if state == RUNNING:
                return RUNNING, cmd
        if self.scan is None:
            self.scan = (ctx.now, 1.0)
            self.log('marina: part of it seen, looking round')
        err = self._bearing_error(ctx, seen) + self.scan[1] * SCAN_DEG
        if abs(err) < 5.0:
            self.scan = (self.scan[0], -self.scan[1])
        turn = int(math.copysign(self.cfg.spot_turn_pwm * SCAN_SHARE, err))
        return RUNNING, (self.cfg.base_pwm, turn)

    def _approach(self, ctx):
        state, cmd = self._go(ctx, self._entry(ctx))
        if state == RUNNING:
            return RUNNING, cmd
        self._enter(ctx, 'align')
        return RUNNING, None

    def _align(self, ctx):
        self._measure(ctx)
        err = self._bearing_error(ctx, self._target(ctx))
        if abs(err) < ALIGN_DEG or ctx.now - self.entered > ALIGN_MAX_S:
            self._enter(ctx, 'dock')
            return RUNNING, None
        turn = int(math.copysign(self.cfg.spot_turn_pwm * 0.6, err))
        return RUNNING, (self.cfg.base_pwm, turn)

    def _dock(self, ctx):
        self._measure(ctx)
        here = self._centre(ctx)
        off, out = self._bay_local(ctx, here)
        if out < marina_model.FINGER_M + 0.5 and self.measured < BAY_FRAMES:
            self.tries += 1
            self.result['not_there'] = self.result.get('not_there', 0) + 1
            self.log(f'marina: the camera does not see bay {self.bay} here, '
                     'looking for the marina again')
            self._enter(ctx, 'out' if self.tries >= self.task.tries else 'retry')
            return RUNNING, None
        if out <= self._stop_out() + 0.05:
            self._enter(ctx, 'hold')
            self.memory['marina_docked'] = True
            self.memory['marina_xy'] = here       # Task 2: the marina is not its START
            v = self.view                          # for the other boat: before_m before it
            found_here(ctx, 'marina', (v.middle[0] + self.task.before_m * v.out[0],
                                       v.middle[1] + self.task.before_m * v.out[1]))
            self.result['off_line_m'] = round(off, 2)
            self.reports.append({'type': 'docking', 'lat': ctx.lat or None,
                                 'lon': ctx.lon or None,
                                 'fields': {'dock': 'marina', 'slip': str(self.bay)}})
            return RUNNING, None
        if abs(off) <= self.task.off_line_m or out >= marina_model.FINGER_M + 0.5:
            self.off_since = None
        elif self.off_since is None:
            self.off_since = ctx.now
        if self.off_since is not None and ctx.now - self.off_since >= OFF_FOR_S:
            self.result['off_at_retry'] = round(off, 2)
            self.tries += 1
            self.result['retries'] = self.tries
            self.log(f'marina: {off:+.2f} m off the line of the bay going in, backing out')
            self._enter(ctx, 'out' if self.tries >= self.task.tries else 'retry')
            return RUNNING, None
        dt = min(0.5, max(0.001, ctx.now - self.last_t))
        self.last_t = ctx.now
        cmd = self.follower.follow([self._entry(ctx), self._target(ctx)], here, ctx.heading,
                                   ctx.speed, dt,
                                   int(self.cfg.cruise_pwm * self.task.dock_share))
        return RUNNING, cmd

    def _retry(self, ctx):
        """Astern out of the bay, then from the approach again (never seen: from find)."""
        self._measure(ctx)
        if self._out_done(ctx):
            if self.measured < BAY_FRAMES:
                self.bay = self.back = self.view = self.scan = self.look_at = None
                self.votes = {n: deque(maxlen=FRAME_VOTES) for n in self.votes}
                self.cover = Coverage()
                self._enter(ctx, 'find')
                return RUNNING, None
            self._enter(ctx, 'approach')
            return RUNNING, None
        return RUNNING, (BACK_PWM, 0)

    def _hold(self, ctx):
        if ctx.now - self.entered >= self.task.hold_s:
            self.result['held_s'] = self.task.hold_s
            self._enter(ctx, 'out')
        return RUNNING, None

    def _out(self, ctx):
        self._measure(ctx)
        docked = 'held_s' in self.result or self.memory.get('marina_docked')
        if self._out_done(ctx) and self.leaving and not docked:
            self._enter(ctx, 'find')          # clear: the urgent task takes over
            return RUNNING, None
        if self._out_done(ctx):
            if docked and 'held_s' not in self.result:
                # the hold cut short by an urgent task: how long it lasted
                self.result['held_s'] = round(ctx.now - (self.held_from or ctx.now), 1)
            if not docked:
                return SKIPPED, None
            self._enter(ctx, 'clear')
            return RUNNING, None
        return RUNNING, (BACK_PWM, 0)

    def _clear(self, ctx):
        """On along the bay's line to CLEAR_M off the dock: away from the bays' mouth."""
        goal = self._on_line(ctx, CLEAR_M)
        if ctx.now - self.entered > CLEAR_MAX_S:
            return DONE, None
        state, cmd = self._go(ctx, goal)
        if state == DONE or math.dist(self._centre(ctx), goal) <= 2.0:
            return DONE, None
        return RUNNING, cmd

    def _done(self, ctx):
        return DONE, None

    # ------------------------------------------------------------------ helpers
    def _out_done(self, ctx):
        _, out = self._bay_local(ctx, self._centre(ctx))
        return out > marina_model.FINGER_M + OUT_CLEAR_M or \
            ctx.now - self.entered > OUT_MAX_S

    def _stop_out(self):
        """Return how far out from the indicators' line the hull's centre stops."""
        return self.task.stop_m + self.task.hull_length_m / 2.0

    def _entry(self, ctx=None):
        return self._on_line(ctx, marina_model.FINGER_M + self.task.before_m)

    def _target(self, ctx=None):
        return self._on_line(ctx, self._stop_out())

    def _map_back(self):
        """Return the chosen bay's back as the map has it."""
        return self.view.at((2 - self.bay) * marina_model.PITCH_M, 0.0)

    def _back_now(self, ctx):
        """Return the chosen bay's back: measured from the boat if it has been, else the map's."""
        if self.back is None or ctx is None:
            return self._map_back()
        return self.back

    def _on_line(self, ctx, out_m):
        b, o = self._back_now(ctx), self.view.out
        return (b[0] + out_m * o[0], b[1] + out_m * o[1])

    def _bay_local(self, ctx, xy):
        """Return (off the bay's centre line, out from its back) of a point."""
        b, v = self._back_now(ctx), self.view
        d = (xy[0] - b[0], xy[1] - b[1])
        return (d[0] * v.along[0] + d[1] * v.along[1], d[0] * v.out[0] + d[1] * v.out[1])

    def _measure(self, ctx):
        """
        Take this frame's boxes of the chosen bay into self.back (from the boat's fix).

        Its indicator, or its building's two windows (their middle is the bay's centre
        line); boxes within BAY_MATCH_M of where the bay's back is now thought to be.
        Kept as a place (the boxes are placed from the same fix as the boat, so a slow drift
        is in both). It was kept as an offset from the boat, which moved it with the boat:
        rally_s2 (2026-12-14) backing out for a retry the camera lost the bay and the
        approach's goal ran ahead of Azure, 30 m to the shore.

        Only a green indicator is the chosen bay's (a free bay is green): fleet_s5
        (2026-12-03) the nearest indicator box was the red neighbour's and Azure docked
        there. A green one up to RECHOOSE_M off is taken instead, saying so (the map's
        marina was off along its row); the windows, the same on every building, only while
        no indicator box is near at all.
        """
        if ctx.now - ctx.detections_time > 0.5 or ctx.detections_time == self._frame_at:
            return
        self._frame_at = ctx.detections_time
        now = self._back_now(ctx)
        found = [(n, xy) for n, xy in detections_xy(ctx) if kind_of(n) in MARINA_KINDS]
        boxes = [(kind_of(n), xy) for n, xy in found if math.dist(xy, now) <= BAY_MATCH_M]
        green = [xy for n, xy in found if n in FREE_CLASSES and math.dist(xy, now) <= RECHOOSE_M]
        wins = [xy for k, xy in boxes if k == 'window']
        seen = None
        if green:
            seen = min(green, key=lambda p: math.dist(p, now))
            if math.dist(seen, now) > BAY_MATCH_M and 'rechosen' not in self.result:
                self.result['rechosen'] = True
                self.log(f'marina: bay {self.bay} is {math.dist(seen, now):.1f} m off where '
                         'the map has it: going by the green indicator the camera sees')
        elif any(k in ('indicator', 'just') for k, _ in boxes):
            return                        # a red one where the bay should be: not ours
        else:
            pairs = [((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0) for i, a in enumerate(wins)
                     for b in wins[i + 1:]
                     if WINDOW_PAIR_M[0] <= math.dist(a, b) <= WINDOW_PAIR_M[1]]
            if pairs:
                seen = min(pairs, key=lambda p: math.dist(p, now))
        if seen is None:
            return
        self.measured += 1
        if self.back is None:
            self.back = seen
            self.result['measured'] = True
        else:
            self.back = (self.back[0] + BAY_ALPHA * (seen[0] - self.back[0]),
                         self.back[1] + BAY_ALPHA * (seen[1] - self.back[1]))

    def _centre(self, ctx):
        h = math.radians(ctx.heading)
        k = self.side.drive.centre_ahead_m
        return (ctx.boat_xy[0] + k * math.sin(h), ctx.boat_xy[1] + k * math.cos(h))

    def _bearing_error(self, ctx, xy):
        here = self._centre(ctx)
        b = math.degrees(math.atan2(xy[0] - here[0], xy[1] - here[1]))
        return (b - ctx.heading + 180.0) % 360.0 - 180.0

    def _hint(self, ctx):
        peer = peer_found(ctx, 'marina')          # where the other boat docked: there first
        if peer is not None:
            if self.memory.get('marina_hint') != peer:
                self.log('marina: the other boat found the marina, looking there first')
            self.memory['marina_hint'] = peer
            return peer
        if 'marina_hint' not in self.memory:
            self.memory['marina_hint'] = None
            start = self.memory.get('start_xy') or ctx.boat_xy
            heading = self.memory.get('start_heading', ctx.heading)
            if self.task.hint is not None:
                ahead, left = self.task.hint
                h = math.radians(heading)
                self.memory['marina_hint'] = (
                    start[0] + ahead * math.sin(h) - left * math.cos(h),
                    start[1] + ahead * math.cos(h) + left * math.sin(h))
        return self.memory['marina_hint']

    @staticmethod
    def _marks(ctx):
        """Return where the marina's own marks are: its plain indicators and its windows."""
        return [(lm['east'], lm['north']) for lm in ctx.landmarks
                if lm['confirmed'] and lm['kind'] in ('just', 'window')]

    @staticmethod
    def _own(kind, xy, marks):
        """Return whether a landmark or box of this kind at xy is the marina's (OWN_M)."""
        if kind == 'indicator':
            return any(math.dist(xy, m) <= OWN_M for m in marks)
        return kind in MARINA_KINDS

    def _landmarks(self, ctx):
        """Return the map's landmarks, the marina's placed by the camera now."""
        sx, sy = self.placer.shift
        marks = self._marks(ctx)
        out = []
        for lm in ctx.landmarks:
            if self._own(lm['kind'], (lm['east'], lm['north']), marks):
                if lm['id'] not in self.placer.at:
                    continue
                e, n = self.placer.at[lm['id']]
            else:
                e, n = lm['east'] + sx, lm['north'] + sy
            out.append(dict(lm, east=e, north=n))
        return out

    def _keep_off(self, ctx):
        """Return what the way keeps off: _buoys and the other boats (fleet_s2)."""
        return self._buoys(ctx) + peer_marks(ctx)

    def _buoys(self, ctx):
        """
        Return what to keep off on the way: everything but the marina's own marks.

        Also what the camera sees that no map object explains: fleet_s1 (2026-12-03) Azure
        set off from Task 1's EXIT with the EXIT 1.1 m off in its map and brushed it.
        """
        marks = self._marks(ctx)
        out = [((lm['east'], lm['north']), 'object') for lm in self._landmarks(ctx)
               if lm['confirmed'] and not self._own(lm['kind'], (lm['east'], lm['north']),
                                                    marks)]
        placed = [('', xy) for xy, _ in out]
        out += [(xy, 'object') for kind, xy in seen_objects(ctx, placed, self.seen)
                if not self._own(kind, xy, marks)]
        return out

    def _walls(self, ctx):
        if self.view is None:
            return []
        return [(a, b, WALL_M + marina_model.FINGER_HALF_M) for a, b in self.view.walls()]
