"""
Task 3, Navigate the Marina, Core (RoboBoat 2027, step 10): dock in the free bay.

  find      the marina (usv_core.marina_model, from the map): towards the hint if there is
            one (ahead, left of where the run started, as someone on the shore would say
            it), then where the camera has not looked yet. Until all three indicators are
            seen, which bay is which is a guess, so the boat goes on looking
  approach  to the chosen bay's centre line, before_m out beyond the fingers (side_path,
            the dock's fingers and edge as walls; nothing on the water is passed by colour)
  align     turn on the spot to face into the bay
  dock      slowly in along its centre line, bow first, until the bow is stop_m off the
            deck. The GPS drifts metres and the bay leaves 0.37 m each side, so the bay is
            placed by what the camera sees of the marina now (Placer over the indicators and
            windows); a hull that strays more than off_line_m from the line while going in
            backs out and tries again (at most tries times)
  hold      hold_s still in the bay (decided 2026-12-02: 5 s), the docking reported
  out       astern, straight out, until clear of the fingers; done

The hull's real length is used here (1.18 m, decided 2026-12-02); the 1.7 m kept round
buoys elsewhere would not fit the 2 m bay. ROS-free, unit tested (test/test_marina_task.py).
"""

from dataclasses import dataclass
import math

from usv_core import marina_model
from usv_core.roboboat_drive import BACK_PWM, PathFollower
from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.safe_passage_task import Coverage, Placer, SideDrive

MARINA_KINDS = ('indicator', 'window')
WALL_M = 0.9                  # path to the dock's edges: half the real hull and a margin
ALIGN_DEG = 5.0
ALIGN_MAX_S = 15.0
OUT_CLEAR_M = 1.5             # backed out until the hull's centre is this far past the fingers
OUT_MAX_S = 15.0
LOOK_FIELD_M = 25.0           # the marina is looked for this near the hint
DOCK_LOOKAHEAD_M = 1.2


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
        self.placer = Placer(MARINA_KINDS, consensus=True)
        self.cover = Coverage()
        self.bay = None                       # the number of the bay chosen
        self.look_at = None
        self.tries = 0
        self.side = SideDrive(self.cfg, self._buoys, self.drive_cfg, walls=self._walls)
        self.follower = PathFollower(self.cfg, DOCK_LOOKAHEAD_M)
        self._enter(ctx, 'find')

    def step(self, ctx):
        if ctx.boat_xy is None:
            return RUNNING, None
        self.placer.update(ctx)
        self.view = marina_model.view(self._landmarks(ctx), ctx.boat_xy) or self.view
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
        self.phase, self.entered = phase, ctx.now
        self.log(f'marina: {phase}' + (f' (bay {self.bay})' if self.bay else ''))
        if phase in ('find', 'approach'):
            self.side.goal = None
            self.side.start(ctx)
        if phase == 'dock':
            self.follower.reset()
            self.last_t = ctx.now

    def _find(self, ctx):
        v = self.view
        if v is not None and v.complete:
            best = v.best
            if best is None:
                self.result['no_free_bay'] = True
                self.log('marina: no free bay')
                return SKIPPED, None
            self.bay = best.number
            self.result['bay'] = self.bay
            self._enter(ctx, 'approach')
            return RUNNING, None
        hint = self._hint(ctx)
        if v is not None:                     # part of it: go and look at it from its front
            goal = v.entry(2, self.task.before_m + 2.0)
        elif hint is not None and self.cover.cell(hint) not in self.cover.seen:
            goal = hint
        else:
            if self.look_at is None or self.cover.cell(self.look_at) in self.cover.seen:
                self.look_at = self.cover.next_point(
                    ctx.boat_xy, hint or ctx.boat_xy, [], heading=ctx.heading)
            goal = self.look_at
        if goal is None:
            return RUNNING, None
        self.side.aim(goal)
        state, cmd = self.side.step(ctx)
        if state == DONE:
            if goal is self.look_at or goal == hint:
                self.cover.seen.add(self.cover.cell(goal))
            self.look_at = None
        return RUNNING, cmd if state == RUNNING else None

    def _approach(self, ctx):
        self.side.aim(self._entry())
        state, cmd = self.side.step(ctx)
        if state == RUNNING:
            return RUNNING, cmd
        self._enter(ctx, 'align')
        return RUNNING, None

    def _align(self, ctx):
        err = self._bearing_error(ctx, self._target())
        if abs(err) < ALIGN_DEG or ctx.now - self.entered > ALIGN_MAX_S:
            self._enter(ctx, 'dock')
            return RUNNING, None
        turn = int(math.copysign(self.cfg.spot_turn_pwm * 0.6, err))
        return RUNNING, (self.cfg.base_pwm, turn)

    def _dock(self, ctx):
        v = self.view
        here = self._centre(ctx)
        along, out = v.local(here)
        off = along - (2 - self.bay) * marina_model.PITCH_M     # from the bay's centre line
        if out <= self._stop_out() + 0.05:
            self._enter(ctx, 'hold')
            self.result['off_line_m'] = round(off, 2)
            self.reports.append({'type': 'docking', 'lat': ctx.lat or None,
                                 'lon': ctx.lon or None,
                                 'fields': {'dock': 'marina', 'slip': str(self.bay)}})
            return RUNNING, None
        if abs(off) > self.task.off_line_m and out < marina_model.FINGER_M + 0.5:
            self.tries += 1
            self.result['retries'] = self.tries
            self.log(f'marina: {off:+.2f} m off the line of the bay going in, backing out')
            self._enter(ctx, 'out' if self.tries >= self.task.tries else 'retry')
            return RUNNING, None
        dt = min(0.5, max(0.001, ctx.now - self.last_t))
        self.last_t = ctx.now
        cmd = self.follower.follow([self._entry(), self._target()], here, ctx.heading,
                                   ctx.speed, dt,
                                   int(self.cfg.cruise_pwm * self.task.dock_share))
        return RUNNING, cmd

    def _retry(self, ctx):
        """Astern out of the bay, then from the approach again."""
        if self._out_done(ctx):
            self._enter(ctx, 'approach')
            return RUNNING, None
        return RUNNING, (BACK_PWM, 0)

    def _hold(self, ctx):
        if ctx.now - self.entered >= self.task.hold_s:
            self.result['held_s'] = self.task.hold_s
            self._enter(ctx, 'out')
        return RUNNING, None

    def _out(self, ctx):
        if self._out_done(ctx):
            return (DONE if 'held_s' in self.result else SKIPPED), None
        return RUNNING, (BACK_PWM, 0)

    # ------------------------------------------------------------------ helpers
    def _out_done(self, ctx):
        _, out = self.view.local(self._centre(ctx))
        return out > marina_model.FINGER_M + OUT_CLEAR_M or \
            ctx.now - self.entered > OUT_MAX_S

    def _stop_out(self):
        """Return how far out from the indicators' line the hull's centre stops."""
        return self.task.stop_m + self.task.hull_length_m / 2.0

    def _entry(self):
        return self.view.entry(self.bay, self.task.before_m)

    def _target(self):
        return self.view.at((2 - self.bay) * marina_model.PITCH_M, self._stop_out())

    def _centre(self, ctx):
        h = math.radians(ctx.heading)
        k = self.side.drive.centre_ahead_m
        return (ctx.boat_xy[0] + k * math.sin(h), ctx.boat_xy[1] + k * math.cos(h))

    def _bearing_error(self, ctx, xy):
        here = self._centre(ctx)
        b = math.degrees(math.atan2(xy[0] - here[0], xy[1] - here[1]))
        return (b - ctx.heading + 180.0) % 360.0 - 180.0

    def _hint(self, ctx):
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

    def _landmarks(self, ctx):
        """Return the map's landmarks, the marina's placed by the camera now."""
        sx, sy = self.placer.shift
        out = []
        for lm in ctx.landmarks:
            if lm['kind'] in MARINA_KINDS:
                if lm['id'] not in self.placer.at:
                    continue
                e, n = self.placer.at[lm['id']]
            else:
                e, n = lm['east'] + sx, lm['north'] + sy
            out.append(dict(lm, east=e, north=n))
        return out

    def _buoys(self, ctx):
        """Return what to keep off on the way: everything but the marina's own marks."""
        return [((lm['east'], lm['north']), 'object') for lm in self._landmarks(ctx)
                if lm['confirmed'] and lm['kind'] not in MARINA_KINDS]

    def _walls(self, ctx):
        if self.view is None:
            return []
        return [(a, b, WALL_M + marina_model.FINGER_HALF_M) for a, b in self.view.walls()]
