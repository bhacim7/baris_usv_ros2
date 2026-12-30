"""
The mission manager: what the boat does next, in the RoboBoat 2027 competition (step 6a).

The 2027 run is no longer a fixed line (2026: entry gates, tasks, exit gates; that run is
kept, frozen, for the Proof of Readiness video: usv_core.roboboat_run). Tasks come from a
plan, and from outside during the run (RoboCommand through the GCS, usv_interfaces/
TaskRequest), some of them urgent (2027 Task 4 delivery, Task 5 rally):

    WAIT_START -> plan tasks, requests in between ... -> HOME

  start_after  (two boats, step 11b) the boat stays in WAIT_START until it is released:
              the navigator does so when the other boat says it has finished the task
              named ('azure:task1'); status shows WAIT_PEER. Meanwhile it keeps station
              where it was (the hold task, if there is one: on the water it would drift;
              fleet_s1 waited 346 s). With start_stagger_s (else stagger_s) it is released
              once the other boat has been on that task so long (heard(); 40 s decided
              2026-12-20, Baris: they can start earlier). A GCS set_task still starts a task
              by hand; set_task WAIT_START waits again
  exclusive   (two boats, fleet_s2: both went into the marina at once and got stuck
              together) tasks one boat at a time: on starting one the boat first claims it
              (status WAIT:<task>, CLAIM_S, so the other boat hears it) and keeps station
              while another boat heard in the last PEER_STALE_S is doing that task, or
              claims it too and has the lower number. A boat not heard does not stop it (a
              boat alone starts at once); the task's timeout does not run while waiting;
              set_task (jump) does not wait: the operator decided. stagger_s > 0
              (decided 2026-12-17, Baris): not until the other boat has finished, only
              until it has been on the task stagger_s; then both, kept apart by the
              avoidance (5 m, give way, the marina's and Task 2's waits near the other)
  too close   (fleet_s3: leaving a rally both at once, Marine drove into Azure turning on
              the spot and pushed it 40 s) whatever the task: another boat heard lately
              within CLOSE_M and ahead (AHEAD_DEG either side of the bow): no thrust forward,
              turning still allowed; within BACK_OFF_M astern; held so for STUCK_S, the
              higher number backs off so the two cannot wait on each other for ever
  same task   a request for a task already put aside takes its place (it starts from the
              beginning either way): fleet_s3 asked marina / task1 again while waiting and
              the stack held task1 and marina twice

  plan        the tasks of the mission, in order (course file: mission roboboat_2027), or the
              operator's list from the GCS (set_list, usv_core.task_list): it takes the plan's
              place and the run starts over with it at the next AUTO; its 'to_<task>' steps go
              to a point near the task first
  request     a task asked during the run; urgent: the current task is put aside (pushed
              on a stack) and the new one starts now; not urgent: it runs when the current
              task ends, before the rest of the plan. A task that has safe_to_leave() and
              says False (the marina, in a bay) is told leave() and the urgent one waits
              until it is clear (decided 2026-12-02: out of the bay first)
  resume      a task put aside starts again from its beginning (start() once more) with
              the run's shared memory, so it can skip what it had already done (decided
              with Baris, 2026-11-11: resuming mid-step would be written, and go wrong,
              task by task)
  refused     a request for a task this boat does not know, or cannot do (its profile:
              usv_core.boat, e.g. water on Azure), is written to the events, not run
  timeouts    a task running longer than its timeout is SKIPPED; after run_timeout_s
              everything left is dropped and the boat goes HOME
  HOME        when nothing is left (or time is up): the home task (back to where the run
              started and hold there, decided 2026-11-11; the drive comes with step 6c)
  MANUAL      the run pauses (neutral), as before; AUTO carries on

A task is an object with start(ctx) and step(ctx) -> (state, command), as the 2026 phases
(usv_core.roboboat_run: RUNNING / DONE / SKIPPED, command (forward, yaw) or None); it may
have `needs` (a capability, usv_core.boat.CAPABILITIES) and summary(ctx). Tasks are made by
factories, factory(params) -> task, so a request's parameters (a rally point, a shape)
reach its task. Every change goes to `events` (time, kind, details): the RoboCommand
reports are built from them (step 6d). ROS-free, unit tested (test/test_mission.py).
"""

from collections import deque
from dataclasses import dataclass, field, replace
import math

from usv_core.roboboat_run import DONE, RUNNING, SKIPPED
from usv_core.task_list import steps, TO

WAIT_START, HOME, WAIT_PEER = 'WAIT_START', 'HOME', 'WAIT_PEER'
CLAIM = 'WAIT:'               # status prefix while claiming / waiting for an exclusive task
CLAIM_S = 1.5                 # claimed this long before starting (telemetry every 0.3 s)
PEER_STALE_S = 5.0            # a boat not heard for longer does not keep a task
CLOSE_M = 4.0                 # another boat this near (antenna to antenna) and ahead ...
AHEAD_DEG = 60.0              # ... this far either side of the bow: no thrust forward
BACK_OFF_M = 2.5              # nearer still: astern
STUCK_S = 8.0                 # held up this long: the higher number backs off
ASTERN_PWM = 1400
PEER_FRESH_S = 3.0            # heard this lately: where it is now
# Crossing (badge_s3, 2026-12-15: 1.4 m, Azure sprinting out of Task 2 across Marine's way to
# the marina): if the boats would come within GIVE_WAY_M in the next GIVE_WAY_S, the one that
# has the other on its starboard side (0 .. STARBOARD_DEG off the bow) holds back, the other
# goes on (COLREG rule 15)
GIVE_WAY_M = 4.0
GIVE_WAY_S = 6.0
GIVE_WAY_RANGE_M = 15.0
STARBOARD_DEG = 112.5
# The other boat slower than this is not crossing (badge_s5: it stood, its fixes' noise up to
# 0.5 m/s; stop-and-go)
GIVE_WAY_MOVING_MPS = 0.7


@dataclass(frozen=True)
class MissionConfig:
    plan: tuple = ()
    task_timeout_s: float = 360.0
    timeouts: dict = field(default_factory=dict)      # task name -> its own timeout (s)
    run_timeout_s: float = 1200.0                     # then HOME; 0 = never
    start_after: str = ''                             # 'boat:task' to wait for; '' = none
    exclusive: tuple = ()                             # tasks one boat at a time ...
    stagger_s: float = 0.0                            # ... or this long after it; 0 = after
    start_stagger_s: float = 0.0                      # start_after's; 0 = stagger_s
    items: tuple = ()                                 # the operator's list, in the plan's place


@dataclass
class Request:
    task: str
    urgent: bool = False
    params: dict = field(default_factory=dict)
    source: str = ''                  # 'robocommand', 'gcs', 'plan'
    request_id: int = 0


class Pending:
    """A task whose behaviour is not written yet: skipped at once (says so in the log)."""

    summary_text = 'not written yet'

    def __init__(self, params=None):
        self.params = params or {}

    def start(self, ctx):
        pass

    def step(self, ctx):
        return SKIPPED, None

    def summary(self, ctx):
        return self.summary_text


class Idle:
    """Neutral thrusters for ever: the home task until the real one (step 6c)."""

    def __init__(self, params=None):
        pass

    def start(self, ctx):
        pass

    def step(self, ctx):
        return RUNNING, None


class MissionManager:

    def __init__(self, cfg, factories, capabilities=(), home=Idle, log=None):
        self.cfg = cfg
        self.factories = dict(factories)  # task name -> factory(params) -> task
        self.capabilities = set(capabilities)
        self.home_factory = home
        self.log = log or (lambda msg: None)
        plan = steps(cfg.items) if cfg.items else [(t, {}) for t in cfg.plan]
        unknown = [t for t, _ in plan if t not in self.factories]
        if unknown:
            raise ValueError(f'plan tasks without a factory: {unknown}')
        self.plan = deque(Request(t, params=p, source='plan') for t, p in plan)
        self.queue = deque()              # requests waiting, before the rest of the plan
        self.stack = []                   # (request, task) put aside by urgent requests
        self.phase = WAIT_START
        self.current = None               # (request, task)
        self.phase_started = None
        self.run_started = None
        self.memory = {}
        self.events = []
        self.reports = []                 # (task, report dict) since the navigator last took
        self._start_pending = False
        self.deferred = None              # an urgent request waiting for the task to get clear
        self.giving_way = None            # the boat this one holds back for (crossing)
        self.fresh = set()                # requests begun from scratch (not again on resume)
        self.merged_badge = None          # (badge, task): the task on counts for that badge
        self.ended = []                   # tasks this run has finished with (done or skipped)
        self.waiting = cfg.start_after    # the other boat's task to wait for; '' = go
        self._waiting_task = None         # keeps station meanwhile
        self.gate = None                  # an exclusive task not started yet: {since, by}
        self.blocked = None               # (by whom, since when) while another boat is ahead

    # ------------------------------------------------------------------ outside
    def request(self, req, now=None):
        """Take a task asked during the run; returns False (and logs why) if refused."""
        why = self._refusal(req.task)
        if why:
            self._event(now, 'request_refused', task=req.task, source=req.source,
                        request_id=req.request_id, reason=why)
            self.log(f'Request {req.task} from {req.source or "?"} refused: {why}')
            return False
        self._event(now, 'request', task=req.task, urgent=req.urgent, source=req.source,
                    request_id=req.request_id, params=dict(req.params))
        if req.source == 'robocommand' and self.waiting:
            # The judges ask this boat for work: it does not wait for the other boat any more
            # (a Mission Badge at the start: each boat its own task at once)
            self.log(f'The judges asked for {req.task}: not waiting for {self.waiting}')
            self.release(now)
        badge = req.params.get('badge')
        if (not req.urgent or badge) and self.current is not None and self.phase == req.task:
            # Being done now (a badge task the boat is already on): it counts, not again
            self.plan = deque(r for r in self.plan if r.task != req.task)
            if badge:
                self.merged_badge = (badge, req.task)
            self._event(now, 'request_merged', task=req.task)
            return True
        if self.phase == WAIT_START:
            # Not started yet: urgent or not, it is the first thing to do
            self._drop(req.task, now)
            if req.urgent:
                self._queue_urgent(req)
            else:
                self.queue.append(req)
            return True
        if req.urgent and badge and self._badge_on(badge):
            # The badge's next task for this boat: after the one begun for it, before what
            # was put aside (its tasks come one after the other, in the order sent)
            self._drop(req.task, now)
            self._queue_urgent(req)
            self._event(now, 'request_queued', task=req.task, badge=badge)
            return True
        if req.urgent:
            task = self.current[1] if self.current is not None else None
            if task is not None and self.phase != HOME and \
                    not getattr(task, 'safe_to_leave', lambda: True)():
                # In a spot it cannot simply be dropped in (the marina: in a bay): it gets out
                # first, the urgent one starts once it is (step)
                self.deferred = req
                task.leave()
                self._event(now, 'request_deferred', task=req.task, behind=self.phase)
                self.log(f'{req.task} waits until {self.phase} is clear to leave')
                return True
            self._interrupt(req, now)
        else:
            self._drop(req.task, now)
            self.queue.append(req)
            if self.phase == HOME:        # nothing was left: do it now
                self._advance(now)
        return True

    def _badge_on(self, badge):
        """Whether a task of this badge is being done now or waits to start (deferred)."""
        if self.merged_badge == (badge, self.phase):
            return True                   # the task it is on counts for the badge
        reqs = [self.current[0] if self.current is not None else None, self.deferred]
        reqs += list(self.queue)
        return any(r is not None and r.urgent and r.params.get('badge') == badge for r in reqs)

    def _queue_urgent(self, req):
        """Queue an urgent request after the urgent ones already waiting (order kept)."""
        i = 0
        while i < len(self.queue) and self.queue[i].urgent:
            i += 1
        self.queue.insert(i, req)

    def _interrupt(self, req, now, ctx=None):
        """Put the current task aside (not HOME) and begin the urgent request."""
        self._drop(req.task, now)
        if self.current is not None and self.phase not in (HOME, req.task, TO + req.task):
            self.stack.append(self.current)
            self._event(now, 'task_suspended', task=self.phase)
            self.log(f'{self.phase} put aside for urgent {req.task}')
        self._begin(req, now, ctx)

    def _drop(self, task, now):
        """
        Take a task out of the stack, the queue and the plan: it is asked again (same task).

        Out of the plan too (2026-12-15): a badge's task done on request is not done again
        when the plan comes to it.
        """
        before = len(self.stack) + len(self.queue) + len(self.plan)
        same = (task, TO + task)          # nor is its point gone to for nothing
        self.stack = [(r, t) for r, t in self.stack if r.task not in same]
        self.queue = deque(r for r in self.queue if r.task not in same)
        self.plan = deque(r for r in self.plan if r.task not in same)
        if len(self.stack) + len(self.queue) + len(self.plan) < before:
            self._event(now, 'request_merged', task=task)

    def _refusal(self, name):
        if name not in self.factories:
            return 'unknown task'
        needs = getattr(self.factories[name], 'needs', None)
        if needs and needs not in self.capabilities:
            return f'this boat cannot do {needs}'
        return ''

    def jump(self, name, now=None):
        """Start task `name` now, dropping the current one (set_task from the GCS, tests)."""
        if name == WAIT_START:
            self.__init__(self.cfg, self.factories, self.capabilities, self.home_factory,
                          self.log)
            return True
        if name == HOME:
            self._go_home(now, 'jump')
            return True
        if name not in self.factories:
            return False
        self._event(now, 'jump', task=name)
        self._begin(Request(name, source='jump'), now)
        return True

    def set_list(self, items):
        """
        Take the operator's list (task_list.Item) instead of the plan; the run starts over.

        Returns '' or why not (nothing changes then). Waiting for the other boat's task
        (start_after) stays only if this boat does that task too.
        """
        for name, _ in steps(items):
            why = self._refusal(name)
            if why:
                return f'{name}: {why}'
        after = self.cfg.start_after
        if after.partition(':')[2] not in [item.task for item in items if item.do]:
            after = ''
        self.__init__(replace(self.cfg, items=tuple(items), start_after=after), self.factories,
                      self.capabilities, self.home_factory, self.log)
        return ''

    def restart_task(self):
        """Start the current task over at the next step (after an emergency stop)."""
        if self.current is not None:
            self._start_pending = True

    restart_phase = restart_task      # the name RoboBoatNavigator calls (RoboBoatRun's)

    def upcoming(self):
        """Return the tasks still to come, in the order they will run."""
        return ([r.task for r, _ in reversed(self.stack)] + [r.task for r in self.queue]
                + [r.task for r in self.plan])

    def heard(self, name, task_now, task_s, done, now=None):
        """
        Release the start_after wait on what the other boat says of itself.

        It has finished the task, or (stagger_s) has been on it that long (decided
        2026-12-17, Baris: Marine 60 s after Azure, not once Azure has finished).
        """
        if not self.waiting:
            return
        boat, task = self.waiting.split(':')
        stagger = self.cfg.start_stagger_s or self.cfg.stagger_s
        if name == boat and (task in done or (stagger > 0.0 and task_now == task
                                              and task_s >= stagger)):
            self.release(now)

    def release(self, now=None):
        """Start at the next active step: the other boat has finished what we waited for."""
        if self.waiting:
            self._event(now, 'released', after=self.waiting)
            self.log(f'{self.waiting} finished: starting')
            self.waiting = ''

    def shown(self):
        """Return the phase as the GCS shows it: WAIT_PEER while waiting for the other boat."""
        if self.phase == WAIT_START and self.waiting:
            return WAIT_PEER
        return CLAIM + self.phase if self.gate is not None else self.phase

    def finished(self):
        """
        Return the tasks this run has finished with, in order (done or skipped).

        The other boat hears them (step 12, telemetry kd) and may start once a task is in
        it: skipped counts too, the boat has left that task's area either way.
        """
        return list(self.ended)

    def status(self):
        """Return what the GCS shows: the task now, put aside, waiting, left in the plan."""
        return {'task': self.phase, 'suspended': [r.task for r, _ in self.stack],
                'queue': [r.task for r in self.queue], 'plan': [r.task for r in self.plan]}

    # ------------------------------------------------------------------ cycle
    def step(self, ctx, active):
        """One control cycle; returns (forward_pwm, yaw_pwm) or None (= neutral)."""
        ctx.memory = self.memory
        if not active:
            return None
        return self._mind_peers(ctx, self._step(ctx))

    def _mind_peers(self, ctx, command):
        """Hold back the forward thrust while another boat is close ahead (too close)."""
        if command is None or ctx.boat_xy is None:
            return command
        ahead = None
        for p in getattr(ctx, 'peers', None) or ():
            xy = p.get('xy')
            if xy is None or p.get('age_s', math.inf) > PEER_FRESH_S:
                continue
            d = math.dist(xy, ctx.boat_xy)
            bearing = math.degrees(math.atan2(xy[0] - ctx.boat_xy[0], xy[1] - ctx.boat_xy[1]))
            off = (bearing - ctx.heading + 180.0) % 360.0 - 180.0
            if d < CLOSE_M and abs(off) < AHEAD_DEG and (ahead is None or d < ahead[1]):
                ahead = (p, d)
        if ahead is None:
            self.blocked = None
            return self._give_way(ctx, command)
        peer, d = ahead
        name = peer.get('name', '?')
        if self.blocked is None or self.blocked[0] != name:
            self.blocked = (name, ctx.now)
            self._event(ctx.now, 'peer_ahead', task=self.phase, peer=name, distance=round(d, 1))
            self.log(f'{self.phase}: {name} {d:.1f} m ahead, holding back')
        astern = d < BACK_OFF_M or (ctx.now - self.blocked[1] > STUCK_S and
                                    getattr(ctx, 'boat_number', 1) > peer.get('number', 0))
        if astern:
            return (min(ASTERN_PWM, command[0]), command[1])
        return (min(1500, command[0]), command[1])     # turning (or astern) still allowed

    def _give_way(self, ctx, command):
        """Hold back the forward thrust while a crossing boat on the starboard side passes."""
        h = math.radians(ctx.heading)
        mine = ((ctx.speed or 0.0) * math.sin(h), (ctx.speed or 0.0) * math.cos(h))
        for p in getattr(ctx, 'peers', None) or ():
            xy = p.get('xy')
            if xy is None or p.get('age_s', math.inf) > PEER_FRESH_S:
                continue
            r = (xy[0] - ctx.boat_xy[0], xy[1] - ctx.boat_xy[1])
            if math.hypot(*r) > GIVE_WAY_RANGE_M:
                continue
            ve, vn = p.get('vel') or (0.0, 0.0)
            if math.hypot(ve, vn) < GIVE_WAY_MOVING_MPS:
                continue
            w = (ve - mine[0], vn - mine[1])
            w2 = w[0] * w[0] + w[1] * w[1]
            t = 0.0 if w2 < 1e-6 else max(0.0, min(GIVE_WAY_S, -(r[0] * w[0] + r[1] * w[1]) / w2))
            cpa = math.hypot(r[0] + w[0] * t, r[1] + w[1] * t)
            off = (math.degrees(math.atan2(r[0], r[1])) - ctx.heading + 180.0) % 360.0 - 180.0
            if cpa < GIVE_WAY_M and t > 0.0 and 0.0 < off <= STARBOARD_DEG:
                name = p.get('name', '?')
                if self.giving_way != name:
                    self.giving_way = name
                    self._event(ctx.now, 'give_way', task=self.phase, peer=name,
                                cpa=round(cpa, 1), in_s=round(t, 1))
                    self.log(f'{self.phase}: {name} crossing from starboard, giving way')
                return (min(1500, command[0]), command[1])
        self.giving_way = None
        return command

    def _step(self, ctx):
        now = ctx.now
        if self.phase == WAIT_START and self.waiting:
            return self._wait(ctx)        # the other boat goes first (run time not running)
        if self.phase == WAIT_START:
            self.run_started = now
            self.memory['start_xy'] = ctx.boat_xy
            self.memory['start_heading'] = ctx.heading      # hints are given from here
            self._event(now, 'run_started', start_xy=ctx.boat_xy)
            self._advance(now, ctx)
        if self.memory.get('start_xy') is None and ctx.boat_xy is not None:
            self.memory['start_xy'] = ctx.boat_xy
        if self.gate is not None and not self._gate_open(ctx):
            self.phase_started = now      # the task's timeout runs from its real start
            if (self.cfg.run_timeout_s > 0 and now - self.run_started > self.cfg.run_timeout_s):
                self._event(now, 'run_timeout', task=self.phase)
                self.log(f'Run time is up ({self.cfg.run_timeout_s:.0f} s): going home')
                self._go_home(now, 'run_timeout', ctx)
                return None
            return self._wait(ctx)
        if self._start_pending:
            self._start_pending = False
            self.phase_started = now
            self.current[1].start(ctx)
        if (self.cfg.run_timeout_s > 0 and now - self.run_started > self.cfg.run_timeout_s
                and self.phase != HOME):
            self._event(now, 'run_timeout', task=self.phase)
            self.log(f'Run time is up ({self.cfg.run_timeout_s:.0f} s): going home')
            self._go_home(now, 'run_timeout', ctx)
        if self.deferred is not None and \
                getattr(self.current[1], 'safe_to_leave', lambda: True)():
            req, self.deferred = self.deferred, None
            self._interrupt(req, now, ctx)
        req, task = self.current
        state, command = task.step(ctx)
        for report in getattr(task, 'take_reports', lambda: [])():
            self.reports.append((self.phase, report))
        if state == RUNNING and self.phase != HOME:
            limit = self.cfg.timeouts.get(self.phase, self.cfg.task_timeout_s)
            if now - self.phase_started > limit:
                state = SKIPPED
                self._event(now, 'task_timeout', task=self.phase)
        if state == RUNNING:
            return command
        self._event(now, 'task_done' if state == DONE else 'task_skipped', task=self.phase,
                    request_id=req.request_id, source=req.source)
        if self.phase not in self.ended and not self.phase.startswith(TO):
            self.ended.append(self.phase)     # the other boat waits for tasks, not for points
        summary = getattr(task, 'summary', None)
        self.log(f'{self.phase}: {state.lower()}' + (f' ({summary(ctx)})' if summary else ''))
        self._advance(now, ctx)
        return None

    def _gate_open(self, ctx):
        """Return whether the exclusive task may start now (see exclusive above)."""
        now, task = ctx.now, self.phase
        fresh = [p for p in getattr(ctx, 'peers', None) or ()
                 if p.get('age_s', float('inf')) <= PEER_STALE_S]
        if self.gate['since'] is None:
            self.gate['since'] = now
        if fresh and now - self.gate['since'] < CLAIM_S:
            return False                  # claiming: the other boat hears it first
        mine = getattr(ctx, 'boat_number', 1)
        stagger = self.cfg.stagger_s
        if self.cfg.start_stagger_s > 0.0 and task not in self.ended and \
                self.cfg.start_after.partition(':')[2] == task:
            stagger = self.cfg.start_stagger_s    # the first task, released after that long
        by = next((p for p in fresh
                   if (p.get('task') == task and
                       (stagger <= 0.0 or p.get('task_s', 0.0) < stagger)) or
                   (p.get('task') == CLAIM + task and p.get('number', 0) < mine)), None)
        if by is not None:
            if self.gate['by'] != by.get('name'):
                self.gate['by'] = by.get('name', '?')
                self._event(now, 'task_waiting', task=task, behind=self.gate['by'])
                self.log(f'{task}: {self.gate["by"]} is on it, keeping station until it '
                         + (f'has been on it {stagger:.0f} s' if stagger > 0.0
                            else 'has finished'))
            return False
        if self.gate['by'] is not None:
            self._event(now, 'task_clear', task=task, waited_s=round(now - self.gate['since'], 1))
            self.log(f'{task}: clear after {now - self.gate["since"]:.0f} s, starting')
        self.gate = None
        self._waiting_task = None
        return True

    def _wait(self, ctx):
        """Keep station while the other boat goes first (neutral without a hold task)."""
        if 'hold' not in self.factories:
            return None
        if self._waiting_task is None:
            self._waiting_task = self.factories['hold']({})
            self._waiting_task.start(ctx)
        return self._waiting_task.step(ctx)[1]

    def _advance(self, now, ctx=None):
        """Start what comes next: a task put aside, a request, the plan, else HOME."""
        if self.queue and self.queue[0].urgent:
            # An urgent one queued behind another (a badge's second task): before what was
            # put aside
            self._begin(self.queue.popleft(), now, ctx)
        elif self.stack:
            req, task = self.stack.pop()
            self._event(now, 'task_resumed', task=req.task)
            self.log(f'Resuming {req.task}')
            self._enter(req, task, now, ctx)
        elif self.queue:
            self._begin(self.queue.popleft(), now, ctx)
        elif self.plan:
            self._begin(self.plan.popleft(), now, ctx)
        else:
            self._go_home(now, 'done', ctx)

    def _begin(self, req, now, ctx=None):
        self._enter(req, self.factories[req.task](dict(req.params)), now, ctx)

    def _go_home(self, now, why, ctx=None):
        self.plan.clear()
        self.queue.clear()
        self.stack.clear()
        self._event(now, 'going_home', reason=why)
        self._enter(Request(HOME, source=why), self.home_factory({}), now, ctx)

    def _enter(self, req, task, now, ctx=None):
        self.current = (req, task)
        self.phase = req.task
        self.phase_started = now
        self.gate = None
        self._start_pending = False
        if self.run_started is None:
            self.run_started = now
        self._event(now, 'task_started', task=req.task, source=req.source,
                    request_id=req.request_id)
        self.log(f'Task {req.task}' + (f' ({req.source})' if req.source not in ('', 'plan')
                                       else ''))
        if req.source == 'robocommand' and req.task in self.ended and \
                id(req) not in self.fresh:
            # The judges ask again for a task this run did (a badge): all of it, from the
            # start; what a task put aside skips (its memory) is forgotten. badge_s4
            # (2026-12-16): Azure's Task 1 for the badge was the EXIT's lap alone
            self.fresh.add(id(req))
            forget = getattr(task, 'forget', None)
            if forget is not None:
                forget(self.memory)
            self._event(now, 'task_from_scratch', task=req.task)
        if req.task in self.cfg.exclusive and req.source != 'jump':
            self.gate = {'since': None, 'by': None}
            self._waiting_task = None     # keep station where it is now
            self._start_pending = True    # start() once the gate is open (step)
        elif ctx is not None:
            task.start(ctx)
        else:
            self._start_pending = True    # start() once the next cycle brings a context

    def _event(self, now, kind, **details):
        self.events.append((now, kind, details))


def needs(capability, factory):
    """Return the factory marked as needing a capability (usv_core.boat.CAPABILITIES)."""
    def make(params):
        return factory(params)
    make.needs = capability
    return make


def competition_factories(written=None):
    """
    Return the RoboBoat 2027 task factories: the behaviours written so far, else Pending.

    task1 Safe Passage, marina (Task 3), task5 Dynamic Response, task2 Emergency Response
    Sprint, task4 Delivery Run (needs the water cannon); rally (Task 5 Core: go to a point
    and hold) and hold (usv_core.mission_tasks.factories gives them). written: {name:
    factory} replacing a Pending.
    """
    out = {'task1': Pending, 'marina': Pending, 'task5': Pending, 'task2': Pending,
           'task4': needs('water', Pending), 'rally': Pending, 'hold': Pending}
    out.update(written or {})
    return out
