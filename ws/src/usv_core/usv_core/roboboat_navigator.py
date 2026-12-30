"""
The RoboBoat rule book of the navigator (phase 6 R2).

Same driver as the TEKNOFEST navigator (usv_core.nav_base.NavigatorBase: GCS commands,
manual / auto, emergency latch, relay request, mixer); what differs is the mission:

  inputs   the GPS fix, heading and speed as before; instead of the legacy object memory
           (/usv/buoys) the world map (/usv/map, with its origin) and the latest camera
           frame (/usv/detections), handed in as a Perception
  course   usv_core.roboboat_course.CourseModel on the map every 0.5 s: Task 1 gates and
           the gate frame, channel, Task 3, marina, zones; new finds are logged
  mission  readiness (the two gates of the Proof of Readiness video):
           usv_core.roboboat_run.RoboBoatRun, entry gates, the chosen tasks, return, exit;
           competition (2027): usv_core.mission.MissionManager, given as `mission`; tasks
           asked during the run come in through request()
  set_task the name of a run phase (T1_ENTRY, task2 ..., RETURN, T1_EXIT, FINISHED, or
           WAIT_START to start over) jumps there; as in TEKNOFEST it also releases the
           emergency latch while the relay is on. 'plan:...' is the operator's task list
           (usv_core.task_list), taken in MANUAL only: the run starts over with it at AUTO
  set_gps  not used: RoboBoat tasks are found on the map (decision 2026-11-01)

step() keeps the TEKNOFEST order where it applies: commands first, then the emergency latch
(neutral, nothing else runs), then the mission; any exception neutralises the thrusters and
the loop carries on.
"""

from dataclasses import dataclass, field
import math

from usv_core import task_list
from usv_core.nav_base import NavigatorBase
from usv_core.nav_config import NavConfig
from usv_core.roboboat_course import CourseModel
from usv_core.roboboat_run import RoboBoatRun, RunConfig, RunContext
from usv_core.roboboat_tasks import default_phases
from usv_core.world_map import enu, latlon

COURSE_PERIOD_S = 0.5
# The readiness run's phases that pass a gate set, and the gate they report (2026 GatePass)
GATE_PHASES = {'T1_ENTRY': 'entry', 'T1_EXIT': 'exit'}
PEER_VEL_DT_S = 0.5           # the other boat's velocity from fixes this far apart ...
PEER_VEL_ALPHA = 0.5          # ... smoothed this much
PEER_VEL_GAP_S = 3.0          # a gap longer than this: no velocity until heard again
PEER_MAX_MPS = 5.0            # a jump faster than this is not the boat moving


@dataclass
class Perception:
    landmarks: list = field(default_factory=list)     # /usv/map
    origin: tuple = None                              # /usv/map origin (lat, lon)
    drift: tuple = (0.0, 0.0)                         # /usv/map: the GPS off the map
    detections: list = field(default_factory=list)    # latest /usv/detections frame
    detections_time: float = 0.0


def _real_fix(lat, lon):
    """Whether a boat's position is a fix (not the 0, 0 or NaN of no fix yet)."""
    return lat is not None and lon is not None and math.isfinite(lat) and \
        math.isfinite(lon) and (lat, lon) != (0.0, 0.0)


def course_summary(view):
    """Return what the course model has found, as short labels (for the log)."""
    found = set()
    if view.t1_gates:
        found.add(f'Task 1 gates: {len(view.t1_gates)}')
    if view.channel:
        found.add(f'channel gates: {len(view.channel)}')
    if view.task3_gate is not None:
        found.add(f'Task 3 (indicator {view.task3_indicator or "?"})')
    if view.slips:
        found.add(f'marina slips: {len(view.slips)}')
    if view.best_slip is not None:
        found.add(f'best slip {view.best_slip.dock}{view.best_slip.number}')
    elif view.best_slip_so_far is not None:
        s = view.best_slip_so_far
        found.add(f'best slip so far {s.dock or "?"}{s.number} (marina not complete)')
    found.update(f'zone {name[len("task6_zone_"):]}' for name in view.zones)
    return found


class RoboBoatNavigator(NavigatorBase):

    def __init__(self, cfg=None, run_cfg=None, start_time=0.0, mission_started=True,
                 manual=False, log=None, phases=None, drive_cfg=None, debris_cfg=None,
                 mission=None, first_report=0):
        cfg = cfg or NavConfig()
        super().__init__(cfg, start_time, mission_started, manual, log)
        run_cfg = run_cfg or RunConfig()
        if mission is not None:
            # The 2027 competition: the mission manager (usv_core.mission), same interface
            self.run = mission
            self.run.log = self.log
        else:
            # The readiness run: both gates for the Proof of Readiness video (or, with a
            # task_order and gates_back, the 2026 run it was until 2026-12-23)
            written = default_phases(
                cfg, drive_cfg, run_cfg.hints, debris_cfg,
                ends_there=not run_cfg.task_order and not run_cfg.gates_back)
            self.run = RoboBoatRun(run_cfg, {**written, **(phases or {})}, self.log)
        self.reports = []                   # report dicts for the GCS (step 6d)
        self._report_id = int(first_report)     # the last number used
        self._events_seen = 0
        self.course_model = CourseModel()
        self.course = None                  # latest CourseView
        self.course_found = set()
        self.last_course_time = None
        # 2027 step 11b: the other boats as heard (the node fills it: number -> {name, number,
        # lat, lon, task, heard}) and this boat's number on the link
        self.peers = {}
        self.origin = None            # the map's, as of the last cycle (found())
        self.boat_number = 1
        self.status = {'current_task': self.run.phase, 'angle_error': None,
                       'control_error': None, 'adviced_course': None, 'target_dist': None,
                       'target_lat': None, 'target_lon': None}

    @property
    def task(self):
        return self.run.phase

    def plan_path(self):
        return []

    # ------------------------------------------------------------------ profile hooks
    def _select_task(self, task):
        if task.startswith(task_list.PREFIX):
            self._take_list(task)
            return
        if self.run.jump(task, self.now):
            self.log(f'Run phase set to {task}')
        else:
            self.log(f'set_task {task!r}: no such phase in this run ({self.run.plan})')

    def _take_list(self, text):
        """Take the operator's task list; the log says what of it or why not."""
        if not hasattr(self.run, 'set_list'):
            why = 'the readiness run takes none (mission:=roboboat_2027)'
        elif not self.manual:
            why = 'the boat is in AUTO: MANUAL first'
        else:
            try:
                why = self.run.set_list(task_list.parse(text))
            except ValueError as e:
                why = str(e)
        if why:
            self.log(f'TASK LIST REFUSED ({text}): {why}')
            return
        self.log(f'Task list: {", ".join(self.upcoming())}; it starts at AUTO')

    def request(self, req):
        """Hand a task asked during the run (mission.Request) to the mission manager."""
        if not hasattr(self.run, 'request'):
            self.log(f'Task request {req.task} ignored: the readiness run takes no requests')
            return False
        return self.run.request(req, self.now)

    def upcoming(self):
        """Return the tasks still to come (the mission manager's), [] for the readiness run."""
        return self.run.upcoming() if hasattr(self.run, 'upcoming') else []

    def shown(self):
        """Return the phase for the GCS (WAIT_PEER while the other boat goes first)."""
        return self.run.shown() if hasattr(self.run, 'shown') else self.run.phase

    def found(self):
        """
        Return {task: (lat, lon)} of where the run found a task and began it (memory found).

        For the other boat (decided 2026-12-14): it looks there first. Map places, turned to
        lat, lon with the map's origin.
        """
        found = getattr(self.run, 'memory', {}).get('found') or {}
        if self.origin is None:
            return {}
        return {t: latlon(xy[0], xy[1], *self.origin) for t, xy in found.items()}

    def finished(self):
        """Return the tasks the run has finished with (mission manager), [] for readiness."""
        return self.run.finished() if hasattr(self.run, 'finished') else []

    def set_waypoint(self, index, lat, lon):
        self.log(f'GPS point {index} ignored: RoboBoat tasks are found on the map')

    def _fresh_guidance(self):
        self.run.restart_phase()

    # ------------------------------------------------------------------ loop
    def step(self, now, gps, speed, heading, perception):
        """One control cycle. gps = (lat, lon), 0 = no fix; perception: a Perception."""
        try:
            self._step(now, gps, speed, heading, perception)
        except Exception as e:
            self.log(f'Iteration failed: {e}')
            self.mixer.neutral()
        self.status['current_task'] = self.shown()
        self.status.update(self._status_common())
        return self.mixer.last

    def _step(self, now, gps, speed, heading, perception):
        self.now = now
        self.last_loop_time = now
        if speed is not None:
            self.speed_mps = float(speed)
        self.commands.drain(self._dispatch)
        if self.emergency.active:
            self.mixer.neutral()
            return
        perception = perception or Perception()
        boat_xy = None
        self.origin = perception.origin
        if perception.origin is not None and gps[0]:
            boat_xy = enu(gps[0], gps[1], *perception.origin)
        if self.last_course_time is None or now - self.last_course_time >= COURSE_PERIOD_S:
            self.last_course_time = now
            self._update_course(perception.landmarks,
                                self.run.memory.get('start_xy') or boat_xy,
                                self.run.memory.get('t1_heading'))
        ctx = RunContext(now=now, lat=gps[0], lon=gps[1], heading=heading,
                         speed=self.speed_mps, landmarks=perception.landmarks,
                         detections=perception.detections,
                         detections_time=perception.detections_time,
                         boat_xy=boat_xy, map_origin=perception.origin,
                         map_drift=perception.drift,
                         course=self.course, peers=self._peers(now, perception.origin),
                         boat_number=self.boat_number)
        command = self.run.step(ctx, self.mission_active)
        self._collect_reports(gps)
        if command is None:
            self.mixer.mix(1500, 0)
        else:
            self.mixer.mix(*command)

    def hear_peer(self, entry):
        """
        Keep what another boat says of itself, with its velocity from its last fixes.

        entry: name, number, lat, lon, task, heard, found; `vel` is east / north m/s.
        badge_s3 (2026-12-15): the two boats crossed at 1.4 m, each planning round where the
        other was, not where it was going.
        """
        last = self.peers.get(entry['number'])
        # Since when it has been on the task it says (stagger_s: the other boat starts the same
        # task that long after it, 2026-12-17)
        same = last is not None and last.get('task') == entry.get('task')
        entry = dict(entry, task_since=last['task_since'] if same and 'task_since' in last
                     else entry['heard'])
        if not _real_fix(entry['lat'], entry['lon']):
            # No fix yet (0, 0; badge_s5 2026-12-16: a jump from there read as millions of
            # m/s, and Azure gave way to Marine standing by it for 14 s): what was known stays
            if last is not None:
                self.peers[entry['number']] = dict(last, **{k: v for k, v in entry.items()
                                                            if k not in ('lat', 'lon')})
            else:
                self.peers[entry['number']] = dict(entry, vel=(0.0, 0.0), ref=None)
            return
        vel, ref = (0.0, 0.0), (entry['heard'], entry['lat'], entry['lon'])
        if last is not None:
            vel, ref = last.get('vel', vel), last.get('ref') or ref
            dt = entry['heard'] - ref[0]
            jump = enu(entry['lat'], entry['lon'], ref[1], ref[2])
            if dt > PEER_VEL_GAP_S or math.hypot(*jump) > PEER_MAX_MPS * max(dt, PEER_VEL_DT_S):
                # Not heard for a while, or a jump no boat makes: start again from here
                vel, ref = (0.0, 0.0), (entry['heard'], entry['lat'], entry['lon'])
            elif dt >= PEER_VEL_DT_S:         # over a while: one fix's noise is not a speed
                de, dn = enu(entry['lat'], entry['lon'], ref[1], ref[2])
                vel = (vel[0] + PEER_VEL_ALPHA * (de / dt - vel[0]),
                       vel[1] + PEER_VEL_ALPHA * (dn / dt - vel[1]))
                ref = (entry['heard'], entry['lat'], entry['lon'])
        self.peers[entry['number']] = dict(entry, vel=vel, ref=ref)

    def _peers(self, now, origin):
        """Return the other boats for the run: name, number, task, place in the map, age."""
        return [{'name': p['name'], 'number': p['number'], 'age_s': now - p['heard'],
                 'task': p.get('task', ''), 'vel': p.get('vel', (0.0, 0.0)),
                 'task_s': now - p.get('task_since', p['heard']),
                 'xy': enu(p['lat'], p['lon'], *origin)
                 if origin is not None and _real_fix(p['lat'], p['lon']) else None,
                 'found': {t: enu(lat, lon, *origin) for t, (lat, lon)
                           in (p.get('found') or {}).items()} if origin is not None else {}}
                for p in self.peers.values()]

    def _collect_reports(self, gps):
        """Turn what the run did this cycle into reports for the GCS (and RoboCommand)."""
        lat, lon = (gps[0], gps[1]) if gps[0] else (None, None)
        new = []
        if hasattr(self.run, 'reports'):              # the 2027 mission manager
            new += [(task, r) for task, r in self.run.reports]
            self.run.reports = []
        else:                                         # the readiness run: its gates
            for now, kind, details in self.run.events[self._events_seen:]:
                phase = details.get('phase')
                if kind == 'phase_done' and phase in GATE_PHASES:
                    new.append((phase, {'type': 'gate', 'lat': lat, 'lon': lon,
                                        'fields': {'gate': GATE_PHASES[phase]}}))
            self._events_seen = len(self.run.events)
        for task, report in new:
            self._report_id += 1
            self.reports.append(dict(report, id=self._report_id, task=task))

    def take_reports(self):
        """Return the reports made since the last call (the ROS node publishes them)."""
        out, self.reports = self.reports, []
        return out

    def _update_course(self, landmarks, start, frame_heading=None):
        self.course = self.course_model.view(landmarks, start, frame_heading)
        found = course_summary(self.course)
        new = sorted(found - self.course_found)
        if new:
            self.log('Course map: ' + ', '.join(new))
        self.course_found = found
