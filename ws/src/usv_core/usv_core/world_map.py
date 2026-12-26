"""
The world map: every object perception has seen since power-on, one landmark per object.

Unlike the legacy object memory (usv_core.teknofest_object_memory), which forgets a buoy a
few seconds after it leaves the view (a list of obstacles around the boat), the world map
forgets nothing: RoboBoat tasks are found from it (no waypoints are set from the GCS), and Task 2
reports the position of every debris buoy from it. Mapping starts at power-on, also while
the boat is driven by hand.

How a sighting (one measured box, usv_core.detection.measure_boxes) is used:
  * only sightings with a position (valid depth, heading, fix) within max_range_m count
  * it joins the nearest landmark of the same kind within merge_radius_m, or starts one;
    the two indicator classes are one kind, 'indicator', with a colour voted over the
    last color_window sightings (the colour may change between runs, the object does not)
  * the four light beacon classes are one kind, 'beacon', and the four window classes one
    kind, 'window' (RoboBoat 2027): the light may change during the run and flash (1 s on,
    1 s off). One frame does not change the colour; a real change shows within
    beacon_window_s.
      window  read from the last beacon_window_s seconds before it was last seen: the most
              common lit colour, 'off' if it was hardly ever lit in that time (LIT_SHARE). (Its
              two-colour sequence needs the sightings in time order: Landmark.lights.)
      beacon  read from the last beacon_window_s it was WATCHED (time out of view does not
              count, so a glimpse in the dark second does not turn a known red off): see
              beacon_color. '' = not watched long enough to tell; blue comes as
              'blue_flashing' (ENTRY), 'blue_steady' (EXIT) or 'blue' (never known which)
  * positions are fused as a weighted mean, weight 1 / sigma^2 with
    sigma = sigma_base_m + sigma_per_m * range: close sightings dominate (the ZED's depth
    error grows with distance and a heading error moves far objects more)
  * a landmark is confirmed after confirm_sightings sightings

Two clean-ups (phase 6 R1.7), each off when its setting is 0:
  D4 turning   the heading filter lags in turns (measured: mean 9 deg above 30 deg/s), so a
               sighting taken while turning fast is placed sideways by about
               distance * tan(heading_lag_s * yaw rate). That is added to its sigma (less
               weight), and above new_landmark_max_turn_dps it may join a landmark but not
               start one: in a turn a buoy lands metres aside and would open a duplicate.
  D5 confusion YOLO now and then gives a box the wrong class, which opens a landmark of
               another kind on top of the real one. Such a landmark is not confirmed while
               a landmark of another kind within confusion_radius_m has at least
               confusion_ratio times its sightings and the two were seen in the same camera
               frame fewer than CO_SEEN_REAL times. A real neighbour (a black buoy beside a
               red one) is seen in the same frames as a box of its own, so it is confirmed
               as usual; a wrong label replaces the real box in its frame, so it hardly
               ever is (once can happen: another buoy's wrong label in the frame). Nothing
               is deleted.
               Needs the sightings of a frame together (add_frame).

One more (phase 6 R3.5), off when its setting is 0:
  D7 copies    the GPS drifts (about a metre a minute without RTK), so a buoy seen again
               after a while can land more than merge_radius_m from its landmark and open a
               second one; a sighting joins only the nearest, so the old copy stays where
               it was, even once the drift has come back and the two are close again
               (t2d_s1: the black in channel gate 4 four times, confirmed, 0.6-1.9 m apart,
               two of them in the middle of the gate). After each frame, a landmark the
               frame showed absorbs any landmark of its kind within copy_merge_radius_m that
               it was not seen in CO_SEEN_REAL frames together with (two real buoys that
               close are seen together); the one with fewer sightings goes into the other.
               D5 suspects are not folded: wrong labels scattered round a buoy would add up
               past confirm_sightings, move off the buoy, out of D5's reach, and be
               confirmed. With D5 counting one shared frame as chance (co_seen summed over
               folded copies made them common), maps rebuilt from three bags with 2.0 m:
               objects mapped more than once t2d_s1 16 -> 0, t2c_s1 11 -> 0, survey1_d6
               10 -> 0, the dock indicators 2 m apart still two, wrong confirmed landmarks
               as without D7 (0, 2, 3), no object lost.

And one that keeps the drift out instead (R3.5, 2026-12-01), off when its setting is 0:
  D8 drift     the GPS error is common to the boat and all it places at that moment, so the
               landmarks seen again say how far it has drifted since they were mapped. Each
               frame: the shift that puts most of its boxes on landmarks of their kind (and
               of a colour that fits, for lights), within drift_gate_m; smoothed over
               drift_tau_s and taken off every sighting before it is fused. One box alone
               moves it only by up to DRIFT_SINGLE_M: it could be another buoy. Two or more
               agreeing on more than DRIFT_JUMP_M (it drifted while nothing was in view)
               move it at once; their frames until then are not fused. Maps rebuilt
               from nine bags: objects mapped twice 29 -> 4, landmarks where nothing is
               28 -> 14, mean position error halved or better in the readiness runs (0.54-
               1.04 -> 0.31-0.46 m), a red fed by its green neighbour (sp2_l7) -> none. The
               drift goes out with the map (LandmarkArray): the navigator has the raw fix,
               and a landmark is at its map place plus the drift for it. Until 2026-12-27
               it did not, each task looked for it with the camera, within 2.5 m: in
               shift_s1 Marine's marina was 6 m off, no box matched, and it docked in open
               water. The marina's place in 18 runs, median error: 0.8-6.0 m by the map
               alone, 0.3-1.3 m with the drift.

Positions are kept in a local east/north frame (metres) from the map origin, the first GPS
fix (set_origin), and given back in latitude/longitude too. All numbers in MapConfig are
first values, to be tuned from the map-quality report (run_report, phase 6 R1.6).

Known limit: a GPS without RTK drifts about a metre a minute, so an old landmark and the
boat's present position carry different GPS errors. The map says where to look; the camera
says exactly where it is.
"""

from collections import Counter, deque
from dataclasses import dataclass, field
import math

from usv_core.classes import BEACON_COLOR, INDICATOR_COLOR, JUST_COLOR, WINDOW_COLOR

# D7 leaves these alone: the marina's indicators stand 2.03 m apart (copy_merge_radius_m is
# 2.0), seldom in one frame together at range, and folded two neighbours into one that
# flipped red / green (2026-12-02). A dock does not drift away from itself. Only with D8 on
# (the 2027 mission): the readiness run's map stays as it was measured.
NOT_FOLDED = ('indicator', 'just', 'window')
# D8
DRIFT_SEEN = 8                # landmarks with fewer sightings say nothing about the drift
DRIFT_FIT_M = 0.9             # a box this near its landmark, once shifted, agrees
DRIFT_SINGLE_M = 1.5
DRIFT_JUMP_M = 1.0            # drifted this far out of view: not smoothed in but taken over
DRIFT_JUMP_FRAMES = 3         # ... once this many frames in a row say so
LIGHT_COLOR = {**BEACON_COLOR, **WINDOW_COLOR}
LIGHT_KINDS = ('beacon', 'window')

# Reading a beacon's light (beacon_color). A flash is 1 s on, 1 s off
WATCH_GAP_S = 0.5             # sightings further apart than this: it was out of view between
WATCH_MIN_S = 1.5             # watched this long, it must have shown both halves of a flash
LIT_SHARE = 0.15              # fewer lit frames than this share are wrong classes, not light
LIT_MIN = 3                   # ... and this many, at least
LIT_VOTE = 9                  # the colour: most common of the newest lit frames
RUN_MIN = 3                   # shorter on / off runs are wrong classes

# D7: seen in this many frames together, two landmarks are two buoys (one such frame can
# be a box with the wrong class: t2c_s1 had copies of two buoys seen together once); in
# the frame itself two landmarks seen together are never folded
CO_SEEN_REAL = 2
# D5: even seen together, a landmark beside one of another kind with this many times its
# sightings is a wrong label (one between two buoys is fed by both and seen with both:
# t2e_s1, a 'pole_green' with 3 sightings in channel gate 3 between its red and its black)
CONFUSION_STRONG = 30.0

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def radii(lat_deg):
    """(north, east) metres per radian at a latitude, WGS84."""
    s = math.sin(math.radians(lat_deg))
    w = 1.0 - WGS84_E2 * s * s
    return (WGS84_A * (1.0 - WGS84_E2) / (w * math.sqrt(w)),
            WGS84_A / math.sqrt(w) * math.cos(math.radians(lat_deg)))


def enu(lat, lon, origin_lat, origin_lon):
    """Return metres (east, north) of a point from the origin."""
    north_r, east_r = radii(origin_lat)
    return (math.radians(lon - origin_lon) * east_r, math.radians(lat - origin_lat) * north_r)


def latlon(east, north, origin_lat, origin_lon):
    north_r, east_r = radii(origin_lat)
    return (origin_lat + math.degrees(north / north_r),
            origin_lon + math.degrees(east / east_r))


def kind_of(class_name):
    """Return the map kind of a class: the indicator colours, the beacon lights are one kind."""
    if class_name in INDICATOR_COLOR:
        return 'indicator'
    if class_name in JUST_COLOR:
        return 'just'                 # the marina's indicator, no RoboBuoy under it
    if class_name in LIGHT_COLOR:
        return class_name.rsplit('_', 1)[0]
    return class_name


@dataclass(frozen=True)
class MapConfig:
    merge_radius_m: float = 1.5       # dock indicators stand 2 m apart
    max_range_m: float = 12.0         # legacy MAP_MAX_RANGE_M: farther positions not trusted
    sigma_base_m: float = 0.3         # ASSUMED sighting uncertainty: base + per metre range
    sigma_per_m: float = 0.1
    confirm_sightings: int = 3
    color_window: int = 15
    beacon_window_s: float = 2.5      # more than one flash cycle (1 s on, 1 s off)
    heading_lag_s: float = 0.0            # D4: 0 = off
    new_landmark_max_turn_dps: float = 0.0    # D4: 0 = off
    confusion_ratio: float = 0.0          # D5: 0 = off
    confusion_radius_m: float = 1.0
    copy_merge_radius_m: float = 0.0      # D7: 0 = off
    drift_tau_s: float = 0.0              # D8: 0 = off
    drift_gate_m: float = 3.5


def _watched(lights, seconds):
    """Return (the newest sightings covering `seconds` of watching, how long they cover)."""
    out, total = [], 0.0
    for t, color in reversed(lights):
        if out:
            gap = out[-1][0] - t
            if gap <= WATCH_GAP_S:
                total += gap
        out.append((t, color))
        if total >= seconds:
            break
    return out[::-1], total


def _changes(colors):
    """Return how often a light went on or off, runs shorter than RUN_MIN frames left out."""
    runs = []
    for lit in (c != 'off' for c in colors):
        if runs and runs[-1][0] == lit:
            runs[-1][1] += 1
        else:
            runs.append([lit, 1])
    states = [lit for lit, n in runs if n >= RUN_MIN]
    return sum(a != b for a, b in zip(states, states[1:]))


def beacon_color(lights, window_s):
    """
    Return what a beacon's sightings [(time, colour)] say about its light.

    red / green: lit that colour now or in the light half of a flash; off: dark for longer
    than a flash's dark half; blue_flashing: on and off at least twice in the window (once
    is a steady blue switched on or off); blue_steady: lit all through the last WATCH_MIN_S
    watched; blue: lit blue, not known which yet; '': not watched long enough.
    """
    recent, seconds = _watched(lights, window_s)
    lit = [c for _, c in recent if c != 'off']
    if len(lit) < max(LIT_MIN, LIT_SHARE * len(recent)):
        return 'off' if seconds >= WATCH_MIN_S else ''
    color = Counter(lit[-LIT_VOTE:]).most_common(1)[0][0]
    if color != 'blue':
        return color
    if _changes([c for _, c in recent]) >= 2:
        return 'blue_flashing'
    newest, seconds = _watched(lights, WATCH_MIN_S)
    dark = sum(c == 'off' for _, c in newest)
    if seconds >= WATCH_MIN_S and dark <= max(1, LIT_SHARE * len(newest)):
        return 'blue_steady'
    return 'blue'


@dataclass
class Landmark:
    landmark_id: int
    kind: str
    first_seen: float
    sum_w: float = 0.0
    sum_we: float = 0.0
    sum_wn: float = 0.0
    sightings: int = 0
    last_seen: float = 0.0
    closest_m: float = math.inf
    colors: deque = field(default_factory=deque)
    lights: deque = field(default_factory=lambda: deque(maxlen=400))   # beacon (time, colour)
    light_window_s: float = 2.5
    blue: str = 'blue'            # which blue it was when last known (blue_flashing / _steady)
    co_seen: dict = field(default_factory=dict)   # other landmark id -> frames seen together

    @property
    def east(self):
        return self.sum_we / self.sum_w

    @property
    def north(self):
        return self.sum_wn / self.sum_w

    @property
    def sigma(self):
        return 1.0 / math.sqrt(self.sum_w)

    @property
    def color(self):
        if self.kind == 'beacon':
            color = beacon_color(self.lights, self.light_window_s)
            if color == 'blue':
                return self.blue              # cannot tell from this look: as it was
            if color:
                self.blue = color if color.startswith('blue') else 'blue'
            return color
        if self.kind in LIGHT_KINDS:
            recent = [c for t, c in self.lights if t >= self.last_seen - self.light_window_s]
            lit = [c for c in recent if c != 'off']
            # A few lit frames among many dark ones are wrong classes (window_blue on an
            # unlit marina window, 2026-12-02), not a light
            if len(lit) >= max(LIT_MIN, LIT_SHARE * len(recent)):
                return Counter(lit).most_common(1)[0][0]
            return 'off' if recent else ''
        if not self.colors:
            return ''
        return Counter(self.colors).most_common(1)[0][0]


class WorldMap:

    def __init__(self, cfg=MapConfig()):
        self.cfg = cfg
        self.origin = None            # (lat, lon)
        self.landmarks = []
        self._next_id = 1
        self.copies_merged = 0        # D7
        self.drift = (0.0, 0.0)       # D8: east / north the GPS is off the map's frame
        self._drift_time = None
        self._jump = 0                # frames in a row that say it jumped

    def set_origin(self, lat, lon):
        """Fix the local frame at the first GPS fix; later calls change nothing."""
        if self.origin is None and lat and lon and math.isfinite(lat) and math.isfinite(lon):
            self.origin = (float(lat), float(lon))

    def add(self, det, now, yaw_rate_dps=0.0):
        """Fuse one sighting (a measure_boxes dict); return its Landmark or None."""
        cfg = self.cfg
        turn = abs(yaw_rate_dps)
        dist = det['distance_m']
        if not det['position_ok'] or not dist <= cfg.max_range_m:
            return None
        self.set_origin(det['lat'], det['lon'])
        e, n = enu(det['lat'], det['lon'], *self.origin)
        kind = kind_of(det['class_name'])
        best, best_d = None, cfg.merge_radius_m
        for lm in self.landmarks:
            if lm.kind == kind:
                d = math.hypot(lm.east - e, lm.north - n)
                if d <= best_d:
                    best, best_d = lm, d
        if best is None:
            if cfg.new_landmark_max_turn_dps > 0 and turn > cfg.new_landmark_max_turn_dps:
                return None           # D4: no new landmark while turning fast
            best = Landmark(self._next_id, kind, first_seen=now,
                            colors=deque(maxlen=cfg.color_window),
                            light_window_s=cfg.beacon_window_s)
            self._next_id += 1
            self.landmarks.append(best)
        sigma = cfg.sigma_base_m + cfg.sigma_per_m * dist
        if cfg.heading_lag_s > 0:     # D4: sideways error of the lagging heading
            sigma = math.hypot(sigma, dist * math.tan(math.radians(
                min(80.0, cfg.heading_lag_s * turn))))
        w = 1.0 / (sigma * sigma)
        best.sum_w += w
        best.sum_we += w * e
        best.sum_wn += w * n
        best.sightings += 1
        best.last_seen = now
        best.closest_m = min(best.closest_m, dist)
        if kind in ('indicator', 'just'):
            best.colors.append({**INDICATOR_COLOR, **JUST_COLOR}[det['class_name']])
        elif kind in LIGHT_KINDS:
            best.lights.append((now, LIGHT_COLOR[det['class_name']]))
        return best

    def add_frame(self, detections, now, yaw_rate_dps=0.0):
        """Fuse the sightings of one camera frame; remember which landmarks it showed together."""
        if self.cfg.drift_tau_s > 0:
            detections = self._without_drift(detections, now, yaw_rate_dps)
        hits = [self.add(d, now, yaw_rate_dps) for d in detections]
        seen = {lm.landmark_id: lm for lm in hits if lm is not None}
        for a in seen.values():
            for b_id in seen:
                if b_id != a.landmark_id:
                    a.co_seen[b_id] = a.co_seen.get(b_id, 0) + 1
        if self.cfg.copy_merge_radius_m > 0:
            for a in seen.values():
                if a.kind not in NOT_FOLDED or self.cfg.drift_tau_s <= 0:
                    self._merge_copies(a, seen)
        return hits

    def _without_drift(self, detections, now, yaw_rate_dps):
        """D8: update the drift from a frame's boxes; return them with it taken off."""
        cfg = self.cfg
        boxes = []
        for d in detections:
            if d['position_ok'] and d['distance_m'] <= cfg.max_range_m:
                self.set_origin(d['lat'], d['lon'])
                e, n = enu(d['lat'], d['lon'], *self.origin)
                if not d.get('edge'):
                    sigma = cfg.sigma_base_m + cfg.sigma_per_m * d['distance_m']
                    boxes.append((kind_of(d['class_name']), LIGHT_COLOR.get(d['class_name']),
                                  e - self.drift[0], n - self.drift[1], 1.0 / sigma ** 2))
        dt = 0.0 if self._drift_time is None else min(0.2, max(0.0, now - self._drift_time))
        self._drift_time = now
        limit = cfg.new_landmark_max_turn_dps
        if boxes and not (limit > 0 and abs(yaw_rate_dps) > limit):
            shift, agree = self._frame_shift(boxes)
            if agree >= 2 and math.hypot(*shift) > DRIFT_JUMP_M:
                self._jump += 1
                if self._jump < DRIFT_JUMP_FRAMES:
                    return []
                self.drift = (self.drift[0] + shift[0], self.drift[1] + shift[1])
                self._jump = 0
            elif shift is not None:
                self._jump = 0
                g = dt / (cfg.drift_tau_s + dt)
                self.drift = (self.drift[0] + g * shift[0], self.drift[1] + g * shift[1])
        out = []
        for d in detections:
            if d['position_ok'] and self.origin is not None:
                e, n = enu(d['lat'], d['lon'], *self.origin)
                lat, lon = latlon(e - self.drift[0], n - self.drift[1], *self.origin)
                d = dict(d, lat=lat, lon=lon)
            out.append(d)
        return out

    def _frame_shift(self, boxes):
        """Return (the shift (east, north) most boxes agree on, how many), or (None, 0)."""
        reach = self.cfg.drift_gate_m + DRIFT_FIT_M
        known = [(lm, lm.color.split('_')[0] if lm.kind in LIGHT_KINDS else '')
                 for lm in self.landmarks if lm.sightings >= DRIFT_SEEN
                 and any(b[0] == lm.kind and abs(b[2] - lm.east) <= reach
                         and abs(b[3] - lm.north) <= reach for b in boxes)]

        def fits(box, lm, color):
            return lm.kind == box[0] and (box[1] in (None, 'off') or color in ('', box[1]))
        tries = []
        for box in boxes:
            for lm, color in known:
                if fits(box, lm, color):
                    r = (box[2] - lm.east, box[3] - lm.north)
                    if math.hypot(*r) <= self.cfg.drift_gate_m:
                        tries.append(r)
        best = None
        for r in tries:
            used, w, se, sn = set(), 0.0, 0.0, 0.0
            for box in boxes:
                near = min(((math.hypot(box[2] - r[0] - lm.east, box[3] - r[1] - lm.north),
                             lm.landmark_id, lm) for lm, color in known
                            if lm.landmark_id not in used and fits(box, lm, color)),
                           default=None)
                if near is not None and near[0] <= DRIFT_FIT_M:
                    used.add(near[1])
                    w += box[4]
                    se += box[4] * (box[2] - near[2].east)
                    sn += box[4] * (box[3] - near[2].north)
            score = (len(used), -math.hypot(*r))
            if w > 0.0 and (best is None or score > best[0]):
                best = (score, (se / w, sn / w))
        if best is None:
            return None, 0
        if best[0][0] < 2 and math.hypot(*best[1]) > DRIFT_SINGLE_M:
            return None, 0
        return best[1], best[0][0]

    def _merge_copies(self, a, seen):
        """D7: fold into a (or a into it) every copy of its kind close by, never seen with it."""
        for b in list(self.landmarks):
            if b is a or b.kind != a.kind or b not in self.landmarks or \
                    a not in self.landmarks or b.landmark_id in seen:
                continue                      # (in this frame together: two, for now)
            if max(a.co_seen.get(b.landmark_id, 0), b.co_seen.get(a.landmark_id, 0)) \
                    >= CO_SEEN_REAL:
                continue
            if math.hypot(a.east - b.east, a.north - b.north) > self.cfg.copy_merge_radius_m:
                continue
            if self.suspect(a) or self.suspect(b):
                continue                      # wrong labels stay apart (and unconfirmed)
            keep, gone = (a, b) if a.sightings >= b.sightings else (b, a)
            self._fold(keep, gone)
            a = keep

    def _fold(self, keep, gone):
        keep.sum_w += gone.sum_w
        keep.sum_we += gone.sum_we
        keep.sum_wn += gone.sum_wn
        keep.sightings += gone.sightings
        keep.first_seen = min(keep.first_seen, gone.first_seen)
        keep.last_seen = max(keep.last_seen, gone.last_seen)
        keep.closest_m = min(keep.closest_m, gone.closest_m)
        keep.colors.extend(gone.colors)
        keep.lights = deque(sorted(list(keep.lights) + list(gone.lights)),
                            maxlen=keep.lights.maxlen)
        self.landmarks.remove(gone)
        for lm in self.landmarks:             # who was seen with the copy was seen with it
            n = lm.co_seen.pop(gone.landmark_id, 0)
            if n and lm is not keep:
                lm.co_seen[keep.landmark_id] = lm.co_seen.get(keep.landmark_id, 0) + n
        for other_id, n in gone.co_seen.items():
            if other_id != keep.landmark_id:
                keep.co_seen[other_id] = keep.co_seen.get(other_id, 0) + n
        self.copies_merged += 1

    def suspect(self, lm):
        """D5: True if lm looks like a wrong class on top of a landmark of another kind."""
        cfg = self.cfg
        if cfg.confusion_ratio <= 0:
            return False
        for other in self.landmarks:
            if other.kind == lm.kind:
                continue
            ratio = CONFUSION_STRONG if lm.co_seen.get(other.landmark_id, 0) >= CO_SEEN_REAL \
                else cfg.confusion_ratio
            if other.sightings >= ratio * lm.sightings and math.hypot(
                    other.east - lm.east, other.north - lm.north) <= cfg.confusion_radius_m:
                return True
        return False

    def confirmed(self, lm):
        return lm.sightings >= self.cfg.confirm_sightings and not self.suspect(lm)

    def snapshot(self):
        """Return every landmark as a plain dict (for the ROS message and the map file)."""
        out = []
        for lm in self.landmarks:
            lat, lon = latlon(lm.east, lm.north, *self.origin)
            out.append({
                'id': lm.landmark_id, 'kind': lm.kind, 'color': lm.color, 'lat': lat, 'lon': lon,
                'east': lm.east, 'north': lm.north, 'sigma': lm.sigma,
                'sightings': lm.sightings,
                'confirmed': self.confirmed(lm),
                'closest': lm.closest_m, 'first_seen': lm.first_seen,
                'last_seen': lm.last_seen})
        return out


class MapFrame:
    """
    The map in one frame for the whole run, also when the mapper restarts.

    A mapper that died and was started again (launch respawn) takes the boat's place then
    as its origin, and numbers its landmarks from 1. What the run remembers in map metres
    (home, the ENTRY, the marina) would all move by as much: home 60 m off after a restart 60 m
    out. So the first origin is kept, landmarks from another one are put into it by their
    latitude and longitude, and their ids go on after the last one seen.
    """

    def __init__(self):
        self.origin = None            # (lat, lon), the first one heard
        self.restarts = 0
        self._theirs = None           # the mapper's own origin now
        self._id_base = 0
        self._id_top = 0

    def take(self, origin, landmarks):
        """Return the landmark dicts (id, lat, lon, east, north, ...) in our frame."""
        origin = (float(origin[0]), float(origin[1]))
        if not all(math.isfinite(v) for v in origin):
            return []
        if self.origin is None:
            self.origin = self._theirs = origin
        elif origin != self._theirs:
            self._theirs = origin
            self._id_base = self._id_top
            self.restarts += 1
        out = landmarks
        if self.restarts:
            out = []
            for lm in landmarks:
                e, n = enu(lm['lat'], lm['lon'], *self.origin)
                out.append(dict(lm, id=lm['id'] + self._id_base, east=e, north=n))
        self._id_top = max([self._id_top] + [lm['id'] for lm in out])
        return out
