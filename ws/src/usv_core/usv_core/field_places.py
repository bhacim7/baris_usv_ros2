"""
Where the buoys of a task's field are now: the map's places corrected by the camera (Task 2).

The map has a buoy where it was when it was mapped. Two things put it off since: the GPS has
drifted (all of them off alike, ~1 m a minute without RTK), and each was mapped with another
error (each off in its own way). Both are estimated together from the boxes of whatever field
buoys the camera has in view, a small Kalman filter: so a buoy abeam, out of view, still
moves as the ones ahead show the GPS to drift, and one seen before keeps its own place.

The heading lags. A box is placed by the filtered compass heading, HEADING_LAG_S behind
while turning: at 40 deg/s 14 deg, 2 m aside at 8 m. Measured 2026-12-23 on four recorded runs:
straight on, a box is ~0.25 m off; turning 20-40 deg/s 0.6 m near and 1.3-2.1 m at 7-10 m,
nearly all of it bearing, nearly all of that the heading's. So each box is turned about the
boat by the lag times the turn rate, and counts less the faster the turn.

The GPS is late: twice a second, so the boat is up to 0.9 m past its last fix at sprint speed.
reckon() adds its way since. The task drives by that place, not the last fix.

Measured on 12 recorded runs, where a buoy within 5 m was believed to be against where it
was: median 0.7 -> 0.45 m, the worst 1.4-3.7 -> 1.0-1.7 m. Driving (test_field_places' boat,
96 runs): hull on a buoy in 5 -> 0 runs, the closest 0.42 m.

ROS-free, unit tested (test/test_field_places.py).
"""

import math

import numpy as np

from usv_core.roboboat_drive import detections_xy, kind_of

HEADING_LAG_S = 0.35          # the compass filter's lag (30 frames a second)
RATE_OVER_S = 0.2             # the turn rate is taken over this long
RANGE_M = 12.0                # boxes further than this are not used
MATCH_M = 3.0                 # a box this near a buoy of its kind is that buoy ...
WIDE_M = 6.0                  # ... the START and the target (one of each in the field)
DRIFT0_M = 3.0                # how far off the whole field may be at first (1 sigma) ...
DRIFT_M2_S = 0.035            # ... and its drift: 1 m wandering over 60 s (2 s^2 / tau)
OWN0_M = 0.7                  # how far each buoy may be off on its own in the map
BOX_M = 0.3                   # a box straight on: its error (m) ...
BOX_DEG = 2.0                 # ... and bearing (deg)
LAG_ERR_S = 0.1               # what the lag correction may be wrong by
FIX_LATE_S = 0.1              # a GPS fix is this old when it comes ...
FIX_GONE_S = 1.5              # ... and the boat's way since is reckoned no longer than this
SAME_S = 0.5                  # boxes this close in time share their error (one GPS fix)


class FieldPlaces:

    def __init__(self, drift=(0.0, 0.0)):
        self.ids = []                 # landmark ids with a state of their own
        # Row 0: the common shift, at first the map's own drift; then each own place
        self.x = np.array([drift], float)
        self.p = np.array([[DRIFT0_M ** 2]])
        self.frame = None
        self.headings = []            # (time, heading), the last RATE_OVER_S
        self.rate = 0.0               # deg/s
        self.fix = None               # (the last fix, when it came)

    @property
    def shift(self):
        return float(self.x[0, 0]), float(self.x[0, 1])

    def at(self, lm):
        """Return where a landmark of the field is now."""
        if lm['id'] in self.ids:
            own = self.x[1 + self.ids.index(lm['id'])]
        else:
            own = (lm['east'], lm['north'])
        return float(own[0] + self.x[0, 0]), float(own[1] + self.x[0, 1])

    def reckon(self, ctx):
        """
        Return where the boat is now: the last fix and its way since, by speed and heading.

        The GPS comes twice a second: at 1.5 m/s the last fix is 0.15-0.9 m behind the boat.
        """
        rate = self.turn_rate(ctx.now, ctx.heading)
        self.rate = 0.0 if rate is None else rate
        if self.fix is None or self.fix[0] != ctx.boat_xy:
            self.fix = (ctx.boat_xy, ctx.now)
        age = min(FIX_GONE_S, ctx.now - self.fix[1] + FIX_LATE_S)
        # The way since: along the mean heading of that time
        h = math.radians(ctx.heading + self.rate * (HEADING_LAG_S - 0.5 * age))
        way = max(0.0, ctx.speed or 0.0) * age
        return ctx.boat_xy[0] + way * math.sin(h), ctx.boat_xy[1] + way * math.cos(h)

    def turn_rate(self, now, heading):
        """Return the heading's rate (deg/s) over the last frames, None at first."""
        self.headings = [h for h in self.headings if 0.0 <= now - h[0] <= 0.5]
        self.headings.append((now, heading))
        old = [h for h in self.headings if now - h[0] >= RATE_OVER_S]
        if not old:
            return None
        t, h = old[-1]
        return ((heading - h + 180.0) % 360.0 - 180.0) / (now - t)

    def update(self, ctx, here, field, wide=()):
        """
        Take one camera frame. field: its landmarks; wide: the ids matched from WIDE_M.

        here: the boat now (reckon); the boxes are placed from the last fix, ctx.boat_xy.

        Returns the number of boxes used.
        """
        if not self.ids:              # none seen yet: the map's own drift (world_map D8)
            self.x[0] = ctx.map_drift
        frame = ctx.detections_time
        if ctx.map_origin is None or ctx.boat_xy is None or frame == self.frame:
            return 0
        last, self.frame = self.frame, frame
        rate = self.rate
        if last is None or frame < last:
            return 0
        dt = min(1.0, frame - last)
        self.p[0, 0] += DRIFT_M2_S * dt
        used = 0
        turn = math.radians(rate * HEADING_LAG_S)          # clockwise
        c, s = math.cos(turn), math.sin(turn)
        for name, xy in detections_xy(ctx):
            e, n = xy[0] - ctx.boat_xy[0], xy[1] - ctx.boat_xy[1]
            d = math.hypot(e, n)
            if d > RANGE_M:
                continue
            box = (here[0] + e * c + n * s, here[1] - e * s + n * c)
            aside = math.radians(BOX_DEG + LAG_ERR_S * abs(rate)) * d
            r = (BOX_M ** 2 + aside ** 2) * max(1.0, SAME_S / max(dt, 0.02))
            # Every one near of its kind: the field has one of each, more are the map's copies
            # of it (thorough_s3: two blues 2.8 m apart) and end up on the same place
            kind = kind_of(name)
            near = [lm for lm in field if kind_of(lm['kind']) == kind and
                    math.dist(self.at(lm), box) <= (WIDE_M if lm['id'] in wide else MATCH_M)]
            for lm in near:
                self._take(lm, box, r)
            used += bool(near)
        return used

    def _take(self, lm, box, r):
        if lm['id'] not in self.ids:
            self.ids.append(lm['id'])
            self.x = np.vstack([self.x, [lm['east'], lm['north']]])
            n = len(self.p)
            p = np.zeros((n + 1, n + 1))
            p[:n, :n], p[n, n] = self.p, OWN0_M ** 2
            self.p = p
        h = np.zeros(len(self.p))
        h[0] = h[1 + self.ids.index(lm['id'])] = 1.0
        ph = self.p @ h
        k = ph / (h @ ph + r)
        self.x = self.x + np.outer(k, np.asarray(box) - h @ self.x)
        self.p = self.p - np.outer(k, ph)
