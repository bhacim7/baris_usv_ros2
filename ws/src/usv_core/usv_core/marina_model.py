"""
The RoboBoat 2027 marina (Task 3) as the world map has it: its bays, which is free, its walls.

What the camera sees of it (usv_sim/marina.py builds the same thing): three Color Indicators,
one at the back of each bay where the bay meets the deck, 2.03 m apart in a straight line
(four 0.507 m cubes), red or green; the two windows of the building behind each one, on the
same line, high up (seen over a vessel moored in the bay, which may hide its indicator); a
moored vessel (its shape) in a bay that is taken. The dock itself (the floating
cubes: the deck and four fingers between and beside the bays) has no class: it is worked
out here from the indicators' line, the sizes from the RobotX 2026 drawings:

    fingers  4 cubes (2.03 m) out from the deck, 1 cube wide, 4 cubes apart (bays 1.52 m
             wide inside), at -6, -2, +2, +6 cubes from the middle bay's centre line
    deck     13 cubes along, behind the indicators' line

The frame: `middle` is the middle bay's indicator, `out` the direction from the deck into the
bays (towards the water the boat comes from; the windows and indicators can only be seen
from there), `along` = `out` turned clockwise. Bays are numbered 1-3 from the left as seen
from the water (looking at the deck, `out` behind you): bay 1 lies at +along.

A bay is free when its indicator is seen green and no vessel is seen in it. ROS-free, unit tested
(test/test_marina_model.py).
"""

from dataclasses import dataclass, field
import itertools
import math

from usv_core.classes import VESSEL_SHAPES

CUBE_M = 6.596 / 13.0
PITCH_M = 4 * CUBE_M                  # indicator to indicator, bay to bay
FINGER_M = 4 * CUBE_M                 # how far the fingers reach out from the deck
FINGER_HALF_M = CUBE_M / 2.0
DECK_HALF_M = 6.5 * CUBE_M
PITCH_TOL_M = 0.5                     # indicators this much off PITCH_M still make a row
LINE_TOL_DEG = 15.0                   # ... and this far off one straight line
MERGE_M = 0.8                         # windows this near: one building; and an indicator: one bay
VESSEL_IN_M = 0.4                     # a vessel mark up to this far out of a bay is in it

# The marina's indicator: just_* (2027 labels), or indicator_* when YOLO takes it for one
INDICATOR_KINDS = ('indicator', 'just')


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _unit(v):
    n = math.hypot(*v)
    return (v[0] / n, v[1] / n)


@dataclass
class Bay:
    number: int                       # 1-3, from the left seen from the water
    back: tuple                       # where its indicator is (east, north)
    indicator: str = ''               # 'red' / 'green' / '' (not seen)
    windows: list = field(default_factory=list)       # their colours
    occupied: bool = False

    @property
    def free(self):
        return self.indicator == 'green' and not self.occupied


@dataclass
class MarinaView:
    middle: tuple = None              # the middle bay's indicator (east, north)
    out: tuple = None                 # unit: from the deck into the bays
    along: tuple = None               # unit: towards bay 1
    bays: list = field(default_factory=list)          # Bay 1, 2, 3 (those placed)
    complete: bool = False            # all three bays placed

    def at(self, a, o):
        """Return the map point `a` along and `o` out from the middle bay's indicator."""
        return (self.middle[0] + a * self.along[0] + o * self.out[0],
                self.middle[1] + a * self.along[1] + o * self.out[1])

    def local(self, xy):
        """Return (along, out) of a map point."""
        d = _sub(xy, self.middle)
        return (d[0] * self.along[0] + d[1] * self.along[1],
                d[0] * self.out[0] + d[1] * self.out[1])

    def bay(self, number):
        return next((b for b in self.bays if b.number == number), None)

    @property
    def best(self):
        """Return the bay to dock in: a free one, the lowest number; None if none is."""
        free = [b for b in self.bays if b.free]
        return min(free, key=lambda b: b.number) if free else None

    def entry(self, number, before_m):
        """Return the point on bay `number`'s centre line before_m out beyond the fingers."""
        return self.at((2 - number) * PITCH_M, FINGER_M + before_m)

    def walls(self):
        """Return the dock's edges as segments [((x, y), (x, y))]: fingers and the deck."""
        out = []
        for k in (-6, -2, 2, 6):
            a = k * CUBE_M
            out.append((self.at(a, 0.0), self.at(a, FINGER_M)))
        out.append((self.at(-DECK_HALF_M, 0.0), self.at(DECK_HALF_M, 0.0)))
        return out


def _rows(points):
    """Return every row of 2 or 3 bay points PITCH_M apart in a line, most first."""
    rows = []
    for a, b in itertools.permutations(points, 2):
        d = math.dist(a['xy'], b['xy'])
        if abs(d - PITCH_M) <= PITCH_TOL_M:
            rows.append([a, b])
    for a, b, c in itertools.permutations(points, 3):
        ab, bc = _sub(b['xy'], a['xy']), _sub(c['xy'], b['xy'])
        if abs(math.hypot(*ab) - PITCH_M) > PITCH_TOL_M or \
                abs(math.hypot(*bc) - PITCH_M) > PITCH_TOL_M:
            continue
        turn = math.degrees(math.atan2(ab[0] * bc[1] - ab[1] * bc[0],
                                       ab[0] * bc[0] + ab[1] * bc[1]))
        if abs(turn) <= LINE_TOL_DEG:
            rows.append([a, b, c])
    return sorted(rows, key=lambda r: -len(r))


def _bay_points(confirmed):
    """
    Return the places where a bay's back may be: [{'xy', 'color', 'windows'}].

    From the indicators, and from the windows: the two windows of a building sit either
    side of its bay's centre line (0.22 and 0.25 m off it), up high, so they are seen when
    the indicator below is hidden (behind the vessel moored in the bay). An indicator and a
    building within MERGE_M are one bay.
    """
    def pos(lm):
        return (lm['east'], lm['north'])
    points = []
    # One bay's indicator mapped twice (just_* and, when YOLO took it for one, indicator_*):
    # one point, the more often seen one's colour
    for lm in sorted((lm for lm in confirmed if lm['kind'] in INDICATOR_KINDS),
                     key=lambda lm: -lm.get('sightings', 0)):
        if all(math.dist(p['xy'], pos(lm)) > MERGE_M for p in points):
            points.append({'xy': pos(lm), 'color': lm['color'], 'windows': []})
    buildings = []
    for lm in confirmed:
        if lm['kind'] != 'window':
            continue
        near = next((b for b in buildings if math.dist(b['xy'], pos(lm)) <= MERGE_M), None)
        if near is None:
            buildings.append({'xy': pos(lm), 'windows': [lm['color']], 'n': 1})
        else:
            n = near['n']
            near['xy'] = ((near['xy'][0] * n + lm['east']) / (n + 1),
                          (near['xy'][1] * n + lm['north']) / (n + 1))
            near['windows'].append(lm['color'])
            near['n'] = n + 1
    for b in buildings:
        near = next((p for p in points if math.dist(p['xy'], b['xy']) <= MERGE_M), None)
        if near is None:
            points.append({'xy': b['xy'], 'color': '', 'windows': b['windows']})
        else:
            near['windows'] += b['windows']
    return points


def view(landmarks, viewer):
    """
    Return the MarinaView of the map's landmark dicts, or None if no three bays are seen.

    viewer: where the boat is (or was when it saw them): the bays open towards it. A bay is
    placed by its indicator or by its building's windows; its colour is the indicator's
    ('' when that was not seen, and then it is not free). Rows of two only (one bay not
    seen at all) give None: which two bays they are cannot be told.
    """
    def pos(lm):
        return (lm['east'], lm['north'])
    confirmed = [lm for lm in landmarks if lm['confirmed']]
    rows = [r for r in _rows(_bay_points(confirmed)) if len(r) == 3]
    if not rows:
        return None
    # The row with the most windows and indicators (Task 2's numbered buoys carry
    # indicators too, but no windows)
    row = max(rows, key=lambda r: sum(len(p['windows']) + bool(p['color']) for p in r))
    line = _unit(_sub(row[-1]['xy'], row[0]['xy']))
    out = (-line[1], line[0])
    mid = row[1]['xy']
    if (viewer[0] - mid[0]) * out[0] + (viewer[1] - mid[1]) * out[1] < 0.0:
        out = (-out[0], -out[1])
    along = (out[1], -out[0])                 # bay 1 side: `out` turned clockwise
    v = MarinaView(middle=mid, out=out, along=along, complete=True)
    for r in row:
        a, _ = v.local(r['xy'])
        v.bays.append(Bay(2 - round(a / PITCH_M), r['xy'], r['color'], r['windows']))
    v.bays.sort(key=lambda b: b.number)
    inside = PITCH_M / 2.0 - FINGER_HALF_M    # half the bay's width
    for b in v.bays:
        ba, _ = v.local(b.back)
        b.occupied = any(abs(v.local(pos(lm))[0] - ba) <= inside
                         and 0.0 < v.local(pos(lm))[1] < FINGER_M + VESSEL_IN_M
                         for lm in confirmed if lm['kind'] in VESSEL_SHAPES)
    return v


def evidence(landmarks):
    """
    Return the middle of what has been seen of the marina so far, or None.

    Its windows, and the indicators with a window beside them or another indicator PITCH_M
    off: Task 2's numbered buoys carry an indicator each too, alone (the way from Task 1 to
    the marina passes 7 m from one).
    """
    confirmed = [lm for lm in landmarks if lm['confirmed']]
    windows = [(lm['east'], lm['north']) for lm in confirmed if lm['kind'] == 'window']
    inds = [(lm['east'], lm['north']) for lm in confirmed if lm['kind'] in INDICATOR_KINDS]
    seen = windows + [p for p in inds
                      if any(math.dist(p, w) <= 2.0 * MERGE_M for w in windows)
                      or any(abs(math.dist(p, q) - PITCH_M) <= PITCH_TOL_M for q in inds)]
    if not seen:
        return None
    return (sum(p[0] for p in seen) / len(seen), sum(p[1] for p in seen) / len(seen))
