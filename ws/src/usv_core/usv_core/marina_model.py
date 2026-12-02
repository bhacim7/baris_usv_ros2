"""
The RoboBoat 2027 marina (Task 3) as the world map has it: its bays, which is free, its walls.

What the camera sees of it (usv_sim/marina.py builds the same thing): three Color Indicators,
one at the back of each bay where the bay meets the deck, 2.03 m apart in a straight line
(four 0.507 m cubes), red or green; the two windows of the building behind each one, on the
same line; a moored vessel (its shape) in a bay that is taken. The dock itself (the floating
cubes: the deck and four fingers between and beside the bays) has no class: it is worked
out here from the indicators' line, the sizes from the RobotX 2026 drawings:

    fingers  4 cubes (2.03 m) out from the deck, 1 cube wide, 4 cubes apart (bays 1.52 m
             wide inside), at -6, -2, +2, +6 cubes from the middle bay's centre line
    deck     13 cubes along, behind the indicators' line

The frame: `middle` is the middle bay's indicator, `out` the direction from the deck into the
bays (towards the water the boat comes from; the windows and indicators can only be seen
from there), `along` = `out` turned clockwise. Bays are numbered 1-3 from the left as seen
from the water (looking at the deck, `out` behind you): bay 1 lies at +along.

A bay is free when its indicator is green and no vessel is seen in it. ROS-free, unit tested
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
WINDOW_NEAR_M = 1.0                   # a window this near a bay's back belongs to it
VESSEL_IN_M = 0.4                     # a vessel mark up to this far out of a bay is in it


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
    complete: bool = False            # all three indicators seen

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


def _rows(indicators):
    """Return every row of 2 or 3 indicators PITCH_M apart in a line, most first."""
    rows = []
    for a, b in itertools.permutations(indicators, 2):
        d = math.dist(a['xy'], b['xy'])
        if abs(d - PITCH_M) <= PITCH_TOL_M:
            rows.append([a, b])
    for a, b, c in itertools.permutations(indicators, 3):
        ab, bc = _sub(b['xy'], a['xy']), _sub(c['xy'], b['xy'])
        if abs(math.hypot(*ab) - PITCH_M) > PITCH_TOL_M or \
                abs(math.hypot(*bc) - PITCH_M) > PITCH_TOL_M:
            continue
        turn = math.degrees(math.atan2(ab[0] * bc[1] - ab[1] * bc[0],
                                       ab[0] * bc[0] + ab[1] * bc[1]))
        if abs(turn) <= LINE_TOL_DEG:
            rows.append([a, b, c])
    return sorted(rows, key=lambda r: -len(r))


def view(landmarks, viewer):
    """
    Return the MarinaView of the map's landmark dicts, or None if no row of indicators is.

    viewer: where the boat is (or was when it saw them): the bays open towards it. With
    two indicators only, which two bays they are is not known: they are taken as bays 2
    and 3 (a guess; complete is False, and a task docks only once all three are seen).
    """
    def pos(lm):
        return (lm['east'], lm['north'])
    confirmed = [lm for lm in landmarks if lm['confirmed']]
    indicators = [{'xy': pos(lm), 'color': lm['color']} for lm in confirmed
                  if lm['kind'] == 'indicator']
    rows = _rows(indicators)
    if not rows:
        return None
    # Prefer the row with the most windows on it (Task 2's numbered buoys carry indicators
    # too, but no windows)
    windows = [(pos(lm), lm['color']) for lm in confirmed if lm['kind'] == 'window']

    def support(row):
        line = [r['xy'] for r in row]
        return len(row), sum(1 for w, _ in windows
                             if min(math.dist(w, p) for p in line) <= WINDOW_NEAR_M)
    row = max(rows, key=support)
    line = _unit(_sub(row[-1]['xy'], row[0]['xy']))
    out = (-line[1], line[0])
    mid = row[len(row) // 2]['xy'] if len(row) == 3 else None
    centre = mid or ((row[0]['xy'][0] + row[1]['xy'][0]) / 2.0,
                     (row[0]['xy'][1] + row[1]['xy'][1]) / 2.0)
    if (viewer[0] - centre[0]) * out[0] + (viewer[1] - centre[1]) * out[1] < 0.0:
        out = (-out[0], -out[1])
    along = (out[1], -out[0])                 # bay 1 side: `out` turned clockwise
    v = MarinaView(middle=mid, out=out, along=along, complete=len(row) == 3)
    if mid is None:                           # two: taken as bays 2 and 3 (see above)
        v.middle = max((r['xy'] for r in row),
                       key=lambda p: p[0] * along[0] + p[1] * along[1])
    for r in row:
        a, _ = v.local(r['xy'])
        number = 2 - round(a / PITCH_M)
        if 1 <= number <= 3:
            v.bays.append(Bay(number, r['xy'], r['color']))
    v.bays.sort(key=lambda b: b.number)
    for b in v.bays:
        ba, _ = v.local(b.back)
        b.windows = [c for w, c in windows if abs(v.local(w)[0] - ba) <= PITCH_M / 2.0 - 0.2
                     and abs(v.local(w)[1]) <= WINDOW_NEAR_M]
        inside = PITCH_M / 2.0 - FINGER_HALF_M          # half the bay's width
        b.occupied = any(abs(v.local(pos(lm))[0] - ba) <= inside
                         and 0.0 < v.local(pos(lm))[1] < FINGER_M + VESSEL_IN_M
                         for lm in confirmed if lm['kind'] in VESSEL_SHAPES)
    return v
