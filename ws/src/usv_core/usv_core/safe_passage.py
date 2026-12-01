"""
Task 1 (Safe Passage) of RoboBoat 2027: what the world map knows of the buoy field.

The map's light beacons (usv_core.world_map, kind 'beacon') sorted by what their light says,
RobotX 2026 rules (the 2027 Primer names the same colours, not the flashing):
  blue, flashing   ENTRY: circle it clockwise before the field
  blue, steady     EXIT: circle it counter-clockwise after it
  red / green      pass red to starboard, green to port
  off              an obstacle, either side
A beacon not watched long enough to tell ('', or 'blue' not known which) is an obstacle
until it is.

Two beacons may claim to be the ENTRY (or EXIT): the one nearest the hint if there is one,
else the one seen most; for the EXIT the one seen last (the EXIT moves in the Advanced and
Disruptive levels, and the old one, out of view, is still blue on the map).

ROS-free, unit tested (test/test_safe_passage.py).
"""

from dataclasses import dataclass, field
import math

ROLES = {'red': 'red', 'green': 'green', 'off': 'off', 'blue_flashing': 'entry',
         'blue_steady': 'exit', 'blue': 'blue'}
SEEN_LAST_S = 1.0             # EXITs last seen within this of each other: the one seen most


@dataclass
class FieldBuoy:
    """One beacon of the field: where it is (map east / north) and what it is now."""

    landmark_id: int
    xy: tuple
    role: str                 # entry, exit, red, green, off, blue (which?), unknown


@dataclass
class FieldView:
    """The field as the map has it now."""

    entry: FieldBuoy = None                        # the ENTRY
    way_out: FieldBuoy = None                      # the EXIT
    buoys: list = field(default_factory=list)      # every one, the ENTRY and EXIT included

    def of(self, role):
        return [b for b in self.buoys if b.role == role]


def view(landmarks, hint=None):
    """
    Return the FieldView of the map's landmark dicts (confirmed beacons).

    hint: where the ENTRY should be (map east / north), if someone said.
    """
    out = FieldView()
    entries, exits = [], []
    for lm in landmarks:
        if lm['kind'] != 'beacon' or not lm['confirmed']:
            continue
        b = FieldBuoy(lm['id'], (lm['east'], lm['north']), ROLES.get(lm['color'], 'unknown'))
        out.buoys.append(b)
        if b.role == 'entry':
            entries.append((b, lm))
        elif b.role == 'exit':
            exits.append((b, lm))
    if entries:
        out.entry = min(entries, key=lambda e: math.dist(e[0].xy, hint))[0] \
            if hint is not None else max(entries, key=lambda e: e[1]['sightings'])[0]
    if exits:
        last = max(lm['last_seen'] for _, lm in exits)
        out.way_out = max((e for e in exits if e[1]['last_seen'] >= last - SEEN_LAST_S),
                          key=lambda e: e[1]['sightings'])[0]
    for b, _ in entries + exits:              # the others: it is not known what they are
        if b is not out.entry and b is not out.way_out:
            b.role = 'unknown'
    return out
