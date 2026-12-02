"""
usv_core.marina_model: the 2027 marina from the world map.

The landmarks are laid out as usv_sim/marina.py builds the marina (roboboat_2027.yaml: bays
open to the south in Gazebo, bay 2 green, bay 3 red with a vessel in it).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_marina_model.py -v
"""

import math
import random

import pytest
from usv_core.marina_model import evidence, FINGER_M, PITCH_M, view

# Gazebo (roboboat_2027, competition): indicators, windows, the vessel's circle in bay 3
GAZEBO = [('indicator', 'red', -205.51, 884.11), ('indicator', 'green', -203.48, 884.11),
          ('indicator', 'red', -201.45, 884.11),
          ('window', 'off', -205.73, 884.18), ('window', 'off', -205.25, 884.18),
          ('window', 'off', -203.70, 884.18), ('window', 'off', -203.22, 884.18),
          ('window', 'off', -201.67, 884.18), ('window', 'off', -201.20, 884.18),
          ('circle', '', -201.46, 883.24)]
SOUTH = (-203.5, 870.0)                 # the boat, out on the water in front of the bays
HERE = (-0.02, -14.11)                  # ... in the frame of landmarks(): the middle at 0, 0


def landmarks(items, turn_deg=0.0, noise=0.0, seed=1):
    rng = random.Random(seed)
    c, s = math.cos(math.radians(turn_deg)), math.sin(math.radians(turn_deg))
    out = []
    for i, (kind, color, e, n) in enumerate(items):
        x, y = e + 203.48, n - 884.11            # about the middle indicator
        out.append({'id': i, 'kind': kind, 'color': color, 'confirmed': True,
                    'east': x * c - y * s + rng.gauss(0.0, noise),
                    'north': x * s + y * c + rng.gauss(0.0, noise)})
    return out


def turned(xy, turn_deg):
    c, s = math.cos(math.radians(turn_deg)), math.sin(math.radians(turn_deg))
    x, y = xy[0] + 203.48, xy[1] - 884.11
    return (x * c - y * s, x * s + y * c)


@pytest.mark.parametrize('turn', [0.0, 37.0, 180.0, 255.0])
def test_bays_free_and_numbered_as_seen_from_the_water(turn):
    v = view(landmarks(GAZEBO, turn, noise=0.15), turned(SOUTH, turn))
    assert v.complete and [b.number for b in v.bays] == [1, 2, 3]
    # Bays open south (turned); bay 1 is on the left looking at the deck from the water:
    # looking north, left is west
    out = (math.sin(math.radians(turn)), -math.cos(math.radians(turn)))
    assert v.out[0] * out[0] + v.out[1] * out[1] > 0.99
    assert v.local(turned((-205.51, 884.11), turn))[0] == pytest.approx(PITCH_M, abs=0.4)
    assert [b.indicator for b in v.bays] == ['red', 'green', 'red']
    assert [b.occupied for b in v.bays] == [False, False, True]
    assert [len(b.windows) for b in v.bays] == [2, 2, 2]
    assert v.best.number == 2


def test_the_entry_and_the_walls():
    v = view(landmarks(GAZEBO), HERE)
    e = v.entry(2, 3.0)
    assert e == pytest.approx((0.0, -(FINGER_M + 3.0)), abs=0.05)   # south of the middle
    walls = v.walls()
    assert len(walls) == 5
    fingers = sorted(round(a[0], 2) for a, _ in walls[:4])
    assert fingers == pytest.approx([-3.04, -1.01, 1.01, 3.04], abs=0.02)
    assert all(b[1] == pytest.approx(-FINGER_M) for _, b in walls[:4])
    # The bay's centre line runs between two fingers, a cube's width clear of each
    assert min(abs(a[0] - e[0]) for a, _ in walls[:4]) == pytest.approx(1.01, abs=0.02)


def test_task2s_numbered_buoys_are_not_the_marina():
    decoy = [('indicator', 'red', -244.68, 854.94), ('indicator', 'red', -232.68, 886.86),
             ('indicator', 'green', -212.36, 846.30)]
    v = view(landmarks(decoy + GAZEBO), HERE)
    assert v.complete and v.best.number == 2
    assert view(landmarks(decoy), HERE) is None


def test_a_bay_placed_by_its_windows_when_its_indicator_is_hidden():
    """Check bay 3's indicator hidden behind its vessel: the windows above place the bay."""
    v = view(landmarks(GAZEBO[:2] + GAZEBO[3:]), HERE)
    assert v.complete and [b.number for b in v.bays] == [1, 2, 3]
    assert [b.indicator for b in v.bays] == ['red', 'green', '']
    assert v.best.number == 2
    only_windows = [it for it in GAZEBO if it[0] == 'window']
    v = view(landmarks(only_windows), HERE)
    assert v.complete and v.best is None              # no colour seen: none is free


def test_two_bays_seen_is_not_enough():
    two = [it for it in GAZEBO if it[2] > -204.5]     # bays 2 and 3 only
    assert view(landmarks(two), HERE) is None
    assert view(landmarks(GAZEBO[:1]), HERE) is None


def test_no_free_bay():
    items = [('indicator', 'red', e, n) if k == 'indicator' else (k, c, e, n)
             for k, c, e, n in GAZEBO]
    assert view(landmarks(items), HERE).best is None
    taken = GAZEBO + [('square', '', -203.48, 883.0)]
    assert view(landmarks(taken), HERE).best is None


def test_what_is_seen_of_the_marina_is_not_task2s_buoy():
    lone = landmarks([('indicator', 'green', -212.36, 846.30)])        # Task 2's buoy 3
    assert evidence(lone) is None
    assert evidence(landmarks(GAZEBO[3:5])) == pytest.approx((-1.97, 0.07), abs=0.05)
    pair = landmarks(GAZEBO[:2])                                        # two indicators
    assert evidence(pair) == pytest.approx((-1.015, 0.0), abs=0.05)
