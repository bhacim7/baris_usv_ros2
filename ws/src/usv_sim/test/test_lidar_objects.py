"""
usv_sim.lidar_objects: a lidar's points -> the things on the water (a trial).

Run: cd /ws/src/usv_sim && python3 -m pytest test/test_lidar_objects.py -v
"""

import math

import numpy as np
import pytest
from usv_sim import lidar_objects as lo


def rays(roll=0.0, pitch=0.0):
    """Return the lidar's beams (level frame) and its place, the boat leaning."""
    az = -math.pi + 2 * math.pi * np.arange(lo.COLUMNS) / lo.COLUMNS
    el = np.radians(np.linspace(-lo.FOV_UP_DEG, lo.FOV_UP_DEG, lo.BEAMS))
    az, el = (a.ravel() for a in np.meshgrid(az, el))
    own = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)
    return own, lo.level(own, roll, pitch, mount=(0, 0, 0)), \
        lo.level([[0.0, 0.0, 0.0]], roll, pitch)[0]


def scan(cylinders, roll=0.0, pitch=0.0):
    """Return a turn's points (the lidar's frame): water at 0, cylinders (x, y, r, top)."""
    own, d, eye = rays(roll, pitch)
    with np.errstate(divide='ignore', invalid='ignore'):
        far = np.where(d[:, 2] < 0, -eye[2] / d[:, 2], np.inf)
        for x, y, r, top in cylinders:
            fx, fy = eye[0] - x, eye[1] - y
            a = d[:, 0] ** 2 + d[:, 1] ** 2
            b = 2 * (fx * d[:, 0] + fy * d[:, 1])
            disc = b * b - 4 * a * (fx * fx + fy * fy - r * r)
            hit = (-b - np.sqrt(disc)) / (2 * a)
            z = eye[2] + hit * d[:, 2]
            far = np.where((disc > 0) & (hit > 0) & (z < top) & (hit < far), hit, far)
    return own * far[:, None]


def test_a_buoy_is_found_where_it_stands():
    for x, y in ((5.0, 0.0), (0.0, 8.0), (-6.0, -6.0)):
        found = lo.objects(lo.level(scan([(x, y, 0.23, 1.0)]), 0.0, 0.0))
        assert len(found) == 1
        far = math.hypot(x - lo.MOUNT_M[0], y - lo.MOUNT_M[1]) - 0.23
        assert found[0]['near'] == pytest.approx(far, abs=0.02)
        assert math.dist((found[0]['x'], found[0]['y']), (x, y)) < 0.25
        assert 0.7 < found[0]['top'] <= 1.0


def test_two_buoys_are_two_and_the_boat_is_none():
    points = scan([(4.0, 1.0, 0.18, 0.4), (4.0, -1.0, 0.18, 0.4), (-0.46, 0.0, 0.02, 1.2)])
    assert len(lo.objects(lo.level(points, 0.0, 0.0))) == 2


def test_the_water_is_nothing_with_the_boat_leaning():
    lean = (math.radians(6.0), math.radians(-4.0))
    leaning = scan([(6.0, 2.0, 0.23, 1.0)], *lean)
    found = lo.objects(lo.level(leaning, *lean))
    assert len(found) == 1 and math.dist((found[0]['x'], found[0]['y']), (6.0, 2.0)) < 0.25
    assert len(lo.objects(lo.level(leaning, 0.0, 0.0))) != 1        # not levelled: water


def test_a_small_buoy_far_away_falls_between_the_beams():
    """The 32 beams are 1.45 deg apart: 0.38 m at 15 m (the reason for the trial)."""
    small = [(15.0, 0.0, 0.10, 0.20)]
    tall = [(15.0, 0.0, 0.24, 1.0)]
    assert not lo.objects(lo.level(scan(small), 0.0, 0.0))
    assert lo.objects(lo.level(scan(tall), 0.0, 0.0))


def test_roll_and_pitch_of_an_orientation():
    r, p, y = 0.1, -0.05, 1.2
    cr, sr, cp, sp, cy, sy = (f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin))
    q = (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
         cr * cp * cy + sr * sp * sy)
    assert lo.roll_pitch(*q) == pytest.approx((r, p))
