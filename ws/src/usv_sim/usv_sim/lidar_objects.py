"""
A 3D lidar's points -> the things standing on the water (a trial, 2026-12-26). ROS-free.

The lidar is the RoboSense Fairy 48 ordered for Azure (2026-12-30): 48 beams from +15.84 to
-15.84 deg, a column every 0.25 deg, 10 turns a second (its user guide 1.0). In Gazebo it is a
gpu_lidar with those numbers (scripts/make_course_world.py --lidar). The boat does not steer by
it: sim.launch.py lidar:=azure looks at what it would see, ws/tools/lidar_report.py says how well.

Where it sits: 0.80 m above the water and 5 deg nose down. Rays against the real shapes, the boat
swaying 2 deg, level and 4 deg bow up (2026-12-30), a buoy and a Polyform 1.5-4 m from it seen:
              ahead  side  behind
  0.60 m  3     100   100    98     but the GNSS antenna (0.68 m) stands in its beams
  0.80 m  0      74    86    92
  0.80 m  5      93    86    72     the bow's blind strip closed, for some of the stern's
  0.80 m  8      98    86    52
  1.00 m  5      70    61    45
Far away neither matters: the beams are 0.67 deg apart wherever they point (a RoboBuoy 100 % to
16 m, 90 % at 20 m; a Polyform 100 % to 12 m, 80 % at 16 m). 0.80 m is as low as it goes with the
lowest beam (0.74 m) over the antenna.

  level    points as the lidar gives them -> forward, left, up from the hull's centre at the
           waterline, the mount's tilt and the boat's roll and pitch taken off
  objects  what stands above the water, not the boat itself, in heaps of neighbouring cells
"""

import math

import numpy as np

BEAMS, COLUMNS, RATE_HZ = 48, 1440, 10
FOV_UP_DEG = 15.84
RANGE_M = (0.2, 150.0)
NOISE_M = 0.005                 # 1 sigma
MOUNT_M = (-0.10, 0.0, 0.80)    # above the box, in the boat's frame; to be measured
TILT_DEG = 5.0                  # nose down; to be measured

ABOVE_WATER_M = 0.12            # lower is water, waves and spray
TALLEST_M = 3.0
REACH_M = 40.0
HULL = (0.80, 0.50)             # nothing within this of the centre: the boat itself
CELL_M = 0.25
SHORE_M = 8.0                   # a heap longer than this is land
FEWEST = 2                      # one point alone may be anything
MOST = 60


def level(points, roll, pitch, mount=MOUNT_M, tilt_deg=TILT_DEG):
    """
    Return points (n x 3, the lidar's frame) from the hull's centre, level with the water.

    roll, pitch: the boat's, rad, of its orientation in x forward / y left / z up; tilt_deg:
    the lidar's own on the boat, nose down.
    """
    p = np.asarray(points, float).reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)]
    c, s = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
    p = p @ np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]).T + np.asarray(mount)
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    turn = np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])
    return p @ turn.T


def objects(p, mount=MOUNT_M):
    """
    Return the things in one turn's levelled points, nearest first.

    Each: x, y the middle of what was seen (m ahead, m to the left), near its nearest point's
    distance from the lidar, top its height, size its length, n its points.
    """
    from_lidar = np.hypot(p[:, 0] - mount[0], p[:, 1] - mount[1])
    keep = (p[:, 2] > ABOVE_WATER_M) & (p[:, 2] < TALLEST_M) & (from_lidar < REACH_M) \
        & ~((np.abs(p[:, 0]) < HULL[0]) & (np.abs(p[:, 1]) < HULL[1]))
    p, from_lidar = p[keep], from_lidar[keep]
    if not len(p):
        return []
    cells = np.floor(p[:, :2] / CELL_M).astype(int)
    where = {}
    for k, cell in enumerate(map(tuple, cells)):
        where.setdefault(cell, []).append(k)
    out = []
    while where:
        cell, members = where.popitem()
        todo = [cell]
        while todo:
            i, j = todo.pop()
            for near in [(i + a, j + b) for a in (-1, 0, 1) for b in (-1, 0, 1)]:
                if near in where:
                    members += where.pop(near)
                    todo.append(near)
        if len(members) < FEWEST:
            continue
        q = p[members]
        low, high = q[:, :2].min(axis=0), q[:, :2].max(axis=0)
        size = float(np.hypot(*(high - low)))
        if size > SHORE_M:
            continue
        x, y = (low + high) / 2.0
        out.append({'x': round(float(x), 3), 'y': round(float(y), 3),
                    'near': round(float(from_lidar[members].min()), 3),
                    'top': round(float(q[:, 2].max()), 2), 'size': round(size, 2),
                    'n': len(members)})
    return sorted(out, key=lambda o: o['near'])[:MOST]


def roll_pitch(x, y, z, w):
    """Return roll and pitch (rad) of an orientation (x forward, y left, z up)."""
    return math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)), \
        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
