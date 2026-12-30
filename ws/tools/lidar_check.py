#!/usr/bin/env python3
"""
The 3D lidar on its own: does it turn, are all its beams there, does the driver read it right.

    ros2 launch usv_nodes boat.launch.py only:=lidar      # one terminal
    python3 /ws/tools/lidar_check.py                      # another; --seconds 20, --boat marine

Turns a second, points a turn, the beams heard and the angles they look at, how old a turn is
when it comes, and the nearest thing in eight directions: stand in front of it to see which way
it takes for ahead. Fairy 48: 10 turns a second, 48 beams from -15.84 to +15.84 deg.

More than 48 beams = the driver takes it for the 96 beam model (its user guide and the driver do
not number the two alike): the points are then wrong, docs/tekne-bilgisayari-kurulumu.md 4.2.
"""

import argparse
import sys
import time

import numpy as np

BEAMS, RATE_HZ, EDGE_DEG = 48, 10.0, 15.84
FAR_M = 3.0                     # nearer, the lens is not in the middle: the angle is off
KINDS = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}
SECTORS = ('ahead', 'ahead left', 'left', 'behind left', 'behind', 'behind right', 'right',
           'ahead right')


def points_of(msg):
    """Return a PointCloud2's points as a structured array: x, y, z, ring ..."""
    kind = np.dtype({'names': [f.name for f in msg.fields],
                     'formats': [KINDS[f.datatype] for f in msg.fields],
                     'offsets': [f.offset for f in msg.fields], 'itemsize': msg.point_step})
    p = np.frombuffer(bytes(msg.data), kind)
    return p[np.isfinite(p['x']) & np.isfinite(p['y']) & np.isfinite(p['z'])]


def judge(turns, seconds, ages):
    """Return (lines to print, faults) of the turns heard in that many seconds."""
    faults, p = [], np.concatenate(turns)
    rate = len(turns) / seconds
    out = [f'turns a second   {rate:.1f}', f'points a turn    {len(p) / len(turns):.0f}',
           f'age of a turn    {np.median(ages) * 1000:.0f} ms, at worst {max(ages) * 1000:.0f}']
    if abs(rate - RATE_HZ) > 0.5:
        faults.append(f'{rate:.1f} turns a second, not {RATE_HZ:.0f}')
    if not -0.05 < np.median(ages) < 0.5:
        faults.append('the turns are not stamped with this computer\'s time')
    if not len(p):
        return out, faults + ['no points']
    flat = np.hypot(p['x'], p['y'])
    beams = np.unique(p['ring'])
    out.append(f'beams            {len(beams)}')
    if len(beams) > BEAMS:
        faults.append(f'{len(beams)} beams: taken for the 96 beam model')
    elif len(beams) < BEAMS:
        gone = sorted(set(range(BEAMS)) - set(beams.tolist()))
        faults.append(f'nothing from beams {gone}: in the open that may be the sky')
    far = flat > FAR_M
    looks = [float(np.median(np.degrees(np.arctan2(p['z'][at], flat[at]))))
             for at in (far & (p['ring'] == b) for b in beams) if at.any()]
    if looks:
        out.append(f'they look at     {min(looks):+.1f} to {max(looks):+.1f} deg')
        if max(abs(min(looks)), abs(max(looks))) > EDGE_DEG + 2:
            faults.append(f'a beam looks past {EDGE_DEG:.0f} deg')
    sector = np.round(np.degrees(np.arctan2(p['y'], p['x'])) / 45).astype(int) % 8
    out.append('nearest, m')
    for k, name in enumerate(SECTORS):
        here = flat[sector == k]
        out.append(f'   {name:<13} {here.min():.2f}' if len(here) else f'   {name:<13} -')
    return out, faults


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--boat', default='azure')
    args = ap.parse_args()

    import rclpy
    from sensor_msgs.msg import PointCloud2
    rclpy.init()
    node = rclpy.create_node('lidar_check', namespace=args.boat)
    turns, ages, heard = [], [], []

    def on_points(msg):
        heard.append(time.monotonic())
        ages.append(time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        turns.append(points_of(msg))
    node.create_subscription(PointCloud2, 'lidar/points', on_points, 5)
    end = time.monotonic() + args.seconds + 3
    try:
        while time.monotonic() < end and \
                not (heard and time.monotonic() - heard[0] > args.seconds):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    if len(turns) < 2:
        print(f'nothing on /{args.boat}/lidar/points. Is only:=lidar running? If it says '
              'MSOPTIMEOUT, no packets come: power, cable, this computer\'s address')
        return 1
    span = (heard[-1] - heard[0]) * len(turns) / (len(turns) - 1)
    lines, faults = judge(turns, span, ages)
    print('\n'.join(lines))
    print('\n'.join('LOOK: ' + f for f in faults) or 'OK')
    return 1 if faults else 0


if __name__ == '__main__':
    sys.exit(main())
