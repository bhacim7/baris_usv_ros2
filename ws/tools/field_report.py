#!/usr/bin/env python3
"""
What a run on the real boat says: gaps in the sensors, the GPS's wander, compass, map, radio.

    python3 ws/tools/field_report.py uzun_1                     everything there is in it
    python3 ws/tools/field_report.py gps_1                      the boat stood still: its drift
    python3 ws/tools/field_report.py pusula_1 --true 0,90,180,270
                                                                the directions it was turned to
    python3 ws/tools/field_report.py uzak_1 --csv gcs/logs/gcs_20270103_150210.csv \\
            --marks 0=15:04:10,50=15:06:00,100=15:08:30        where the GCS stood (m), since when

What to record and how: docs/disari-cikis.md. No ROS needed: on the host, with the recording
copied from the boat (scp), or in the boat's container.
"""

import argparse
import csv
import glob
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'dev'))
import bag_read  # noqa: E402

BAGS = os.path.join(HERE, '..', 'bags')
# topic -> the longest it may be silent (s); more is named
TOPICS = {'detections': 0.5, 'heading/zed': 0.5, 'imu': 0.5, 'fix': 1.0, 'speed': 1.0,
          'relay_state': 1.5, 'nav_status': 0.5, 'thrusters/pwm': 0.3}
STILL_S, STILL_DEG = 12.0, 4.0       # a direction held: this long within this much
MARK_S = 40.0                        # the GCS stands this long at every mark
SIM = 'the simulation assumes +-2.5 m, up to 2 m in a minute'


def metres(lat, lon, lat0, lon0):
    return (math.radians(lon - lon0) * 6371000.0 * math.cos(math.radians(lat0)),
            math.radians(lat - lat0) * 6371000.0)


def clock(seconds):
    return f'{int(seconds // 60)}:{seconds % 60:04.1f}'


def turn(a, b):
    """Return the angle from b to a, -180 to 180 deg."""
    return (a - b + 180.0) % 360.0 - 180.0


def mean_angle(angles):
    return math.degrees(math.atan2(sum(math.sin(math.radians(a)) for a in angles),
                                   sum(math.cos(math.radians(a)) for a in angles))) % 360.0


def gaps(messages, start, end):
    print(f'\nHow steadily everything came ({(end - start) / 60.0:.1f} min)')
    for topic, limit in TOPICS.items():
        times = [t for t, name, _ in messages if name == '/usv/' + topic]
        if not times:
            print(f'  {topic:14} NOTHING')
            continue
        holes = sorted(((b - a, a) for a, b in zip(times, times[1:])), reverse=True)
        first, last = times[0] - start, end - times[-1]
        rate = (len(times) - 1) / max(times[-1] - times[0], 1e-9)
        bad = [f'{clock(at - start)} for {long:.1f} s' for long, at in holes if long > limit]
        said = f'; SILENT {len(bad)} times: ' + ', '.join(bad[:5]) if bad else ''
        said += f'; began {first:.0f} s late' if first > 15.0 else ''
        said += f'; ENDED {last:.0f} s early' if last > 5.0 else ''
        longest = holes[0][0] if holes else 0.0
        print(f'  {topic:14}{rate:6.1f} Hz, longest gap {longest:5.2f} s{said}')


def gps(messages, start):
    fixes = [(t - start, *bag_read.fix_quality(d)) for t, n, d in messages if n == '/usv/fix']
    good = [f for f in fixes if f[1] >= 0 and abs(f[2]) > 1e-6]
    print('\nGPS')
    if not good:
        print(f'  no position in {len(fixes)} messages')
        return
    lat0 = statistics.median(f[2] for f in good)
    lon0 = statistics.median(f[3] for f in good)
    track = [(t, *metres(lat, lon, lat0, lon0)) for t, _, lat, lon, _ in good]
    print(f'  {len(good)} of {len(fixes)} with a position, the first after {good[0][0]:.0f} s')
    told = [f[4] for f in good if f[4] is not None]
    if told:
        print(f'  its own word on its accuracy: {statistics.median(told):.1f} m '
              f'({min(told):.1f} to {max(told):.1f})')
    far = sorted(math.hypot(e, n) for _, e, n in track)
    print(f'  from the middle: half the time within {far[len(far) // 2]:.2f} m, 95 % within '
          f'{far[int(0.95 * (len(far) - 1))]:.2f} m, at most {far[-1]:.2f} m')
    # How far it wanders in a minute: what a task sees of it
    steps, j = [], 0
    for t, e, n in track:
        while j < len(track) and track[j][0] < t + 60.0:
            j += 1
        if j < len(track):
            steps.append(math.hypot(track[j][1] - e, track[j][2] - n))
    if steps:
        steps.sort()
        print(f'  in one minute it moves {statistics.median(steps):.2f} m in the middle, '
              f'{steps[-1]:.2f} m at most')
        print(f'  (a boat that stood still: {SIM})')


def compass(messages, start, true):
    heading = [(t - start, bag_read.float32(d)) for t, n, d in messages
               if n == '/usv/heading/zed']
    print('\nCompass (ZED): the directions the boat was held in')
    held, i = [], 0
    while i < len(heading):
        j = i
        while j < len(heading) and abs(turn(heading[j][1], heading[i][1])) <= STILL_DEG:
            j += 1
        if heading[j - 1][0] - heading[i][0] >= STILL_S:
            values = [h for _, h in heading[i:j]]
            middle = mean_angle(values)
            spread = max(abs(turn(h, middle)) for h in values)
            # The same direction going on (it crept past the limit) is one
            if held and abs(turn(middle, held[-1][2])) < 2 * STILL_DEG:
                held[-1][1] = heading[j - 1][0]
            else:
                held.append([heading[i][0], heading[j - 1][0], middle, spread])
            i = j
        else:
            i += 1
    if not held:
        print(f'  none held for {STILL_S:.0f} s')
    for k, (a, b, middle, spread) in enumerate(held):
        said = ''
        if k < len(true):
            error = turn(middle, true[k])
            aside = 10 * math.tan(math.radians(error))
            said = f'   true {true[k]:5.0f}: {error:+.1f} deg, {aside:+.1f} m aside at 10 m'
        print(f'  {clock(a):>7} to {clock(b):>7}: {middle:5.1f} deg +-{spread:.1f}{said}')
    if true and len(true) != len(held):
        print(f'  {len(held)} directions held, {len(true)} given with --true: check the order')
    errors = [turn(h[2], t) for h, t in zip(held, true)]
    if len(errors) >= 3:
        offset = statistics.mean(errors)
        left = max(abs(e - offset) for e in errors)
        print(f'  the same in every direction: {offset:+.1f} deg (the declination takes it off); '
              f'left after that: {left:.1f} deg (only a calibration does)')


def landmarks(messages):
    maps = [d for _, n, d in messages if n == '/usv/map']
    print('\nMap')
    if not maps:
        print('  none (no GPS position, no map)')
        return
    last = [d for _, n, d in messages if n == '/usv/fix' and bag_read.fix_quality(d)[0] >= 0]
    here = bag_read.fix(last[-1]) if last else None
    _, marks = bag_read.landmarks(maps[-1])
    sure = [m for m in marks if m['confirmed']]
    print(f'  {len(sure)} objects and {len(marks) - len(sure)} not sure of, from the boat at the '
          'end:')
    for m in sorted(sure, key=lambda m: -m['sightings']):
        e, n = metres(m['lat'], m['lon'], *here) if here else (m['east'], m['north'])
        way = math.degrees(math.atan2(e, n)) % 360
        print(f'  {m["kind"] + " " + m["color"]:24}{math.hypot(e, n):6.1f} m at {way:4.0f} deg, '
              f'seen {m["sightings"]} times, from {m["closest"]:.1f} m at nearest')


def day_seconds(text):
    parts = [float(x) for x in text.split(':')]
    return sum(p * s for p, s in zip(parts, (3600.0, 60.0, 1.0)))


def radio(path, marks, boat):
    """Print what the GCS heard of the boat over the radio, at each place it stood."""
    with open(path, encoding='utf-8') as f:
        rows = [(day_seconds(r['time']), int(r['q'])) for r in csv.DictReader(f)
                if r['boat'] == str(boat) and r['link'] == 'rfd' and r['q']]
    print(f'\nRadio, as the GCS heard boat {boat} ({os.path.basename(path)})')
    if len(rows) < 2:
        print('  nothing')
        return

    def line(name, part):
        if len(part) < 2:
            print(f'  {name}: NOTHING')
            return
        sent = got = 0
        for (_, a), (_, b) in zip(part, part[1:]):
            step = (b - a) % 100000
            if 0 < step < 5000:                  # else the boat's program was started again
                sent, got = sent + step, got + 1
        hole = max(b - a for (a, _), (b, _) in zip(part, part[1:]))
        print(f'  {name}: {100.0 * (sent - got) / max(sent, 1):5.1f} % lost of {sent}, longest '
              f'silence {hole:.1f} s')
    line('all of it', rows)
    for mark in marks:
        far, at = mark.split('=')
        t = day_seconds(at)
        line(f'{far:>5} m from {at}', [r for r in rows if t <= r[0] <= t + MARK_S])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('bag', help="the recording's name in ws/bags, or its folder")
    ap.add_argument('--boat', default=None, help='azure or marine, if both are in it')
    ap.add_argument('--true', default='', help='directions the boat was held in, deg, in order')
    ap.add_argument('--csv', default='', help="the GCS's file (gcs/logs)")
    ap.add_argument('--marks', default='', help='m=HH:MM:SS,...: where the GCS stood, from when')
    ap.add_argument('--number', type=int, default=1, help="the boat's number in the CSV")
    args = ap.parse_args()
    folder = args.bag if os.path.isdir(args.bag) else os.path.join(BAGS, args.bag)
    files = sorted(glob.glob(os.path.join(folder, '*.mcap')))
    if not files:
        sys.exit(f'{args.bag}: no such recording')
    wanted = ['/usv/' + t for t in (*TOPICS, 'map')]
    messages = [m for f in files for m in bag_read.read(f, wanted, args.boat)]
    if not messages:
        sys.exit(f"{args.bag}: none of the boat's topics in it")
    start, end = messages[0][0], messages[-1][0]
    gaps(messages, start, end)
    gps(messages, start)
    compass(messages, start, [float(x) for x in args.true.split(',') if x])
    landmarks(messages)
    if args.csv:
        radio(args.csv, [m for m in args.marks.split(',') if m], args.number)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except BrokenPipeError:             # | head
        sys.exit(0)
