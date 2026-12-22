"""
Turn a simulated ZED video into a labelled YOLO dataset (no hand labelling).

    python3 tools/label_video.py marine_clear_l3                    (in the container)
    python3 tools/label_video.py marine_clear_l3 azure_cloudy_l2 --every 0.7

NAME is what record:= was: bags/NAME and videos/NAME_<boat>.mp4. The Task 1 layout is read
from the end of the name (_l3 = layout:=3), else it is the Primer's; --layout says otherwise.
Boxes: usv_sim/labels.py (exact, from the course and the boat's recorded true pose; the
video's start is found by comparing the picture's turns with the boat's).

Writes datasets/<out>/ (default "sim"), ready for YOLO or Roboflow:
    data.yaml, images/train/*.jpg, labels/train/*.txt     train only: test on real pictures
and datasets/<out>_preview/*.jpg: every 10th picture with the boxes drawn, to look at. It is
outside so that the first folder can be uploaded to Roboflow as it is.

Run again with another name to add to it; the same name replaces its own pictures. --names
gives an own data.yaml, whose class order is then used.

One boat per run: another boat in the picture is not known here and may hide things. The
course file must be the one the run was made with.
"""

import argparse
import glob
import math
import os
import re
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path[:0] = [os.path.join(HERE, 'dev'), os.path.join(WS, 'src', 'usv_sim'),
                os.path.join(WS, 'src', 'usv_core')]
import bag_read  # noqa: E402
from usv_sim import course as course_mod  # noqa: E402
from usv_sim import labels  # noqa: E402
from usv_sim.camera import camera_position, CameraModel  # noqa: E402
from usv_sim.geo import enu  # noqa: E402
from usv_sim.zed import rotate  # noqa: E402

SIM = os.path.join(WS, 'src', 'usv_sim')
MIN_FIT = 0.5               # how well the picture's turns must follow the boat's
STEP = 3                    # frames between the pictures compared
SAME_M, SAME_RAD = 0.15, math.radians(2.0)     # a boat that stands still: one picture only
FAST_TURN = 0.6             # rad/s: one frame more or less moves the picture 9 px
EMPTY_SHARE = 0.1           # pictures without any object, of all
COLOURS = {'red': (60, 60, 255), 'green': (90, 230, 40), 'blue': (255, 160, 90),
           'off': (0, 215, 255), 'yellow': (0, 255, 255), 'black': (255, 80, 200)}


class Pose:
    """The boat's true pose over the simulation's time, from the bag."""

    def __init__(self, path, boat, origin, antenna):
        imu, nav = [], []
        for _, topic, data in bag_read.read(path, ['/usv/sim/imu', '/usv/sim/navsat'], boat):
            c = bag_read._Cdr(data)
            t = c.header()
            if topic.endswith('imu'):
                imu.append((t, *(c.f64() for _ in range(4))))
            else:
                c.u8()
                c.u16()
                lat, lon, altitude = c.f64(), c.f64(), c.f64()
                e, n = enu(lat, lon, origin['lat'], origin['lon'])
                nav.append((t, e, n, labels.world_height(e, n, altitude)))
        if not imu or not nav:
            raise SystemExit(f'{path}: no true pose (sim/imu, sim/navsat) of {boat}')
        self.imu, self.nav, self.antenna = np.array(imu), np.array(nav), antenna
        q = self.imu[:, 1:]
        self.yaw = np.unwrap(np.arctan2(2.0 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]),
                                        1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2)))

    def covers(self, t):
        return max(self.imu[0, 0], self.nav[0, 0]) <= t <= min(self.imu[-1, 0],
                                                               self.nav[-1, 0])

    def yaw_rate(self, t):
        a, b = np.interp((t - 0.05, t + 0.05), self.imu[:, 0], self.yaw)
        return (b - a) / 0.1

    def at(self, t):
        """Return (hull position, quaternion) at t."""
        q = np.array([np.interp(t, self.imu[:, 0], self.imu[:, k]) for k in range(1, 5)])
        q = tuple(q / np.linalg.norm(q))
        p = [np.interp(t, self.nav[:, 0], self.nav[:, k]) for k in range(1, 4)]
        return tuple(a - b for a, b in zip(p, rotate(q, self.antenna))), q


def video_start(path, pose):
    """Return (simulation time of the first frame, fps, number of frames)."""
    video = cv2.VideoCapture(path)
    fps, moved, last, count = video.get(cv2.CAP_PROP_FPS), [], None, 0
    while True:
        if not video.grab():
            break
        if count % STEP == 0:
            grey = cv2.cvtColor(video.retrieve()[1], cv2.COLOR_BGR2GRAY)
            line = labels.skyline(grey)
            if last is not None:
                moved.append(labels.sideways(last, line))
            last = line
        count += 1
    if len(moved) < 50:
        raise SystemExit(f'{path}: too short ({count} frames)')
    start, fit = labels.start_time(moved, STEP / fps, pose.imu[:, 0], pose.yaw)
    if fit < MIN_FIT:
        raise SystemExit(f'{path}: the picture does not follow the boat (fit {fit:.2f}): are '
                         'the video and the bag of the same run?')
    print(f'  video starts at {start:.2f} s of the simulation (fit {fit:.2f})')
    return start, fps, count


def load_course(name, layout, level, ball_height):
    with open(os.path.join(SIM, 'courses', name + '.yaml')) as f:
        data = course_mod.select(yaml.safe_load(f))
    if layout:
        data['task1_field']['layout'] = layout
    if level:
        data['task1_field']['level'] = level
    if ball_height:
        for kind, spec in data['buoy_types'].items():
            if kind.startswith('a2_'):
                spec['height'] = ball_height
    return course_mod.load(data)


def draw(picture, found):
    out = picture.copy()
    for lab in found:
        colour = COLOURS.get(lab.name.split('_')[-1], (255, 255, 255))
        x1, y1, x2, y2 = (int(round(v)) for v in lab.box)
        cv2.rectangle(out, (x1 - 1, y1 - 1), (x2 + 1, y2 + 1), colour, 1)
        cv2.putText(out, lab.name, (min(x1, out.shape[1] - 110), max(12, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, colour, 1, cv2.LINE_AA)
    return out


def run(name, args, out, class_names, count):
    videos = [v for v in sorted(glob.glob(os.path.join(WS, 'videos', name + '_*.mp4')))
              if re.fullmatch(re.escape(name) + r'_[a-z]+\.mp4', os.path.basename(v))]
    bags = sorted(glob.glob(os.path.join(WS, 'bags', name, '*.mcap')))
    if len(videos) != 1 or not bags:
        raise SystemExit(f'{name}: {len(videos)} videos, {len(bags)} bag files; one video '
                         f'(videos/{name}_<boat>.mp4) and bags/{name} needed')
    boat = os.path.basename(videos[0])[len(name) + 1:-4]
    in_name = re.search(r'_l(\d+)$', name)
    layout = args.layout or (in_name.group(1) if in_name else '')
    print(f'{name}: {boat}, course {args.course}, Task 1 layout {layout or "primer"}')

    with open(os.path.join(SIM, 'config', 'fake_perception.yaml')) as f:
        cfg = yaml.safe_load(f)['/**']['ros__parameters']
    cam = CameraModel(cfg['image_width'], cfg['image_height'], cfg['camera_hfov_deg'],
                      tuple(cfg['camera_mount_m']))
    course = load_course(args.course, layout, args.level, args.ball_height)
    scene, boxes = labels.things(course), labels.solids(course)
    pose = Pose(bags[0], boat, course.origin, tuple(cfg['gnss_antenna_mount_m']))
    start, fps, frames = video_start(videos[0], pose)

    for folder in (out + '/images/train', out + '/labels/train', out + '_preview'):
        os.makedirs(folder, exist_ok=True)
        for old in glob.glob(os.path.join(folder, name + '_t*')):
            os.remove(old)
    video, step = cv2.VideoCapture(videos[0]), max(1, round(args.every * fps))
    last, saved, empty = None, 0, 0
    for k in range(frames):
        if not video.grab():
            break
        t = start + k / fps
        if k % step or not pose.covers(t):
            continue
        if abs(pose.yaw_rate(t)) > FAST_TURN:
            continue
        place, q = pose.at(t)
        body = np.array([rotate(q, a) for a in ((1.0, 0, 0), (0, 1.0, 0), (0, 0, 1.0))])
        yaw = math.atan2(body[0][1], body[0][0])
        if last is not None and math.dist(place[:2], last[0]) < SAME_M and \
                abs(math.remainder(yaw - last[1], 2.0 * math.pi)) < SAME_RAD:
            continue
        found = labels.labels(scene, boxes, camera_position(place, q, cam), body, cam)
        good = [lab for lab in found if lab.good and lab.name in class_names]
        if not good:
            if empty >= EMPTY_SHARE * (saved + 10):
                continue
            empty += 1
        last = (place[:2], yaw)
        picture = video.retrieve()[1]
        for lab in found:
            if not lab.good and lab.box[3] - lab.box[1] >= 3.0:
                labels.smear(picture, lab.box, [g.box for g in good])
        stem = f'{name}_t{k / fps:06.1f}'.replace('.', '-')
        cv2.imwrite(os.path.join(out, 'images', 'train', stem + '.jpg'), picture,
                    [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(out, 'labels', 'train', stem + '.txt'), 'w') as f:
            f.write(''.join(labels.yolo_line(lab, class_names.index(lab.name), cam) + '\n'
                            for lab in good))
        if saved % args.preview == 0:
            cv2.imwrite(os.path.join(out + '_preview', stem + '.jpg'), draw(picture, good))
        for lab in good:
            count[lab.name] = count.get(lab.name, 0) + 1
        saved += 1
    print(f'  {saved} pictures ({empty} without an object)')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0].strip())
    ap.add_argument('name', nargs='+')
    ap.add_argument('--every', type=float, default=0.7, help='seconds between pictures')
    ap.add_argument('--out', default='sim', help='folder under datasets/')
    ap.add_argument('--course', default='roboboat_2027')
    ap.add_argument('--layout', default='', help='primer or a number; default: from the name')
    ap.add_argument('--level', default='')
    ap.add_argument('--ball-height', type=float,
                    help='Task 2 balls above the water (m): 0.305 for runs before 21 Dec 20:00')
    ap.add_argument('--names', help="your dataset's data.yaml: use its class order")
    ap.add_argument('--preview', type=int, default=10, help='draw every n-th picture')
    args = ap.parse_args()
    if args.names:
        with open(args.names) as f:
            names = yaml.safe_load(f)['names']
        names = [names[k] for k in sorted(names)] if isinstance(names, dict) else list(names)
    else:
        names = list(course_mod.class_names('roboboat'))
    out, count = os.path.join(WS, 'datasets', args.out), {}
    for name in args.name:
        run(name, args, out, names, count)
    with open(os.path.join(out, 'data.yaml'), 'w') as f:
        yaml.safe_dump({'path': '.', 'train': 'images/train', 'val': 'images/train',
                        'nc': len(names), 'names': names}, f, sort_keys=False)
    print(f'{out}\nboxes per class:')
    for name in sorted(count, key=count.get, reverse=True):
        print(f'  {name:16s} {count[name]}')


if __name__ == '__main__':
    main()
