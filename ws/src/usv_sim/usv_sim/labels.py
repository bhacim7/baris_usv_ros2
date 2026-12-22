"""
Dataset labels for the simulated ZED video: exact boxes from the course and the boat's pose.

The boxes follow Baris's label rules (docs/baris-yapacaklar.md), not what fake_perception
reports: a RoboBuoy with its light or indicator is one box, from the top down to the end of
the white panels; a marina indicator only its cylinder; a window with its black frame. The
class is what the PICTURE shows: Gazebo draws every light as it starts, so a flashing beacon
is always lit and the marina windows are always off. Numbers, letters, and the course
markers (no light) get no label.

What stands in front is taken into account (docks, buildings, vessels, other buoys): the box
is that of the visible part. ROS-free, numpy only, unit tested (test/test_labels.py).
"""

from dataclasses import dataclass
import math

import numpy as np

from usv_sim import marina, robobuoy
from usv_sim.camera import Panel

MIN_HEIGHT_PX = 9.0         # smaller: type or colour can no longer be told
MIN_BALL_PX = 5.0           # a plain ball needs less
MIN_WIDTH_PX = 7.0
MIN_VISIBLE = 0.3           # share of the object that is not hidden or outside the picture
NEAR_M = 0.12
EARTH_M = 6371000.0


@dataclass
class Thing:
    name: str               # class; '' = only hides others
    points: np.ndarray      # n x 3, world ENU, spread over its surface
    owner: str              # the buoy it is part of: does not hide itself
    normal: tuple = None    # flat things are seen from this side only


@dataclass
class Label:
    name: str
    box: tuple              # x1, y1, x2, y2 (px), inside the picture
    good: bool              # False: visible but too small or too hidden to label


def world_height(east, north, altitude):
    """
    Return a GPS altitude as Gazebo's height (z).

    Gazebo's world is flat, its NavSat altitude is above the curved Earth: 900 m from the
    world's origin, where the course is, that is 6 cm.
    """
    return altitude - (east * east + north * north) / (2.0 * EARTH_M)


def _ring(x, y, r, z, n=16):
    a = np.arange(n) * 2.0 * math.pi / n
    return np.stack([x + r * np.cos(a), y + r * np.sin(a), np.full(n, z)], axis=1)


def _tube(x, y, r, z0, z1):
    return np.concatenate([_ring(x, y, r, z) for z in np.linspace(z0, z1, 5)])


def _square(x, y, half, z, n=5):
    s = np.linspace(-half, half, n)
    side = np.full(n, half)
    pts = np.concatenate([np.stack(p, axis=1) for p in
                          ((s, side), (s, -side), (side, s), (-side, s))])
    return np.column_stack([x + pts[:, 0], y + pts[:, 1], np.full(len(pts), z)])


def _robobuoy(x, y, top, indicator_size):
    rb = robobuoy
    pts = [_square(x, y, rb.PANEL_BASE / 2.0 * (1 - k) + rb.PANEL_TOP / 2.0 * k,
                   rb.PANEL_BOTTOM + k * rb.PANEL_HEIGHT) for k in (0.0, 0.33, 0.67, 1.0)]
    if top == 'beacon':
        pts += [_tube(x, y, rb.BEACON_RADIUS, rb.BEACON_BOTTOM, rb.TOP),
                _ring(x, y, rb.HAT_RADIUS, rb.TOP)]
    elif top == 'indicator':
        pts.append(_tube(x, y, indicator_size[0], rb.BEACON_BOTTOM,
                         rb.BEACON_BOTTOM + indicator_size[1]))
    return np.concatenate(pts)


def _ball(x, y, r, top):
    centre = top - r
    zs = np.linspace(max(0.0, centre - r), top, 7)
    return np.concatenate([_ring(x, y, math.sqrt(max(0.0, r * r - (z - centre) ** 2)), z)
                           for z in zs])


def things(course):
    """Return the Things of a course (usv_sim.course.load)."""
    from usv_sim.course import INDICATOR_HEIGHT, INDICATOR_RADIUS
    names, out = course.class_names, []
    for name, _, spec, x, y in course.buoys:
        if spec['shape'] == 'robobuoy':
            top = spec.get('top', 'beacon')
            kind = {'beacon': f"beacon_{spec.get('light', 'off')}",
                    'indicator': f"indicator_{spec.get('indicator')}"}.get(top, '')
            points = _robobuoy(x, y, top, (INDICATOR_RADIUS, INDICATOR_HEIGHT))
        elif spec['shape'] == 'sphere':
            kind, points = spec['class'], _ball(x, y, spec['diameter'] / 2.0, spec['height'])
        else:
            kind = spec.get('class', '')
            points = _tube(x, y, spec['diameter'] / 2.0, 0.0, spec['height'])
        out.append(Thing(kind, points, name))
    for t in course.targets:
        kind = names[t.class_id]
        if isinstance(t, Panel):
            frame = marina.FRAME if kind.startswith('window_') else 0.0
            n = math.radians(t.normal_deg)
            s, z = np.meshgrid(np.linspace(-t.width / 2.0 - frame, t.width / 2.0 + frame, 7),
                               np.linspace(t.z0 - frame, t.z1 + frame, 7))
            s, z = s.ravel(), z.ravel()
            out.append(Thing(kind, np.column_stack([t.x - s * math.sin(n),
                                                    t.y + s * math.cos(n), z]), '',
                             (math.cos(n), math.sin(n), 0.0)))
        elif kind.startswith('just_'):
            out.append(Thing(kind, _tube(t.x, t.y, t.radius, t.z0, t.height), ''))
    return out


def solids(course):
    """Return what hides things: (centre, rotation to its own axes, half sizes, owner) boxes."""
    out = []

    def add(centre, yaw, half, owner):
        c, s = math.cos(yaw), math.sin(yaw)
        out.append((np.array(centre), np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]),
                    np.array(half), owner))
    for m in course.models:
        c, s = math.cos(m.yaw), math.sin(m.yaw)
        for p in m.parts:
            tilted = len(p.pose) == 6 and (p.pose[3] or p.pose[4])
            if p.shape != 'box' or tilted or min(p.size) < 0.02:
                continue
            x, y, z = p.pose[:3]
            add((m.x + c * x - s * y, m.y + s * x + c * y, z), m.yaw + p.pose[-1],
                [v / 2.0 for v in p.size], '')
    rb = robobuoy
    for name, _, spec, x, y in course.buoys:
        if spec['shape'] == 'robobuoy':
            half = rb.PANEL_HEIGHT / 2.0
            for k, share in ((0.5, 0.25), (1.5, 0.75)):
                w = rb.PANEL_BASE / 2.0 * (1 - share) + rb.PANEL_TOP / 2.0 * share
                add((x, y, rb.PANEL_BOTTOM + k * half), 0.0, (w, w, half / 2.0), name)
            if spec.get('top', 'beacon') != 'none':
                add((x, y, (rb.BEACON_BOTTOM + rb.TOP) / 2.0), 0.0,
                    (rb.BEACON_RADIUS * 0.85, rb.BEACON_RADIUS * 0.85,
                     (rb.TOP - rb.BEACON_BOTTOM) / 2.0), name)
        else:
            w = spec['diameter'] / 2.0 * 0.8
            add((x, y, spec['height'] / 2.0), 0.0, (w, w, spec['height'] / 2.0), name)
    return out


def hidden(points, eye, boxes, owner=''):
    """Return which points (n x 3) something of `boxes` (solids) hides from the eye."""
    out = np.zeros(len(points), bool)
    far = np.linalg.norm(points - eye, axis=1)
    reach = 1.0 - 0.03 / np.maximum(far, 0.1)         # what it is mounted on does not count
    for centre, turn, half, name in boxes:
        if name and name == owner:
            continue
        o = turn @ (eye - centre)
        d = (points - eye) @ turn.T
        d = np.where(np.abs(d) < 1e-9, 1e-9, d)
        a, b = (-half - o) / d, (half - o) / d
        enter = np.minimum(a, b).max(axis=1)
        leave = np.maximum(a, b).min(axis=1)
        out |= (enter < leave) & (leave > 0.0) & (enter < reach)
    return out


def labels(scene, boxes, eye, body, cam):
    """
    Return the Labels of one picture.

    scene, boxes: things(), solids(). eye: the camera's place (ENU); body: 3 x 3, the
    boat's forward, left and up axes in the world, as rows; cam: camera.CameraModel.
    """
    eye, body, out = np.asarray(eye), np.asarray(body), []
    for t in scene:
        if not t.name:
            continue
        if t.normal is not None:
            to_eye = eye - t.points.mean(axis=0)
            if to_eye @ np.array(t.normal) < 0.26 * np.linalg.norm(to_eye):     # 75 deg
                continue
        p = (t.points - eye) @ body.T
        front = p[:, 0] > NEAR_M
        if not front.any():
            continue
        x = np.where(front, p[:, 0], 1.0)
        u, v = cam.cx - cam.fx * p[:, 1] / x, cam.cy - cam.fx * p[:, 2] / x
        inside = front & (u >= 0) & (u < cam.width) & (v >= 0) & (v < cam.height)
        near = [b for b in boxes if np.linalg.norm(b[0] - eye) - np.linalg.norm(b[2])
                < np.linalg.norm(t.points.mean(axis=0) - eye)]
        seen = front & ~hidden(t.points, eye, near, t.owner)
        # Outside the picture the box is cut at its edge; hidden points do not count at all
        if not (seen & inside).any():
            continue
        box = (max(0.0, u[seen].min()), max(0.0, v[seen].min()),
               min(cam.width - 1.0, u[seen].max()), min(cam.height - 1.0, v[seen].max()))
        tall = MIN_BALL_PX if t.name.startswith('buoy_') else MIN_HEIGHT_PX
        big = box[2] - box[0] >= MIN_WIDTH_PX and box[3] - box[1] >= tall
        out.append(Label(t.name, box, bool(big and (seen & inside).mean() >= MIN_VISIBLE)))
    return out


def yolo_line(label, class_id, cam):
    """Return a label as a line of a YOLO file: class, centre and size, 0-1."""
    x1, y1, x2, y2 = label.box
    return (f'{class_id} {(x1 + x2) / 2.0 / cam.width:.6f} {(y1 + y2) / 2.0 / cam.height:.6f} '
            f'{(x2 - x1) / cam.width:.6f} {(y2 - y1) / cam.height:.6f}')


# ------------------------------------------------------------------ when the video started
def skyline(grey):
    """Return the far shore and sky of a grey picture (h x w) as one row, to follow turns."""
    h = grey.shape[0]
    row = grey[int(0.25 * h):int(0.48 * h)].astype(float).mean(axis=0)
    wide = np.convolve(np.pad(row, 40, mode='edge'), np.ones(81) / 81.0, mode='valid')
    return row - wide


def sideways(a, b, reach=40):
    """Return how many px the picture moved to the right from skyline a to b."""
    n = len(a)
    mid = a[reach:n - reach]
    cost = np.array([np.mean((b[reach + s:n - reach + s] - mid) ** 2)
                     for s in range(-reach, reach + 1)])
    k = int(cost.argmin())
    if 0 < k < len(cost) - 1:
        left, best, right = cost[k - 1:k + 2]
        bend = left - 2.0 * best + right
        return k - reach + (0.5 * (left - right) / bend if bend > 0 else 0.0)
    return float(k - reach)


def start_time(moved, step_s, times, yaws):
    """
    Return (when the video started, how well it fits 0-1).

    moved: sideways() between pictures step_s apart, from the first picture on; times,
    yaws: the boat's true heading (rad, unwrapped, left turn positive).
    """
    moved = np.asarray(moved, float)
    k = np.arange(len(moved) + 1) * step_s
    fine = min(step_s, 1.0 / 30.0)
    # The simulation's clock begins at 0; the recorder may begin before or after the bag
    starts = np.arange(max(0.0, times[0] - 5.0), max(0.0, times[-1] - k[-1]) + 5.0, fine)
    m = moved - moved.mean()
    fit = np.zeros(len(starts))
    for i, s in enumerate(starts):
        turn = np.diff(np.interp(s + k, times, yaws))
        turn = turn - turn.mean()
        size = np.linalg.norm(turn) * np.linalg.norm(m)
        fit[i] = turn @ m / size if size > 0 else 0.0
    i = int(fit.argmax())
    best = starts[i]
    if 0 < i < len(starts) - 1:
        bend = fit[i - 1] - 2.0 * fit[i] + fit[i + 1]
        if bend < 0:
            best += 0.5 * (fit[i - 1] - fit[i + 1]) / bend * fine
    return float(best), float(fit[i])


def smear(picture, box, keep):
    """
    Paint over a box (x1, y1, x2, y2) of a picture (h x w x 3) with what is beside it.

    For objects too small or too hidden to label: left as they are, the model would learn
    them as background. Pixels in the boxes `keep` (the labelled objects) stay.
    """
    h, w = picture.shape[:2]
    x1, x2 = max(0, int(box[0]) - 2), min(w, int(box[2]) + 3)
    y1, y2 = max(0, int(box[1]) - 2), min(h, int(box[3]) + 3)
    if x2 <= x1 or y2 <= y1:
        return
    left = picture[y1:y2, max(0, x1 - 1)].astype(float)[:, None]
    right = picture[y1:y2, min(w - 1, x2)].astype(float)[:, None]
    k = np.linspace(0.0, 1.0, x2 - x1)[None, :, None]
    patch = np.rint(left * (1.0 - k) + right * k).astype(picture.dtype)
    use = np.ones((y2 - y1, x2 - x1), bool)
    for b in keep:
        use[max(0, int(b[1]) - 1 - y1):max(0, int(b[3]) + 2 - y1),
            max(0, int(b[0]) - 1 - x1):max(0, int(b[2]) + 2 - x1)] = False
    region = picture[y1:y2, x1:x2]
    region[use] = patch[use]
