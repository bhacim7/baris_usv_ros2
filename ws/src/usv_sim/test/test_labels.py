"""usv_sim.labels: dataset boxes of the simulated video."""

import math
import os

import numpy as np
import pytest
from usv_sim import course as course_mod
from usv_sim import labels, robobuoy
from usv_sim.camera import CameraModel
import yaml

COURSE = os.path.join(os.path.dirname(__file__), '..', 'courses', 'roboboat_2027.yaml')
CAM = CameraModel(1280, 720, 110.0, (0.29, 0.06, 0.25))
AHEAD_NORTH = np.array([(0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)])


@pytest.fixture(scope='module')
def course():
    with open(COURSE) as f:
        return course_mod.load(yaml.safe_load(f))


def buoy(course, name):
    return next((x, y) for n, _, _, x, y in course.buoys if n == name)


def look(course, name, metres, height=0.3):
    """Labels seen from `metres` south of a buoy, looking north at it."""
    x, y = buoy(course, name)
    return labels.labels(labels.things(course), labels.solids(course),
                         (x, y - metres, height), AHEAD_NORTH, CAM)


def middle(found):
    return min(found, key=lambda lab: abs((lab.box[0] + lab.box[2]) / 2.0 - 640.0)
               - (lab.box[2] - lab.box[0]))


def test_a_robobuoy_is_one_box_from_the_hat_to_the_end_of_the_white(course):
    lab = middle(look(course, 'task1_entry', 3.0))
    assert lab.name == 'beacon_blue' and lab.good
    near = 3.0 - robobuoy.PANEL_BASE / 2.0
    assert lab.box[3] == pytest.approx(
        360.0 + CAM.fx * (0.3 - robobuoy.PANEL_BOTTOM) / near, abs=1.0)
    assert lab.box[2] - lab.box[0] == pytest.approx(
        CAM.fx * robobuoy.PANEL_BASE / near, abs=2.0)
    assert lab.box[1] == pytest.approx(360.0 - CAM.fx * (robobuoy.TOP - 0.3) / 3.0, abs=4.0)


def test_the_indicator_of_a_numbered_robobuoy_is_labelled_with_its_body(course):
    lab = middle(look(course, 'task2_buoy3', 3.0))
    assert lab.name == 'indicator_green'
    assert lab.box[2] - lab.box[0] > CAM.fx * robobuoy.PANEL_BASE / 3.0


def test_course_markers_have_no_label(course):
    marked = [t.owner for t in labels.things(course) if not t.name]
    assert sorted(marked) == ['marker_a', 'marker_b', 'marker_c', 'marker_d']


def test_far_objects_are_not_good(course):
    x, y = buoy(course, 'task1_entry')
    scene = [t for t in labels.things(course) if t.owner == 'task1_entry']
    lab, = labels.labels(scene, [], (x, y - 40.0, 0.3), AHEAD_NORTH, CAM)
    assert not lab.good


def test_what_stands_in_front_hides(course):
    x, y = buoy(course, 'task1_entry')
    scene = [t for t in labels.things(course) if t.owner == 'task1_entry']
    eye = (x, y - 5.0, 0.3)

    def wall(cx, half):
        return [(np.array((cx, y - 2.0, 0.5)), np.eye(3), np.array((half, 0.1, 1.0)), '')]
    assert labels.labels(scene, wall(x, 1.0), eye, AHEAD_NORTH, CAM) == []
    whole, = labels.labels(scene, [], eye, AHEAD_NORTH, CAM)
    half, = labels.labels(scene, wall(x - 1.0, 1.0), eye, AHEAD_NORTH, CAM)
    assert half.box[0] == pytest.approx(640.0, abs=6.0)
    assert half.box[2] == pytest.approx(whole.box[2])


def test_windows_are_off_in_the_picture_and_seen_from_the_front_only(course):
    windows = [t for t in labels.things(course) if t.name.startswith('window_')]
    assert len(windows) == 6 and {t.name for t in windows} == {'window_off'}
    t = windows[0]
    n, mid = np.array(t.normal), t.points.mean(axis=0)
    for side, seen in ((1.0, 1), (-1.0, 0)):
        ahead = -side * n
        body = np.array([ahead, (-ahead[1], ahead[0], 0.0), (0.0, 0.0, 1.0)])
        assert len(labels.labels([t], [], mid + side * 3.0 * n, body, CAM)) == seen


def test_yolo_line():
    lab = labels.Label('x', (320.0, 180.0, 960.0, 540.0), True)
    assert labels.yolo_line(lab, 4, CAM) == '4 0.500000 0.500000 0.500000 0.500000'


def test_world_height_takes_the_earths_curve_off():
    assert labels.world_height(-203.0, 883.0, 0.744) == pytest.approx(0.68, abs=0.002)


def test_sideways_finds_the_shift():
    rng = np.random.default_rng(1)
    shore = np.convolve(rng.random(1500), np.ones(9) / 9.0, mode='valid')
    a, b = shore[100:1380], shore[93:1373]
    assert labels.sideways(a, b) == pytest.approx(7.0, abs=0.3)


@pytest.mark.parametrize('start', [0.02, 12.34])
def test_start_time(start):
    times = np.arange(0.0, 120.0, 0.02)
    yaws = np.cumsum(0.3 * np.sin(times ** 1.3 / 5.0)) * 0.02
    k = start + np.arange(600) * 0.1
    moved = CAM.fx * np.diff(np.interp(k, times, yaws))
    moved += np.random.default_rng(2).normal(0.0, 2.0, len(moved))
    found, fit = labels.start_time(moved, 0.1, times, yaws)
    assert found == pytest.approx(start, abs=0.04) and fit > 0.8


def test_smear_keeps_the_labelled_objects():
    picture = np.full((40, 60, 3), 100, np.uint8)
    picture[10:20, 10:30] = 255
    labels.smear(picture, (10, 10, 29, 19), [(20, 10, 40, 19)])
    assert (picture[10:20, 10:18] == 100).all() and (picture[12:18, 21:29] == 255).all()
    assert math.isclose(picture[0, 0, 0], 100)
