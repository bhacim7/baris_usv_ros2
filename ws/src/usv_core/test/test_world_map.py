"""
usv_core.world_map (the persistent map) and detection.measure_boxes (what feeds it).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_world_map.py -v
"""

import math

import pytest
from usv_core.classes import ROBOBOAT
from usv_core.detection import intrinsics_from_hfov, measure_boxes
from usv_core.world_map import enu, latlon, MapConfig, MapFrame, WorldMap

O_LAT, O_LON = 27.3757, -82.4530          # somewhere in Nathan Benderson Park


def sighting(cls, east, north, dist=5.0, ok=True):
    lat, lon = latlon(east, north, O_LAT, O_LON)
    return {'class_name': cls, 'position_ok': ok, 'distance_m': dist, 'lat': lat, 'lon': lon}


def fresh_map(**cfg):
    m = WorldMap(MapConfig(**cfg))
    m.set_origin(O_LAT, O_LON)
    return m


def test_enu_and_latlon_are_inverse():
    lat, lon = latlon(12.5, -40.0, O_LAT, O_LON)
    e, n = enu(lat, lon, O_LAT, O_LON)
    assert (e, n) == (pytest.approx(12.5, abs=1e-6), pytest.approx(-40.0, abs=1e-6))


def test_repeated_sightings_make_one_landmark():
    m = fresh_map()
    for k in range(5):
        m.add(sighting('buoy_red', 10.0 + 0.2 * (k % 2), 3.0), now=k)
    (lm,) = m.snapshot()
    assert lm['kind'] == 'buoy_red' and lm['sightings'] == 5 and lm['confirmed']
    assert lm['east'] == pytest.approx(10.08, abs=1e-6)
    assert lm['first_seen'] == 0 and lm['last_seen'] == 4


def test_close_sightings_outweigh_far_ones():
    m = fresh_map(max_range_m=15.0)
    m.add(sighting('buoy_black', 0.0, 0.0, dist=2.0), now=0)     # sigma 0.5
    m.add(sighting('buoy_black', 1.0, 0.0, dist=12.0), now=1)    # sigma 1.5, 9x less weight
    (lm,) = m.snapshot()
    assert lm['east'] == pytest.approx(0.1)
    assert lm['closest'] == 2.0


def test_far_or_unmeasured_sightings_are_not_mapped():
    m = fresh_map()
    assert m.add(sighting('buoy_red', 0.0, 0.0, dist=14.0), now=0) is None
    assert m.add(sighting('buoy_red', 0.0, 0.0, dist=float('nan')), now=0) is None
    assert m.add(sighting('buoy_red', 0.0, 0.0, ok=False), now=0) is None
    assert m.snapshot() == []


def test_neighbours_of_the_same_kind_stay_apart():
    m = fresh_map()
    for k in range(3):
        m.add(sighting('indicator_red', 0.0, 0.0), now=k)
        m.add(sighting('indicator_green', 2.03, 0.0), now=k)    # next dock slip
    assert len(m.snapshot()) == 2


def test_different_kinds_never_merge():
    m = fresh_map()
    m.add(sighting('buoy_red', 0.0, 0.0), now=0)
    m.add(sighting('buoy_green', 0.3, 0.0), now=0)
    assert sorted(lm['kind'] for lm in m.snapshot()) == ['buoy_green', 'buoy_red']


def test_indicator_keeps_its_place_when_its_colour_changes():
    m = fresh_map(color_window=5)
    for k in range(5):
        m.add(sighting('indicator_red', 4.0, 4.0), now=k)
    assert m.snapshot()[0]['color'] == 'red'
    for k in range(5):                               # changed before the next run
        m.add(sighting('indicator_green', 4.0, 4.0), now=10 + k)
    (lm,) = m.snapshot()
    assert lm['kind'] == 'indicator' and lm['color'] == 'green' and lm['sightings'] == 10


def test_flashing_beacon_keeps_its_colour():
    """Check red and green flashing 1 s on, 1 s off: the dark frames do not make it 'off'."""
    m = fresh_map()
    for k in range(40):                          # 4 s at 10 frames a second
        t = k * 0.1
        cls = 'beacon_green' if t % 2.0 < 1.0 else 'beacon_off'
        m.add(sighting(cls, 5.0, 2.0), now=t)
    (lm,) = m.snapshot()
    assert lm['kind'] == 'beacon' and lm['color'] == 'green'


def test_beacon_colour_change_shows_within_the_window():
    m = fresh_map()
    for k in range(30):
        m.add(sighting('beacon_green', 5.0, 2.0), now=k * 0.1)
    m.add(sighting('beacon_red', 5.0, 2.0), now=3.0)       # one frame: still green
    assert m.snapshot()[0]['color'] == 'green'
    for k in range(1, 31):                                 # 3 s of red
        m.add(sighting('beacon_red', 5.0, 2.0), now=3.0 + k * 0.1)
    assert m.snapshot()[0]['color'] == 'red'


def test_beacon_off_only_when_never_lit_in_the_window():
    m = fresh_map()
    for k in range(10):
        m.add(sighting('beacon_blue', 5.0, 2.0), now=k * 0.1)
    for k in range(1, 31):
        m.add(sighting('beacon_off', 5.0, 2.0), now=1.0 + k * 0.1)
    (lm,) = m.snapshot()
    assert lm['color'] == 'off' and lm['sightings'] == 40


def watch(m, start, seconds, color_at, rate=30.0, every_wrong=0):
    """Add sightings of one beacon; color_at(t) its light, now and then a wrong class."""
    for k in range(int(seconds * rate)):
        t = start + k / rate
        color = color_at(t)
        if every_wrong and k % every_wrong == every_wrong - 1:
            color = 'red' if color != 'red' else 'green'
        m.add(sighting(f'beacon_{color}', 5.0, 2.0), now=t)
    return m.snapshot()[0]['color']


def flash(color, phase=0.0):
    return lambda t: color if (t + phase) % 2.0 < 1.0 else 'off'


@pytest.mark.parametrize('phase', [0.0, 0.3, 0.7, 1.0, 1.4, 1.9])
def test_entry_flashes_exit_is_steady(phase):
    for wrong in (0, 40):                        # 40: one frame in 40 with a wrong class
        assert watch(fresh_map(), 0.0, 3.0, flash('blue', phase),
                     every_wrong=wrong) == 'blue_flashing'
        assert watch(fresh_map(), 0.0, 3.0, lambda t: 'blue', every_wrong=wrong) == \
            'blue_steady'
        assert watch(fresh_map(), 0.0, 3.0, flash('red', phase), every_wrong=wrong) == 'red'
        assert watch(fresh_map(), 0.0, 3.0, lambda t: 'off', every_wrong=wrong) == 'off'


def test_beacon_is_unknown_until_watched():
    # The dark half of a flash is not 'off', the light half not yet 'steady'
    assert watch(fresh_map(), 1.0, 0.9, flash('green')) == ''
    assert watch(fresh_map(), 0.0, 0.9, flash('blue')) == 'blue'
    assert watch(fresh_map(), 0.0, 0.3, flash('green')) == 'green'


def test_a_glimpse_in_the_dark_does_not_turn_a_beacon_off():
    m = fresh_map()
    assert watch(m, 0.0, 3.0, flash('red')) == 'red'
    assert watch(m, 61.0, 0.9, flash('red')) == 'red'       # a minute later, dark half only
    m = fresh_map()
    assert watch(m, 0.0, 3.0, lambda t: 'blue') == 'blue_steady'
    assert watch(m, 60.0, 0.5, lambda t: 'blue') == 'blue_steady'


def test_the_exit_moving_is_not_flashing():
    old, new = fresh_map(), fresh_map()          # it moves at t = 3 s
    assert watch(old, 0.0, 3.0, lambda t: 'blue') == 'blue_steady'
    assert watch(new, 0.0, 3.0, lambda t: 'off') == 'off'
    for k in range(30):
        was = watch(old, 3.0 + 0.1 * k, 0.1, lambda t: 'off')
        now = watch(new, 3.0 + 0.1 * k, 0.1, lambda t: 'blue')
        assert 'blue_flashing' not in (was, now)
    assert (was, now) == ('off', 'blue_steady')


def test_a_swap_shows_soon():
    m = fresh_map()
    assert watch(m, 0.0, 4.0, flash('green')) == 'green'
    assert watch(m, 4.0, 1.0, flash('red')) == 'red'


def test_confirmation_needs_enough_sightings():
    m = fresh_map(confirm_sightings=3)
    m.add(sighting('triangle', 0.0, 0.0), now=0)
    m.add(sighting('triangle', 0.0, 0.0), now=1)
    assert not m.snapshot()[0]['confirmed']
    m.add(sighting('triangle', 0.0, 0.0), now=2)
    assert m.snapshot()[0]['confirmed']


def test_origin_is_the_first_fix_only():
    m = WorldMap()
    m.set_origin(0.0, 0.0)                           # no fix yet: ignored
    assert m.origin is None
    m.set_origin(O_LAT, O_LON)
    m.set_origin(O_LAT + 1.0, O_LON)
    assert m.origin == (O_LAT, O_LON)


# ---------------------------------------------------------------- measure_boxes
FX, CX = intrinsics_from_hfov(1280, 110.0)


def test_measure_boxes_gives_bearing_distance_and_position():
    depth = (lambda u, v: 5.0)
    (d,) = measure_boxes([(630, 300, 650, 340, ROBOBOAT.index('buoy_red'))], depth, 1280, 720,
                         CX, FX, 90.0, O_LAT, O_LON, ROBOBOAT)
    assert d['class_name'] == 'buoy_red' and d['position_ok']
    assert d['distance_m'] == 5.0 and d['bearing_deg'] == pytest.approx(90.0)
    e, n = enu(d['lat'], d['lon'], O_LAT, O_LON)
    assert e == pytest.approx(5.0, abs=0.05) and abs(n) < 0.05      # 5 m due east


def test_measure_boxes_keeps_what_it_cannot_place():
    no_depth = (lambda u, v: float('nan'))
    (d,) = measure_boxes([(600, 300, 640, 340, 0)], no_depth, 1280, 720, CX, FX, 0.0,
                         O_LAT, O_LON, ROBOBOAT)
    assert not d['position_ok'] and math.isnan(d['distance_m']) and math.isnan(d['lat'])
    (d,) = measure_boxes([(600, 300, 640, 340, 0)], lambda u, v: 5.0, 1280, 720, CX, FX,
                         None, O_LAT, O_LON, ROBOBOAT)
    assert not d['position_ok'] and math.isnan(d['bearing_deg'])


def test_measure_boxes_true_distance_corrects_off_axis_depth():
    """Turn a 5 m depth 45 deg right of the image centre into 5 * sqrt(2) m (D2)."""
    cx = int(CX + FX)                              # tan(45 deg) = 1
    box = [(cx - 10, 300, cx + 10, 340, 0)]
    (legacy,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 0.0, O_LAT, O_LON,
                              ROBOBOAT)
    (fixed,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 0.0, O_LAT, O_LON,
                             ROBOBOAT, true_distance=True)
    assert legacy['distance_m'] == 5.0 and legacy['depth_m'] == 5.0
    assert fixed['depth_m'] == 5.0
    assert fixed['distance_m'] == pytest.approx(5.0 * math.sqrt(2.0), rel=2e-3)
    assert fixed['bearing_deg'] == pytest.approx(45.0, abs=0.1)
    e, n = enu(fixed['lat'], fixed['lon'], O_LAT, O_LON)
    assert e == pytest.approx(5.0, abs=0.05) and n == pytest.approx(5.0, abs=0.05)


def test_measure_boxes_places_from_the_camera():
    """Place from the camera, 0.89 m ahead and 0.06 m left of the antenna, heading east (D1)."""
    box = [(630, 300, 650, 340, 0)]                # image centre
    (d,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 90.0, O_LAT, O_LON,
                         ROBOBOAT, camera_offset=(0.89, 0.06))
    e, n = enu(d['lat'], d['lon'], O_LAT, O_LON)
    assert e == pytest.approx(5.89, abs=0.02)     # 0.89 ahead + 5 m
    assert n == pytest.approx(0.06, abs=0.02)     # left of east-pointing = north
    (zero,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 90.0, O_LAT, O_LON,
                            ROBOBOAT, camera_offset=(0.0, 0.0))
    (legacy,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 90.0, O_LAT, O_LON,
                              ROBOBOAT)
    assert (zero['lat'], zero['lon']) == (legacy['lat'], legacy['lon'])


# ---------------------------------------------------------------- D4, D5 (phase 6 R1.7)
def test_turning_sightings_weigh_less():
    """D4: a sighting taken at 40 deg/s pulls the landmark less than a steady one."""
    m = fresh_map(heading_lag_s=0.3)
    m.add(sighting('buoy_red', 0.0, 0.0, dist=8.0), 0.0)
    m.add(sighting('buoy_red', 1.0, 0.0, dist=8.0), 0.1, yaw_rate_dps=40.0)
    (lm,) = m.landmarks
    assert 0.0 < lm.east < 0.3
    plain = fresh_map()
    plain.add(sighting('buoy_red', 0.0, 0.0, dist=8.0), 0.0)
    plain.add(sighting('buoy_red', 1.0, 0.0, dist=8.0), 0.1, yaw_rate_dps=40.0)
    assert plain.landmarks[0].east == pytest.approx(0.5)


def test_no_new_landmark_while_turning_fast():
    """D4: in a fast turn a sighting may join a landmark but not start one."""
    m = fresh_map(new_landmark_max_turn_dps=20.0)
    assert m.add(sighting('buoy_red', 0.0, 0.0), 0.0, yaw_rate_dps=30.0) is None
    assert m.add(sighting('buoy_red', 0.0, 0.0), 0.1, yaw_rate_dps=10.0) is not None
    assert m.add(sighting('buoy_red', 0.5, 0.0), 0.2, yaw_rate_dps=30.0) is not None
    assert len(m.landmarks) == 1 and m.landmarks[0].sightings == 2


def test_wrong_class_on_top_of_a_buoy_is_not_confirmed():
    """D5: a few digit_1 labels on a red buoy, never in the same frame as it: not confirmed."""
    m = fresh_map(confusion_ratio=5.0)
    for k in range(30):
        frame = [sighting('buoy_red', 0.0, 0.0)] if k % 10 else [sighting('digit_1', 0.1, 0.0)]
        m.add_frame(frame, k * 0.1)
    by_kind = {lm['kind']: lm for lm in m.snapshot()}
    assert by_kind['buoy_red']['confirmed']
    assert by_kind['digit_1']['sightings'] == 3 and not by_kind['digit_1']['confirmed']
    off = fresh_map()
    for k in range(30):
        frame = [sighting('buoy_red', 0.0, 0.0)] if k % 10 else [sighting('digit_1', 0.1, 0.0)]
        off.add_frame(frame, k * 0.1)
    assert all(lm['confirmed'] for lm in off.snapshot())


def test_one_frame_together_does_not_make_a_wrong_label_real():
    """D5: once in the same frame as the red (another buoy's wrong label): still suspect."""
    m = fresh_map(confusion_ratio=5.0)
    for k in range(30):
        frame = [sighting('buoy_red', 0.0, 0.0)] if k % 10 else [sighting('digit_1', 0.1, 0.0)]
        m.add_frame(frame, k * 0.1)
    m.add_frame([sighting('buoy_red', 0.0, 0.0), sighting('digit_1', 0.1, 0.0)], 3.0)
    by_kind = {lm['kind']: lm for lm in m.snapshot()}
    assert by_kind['digit_1']['sightings'] == 4 and not by_kind['digit_1']['confirmed']


def test_real_neighbour_of_another_kind_is_confirmed():
    """D5: a black buoy 0.6 m from a red one, both boxes in the same frames, is kept."""
    m = fresh_map(confusion_ratio=5.0)
    for k in range(30):
        frame = [sighting('buoy_red', 0.0, 0.0)]
        if k % 10 == 0:                     # the black one is seen less often, with the red
            frame.append(sighting('buoy_black', 0.6, 0.0))
        m.add_frame(frame, k * 0.1)
    by_kind = {lm['kind']: lm for lm in m.snapshot()}
    assert by_kind['buoy_black']['sightings'] == 3 and by_kind['buoy_black']['confirmed']


def test_wrong_label_between_two_buoys_is_not_confirmed():
    """
    D5: a 'pole_green' between a red and a black 0.6 m apart, fed by wrong labels of both.

    It is seen in frames with each of them, but they have 30 times its sightings.
    """
    m = fresh_map(confusion_ratio=5.0, confusion_radius_m=1.5)
    for k in range(300):
        red, black = sighting('buoy_red', 0.0, 0.0), sighting('buoy_black', 0.6, 0.0)
        if k % 100 == 10:
            black = sighting('pole_green', 0.3, 0.0)        # the black boxed as a pole
        elif k % 100 == 60:
            red = sighting('pole_green', 0.3, 0.0)          # the red boxed as a pole
        m.add_frame([red, black], k * 0.1)
    by_kind = {lm['kind']: lm for lm in m.snapshot()}
    assert by_kind['buoy_red']['confirmed'] and by_kind['buoy_black']['confirmed']
    assert by_kind['pole_green']['sightings'] == 6 and not by_kind['pole_green']['confirmed']


def drifted_copy(m):
    """
    Map a red buoy at 0, then 1.6 m east (a new copy), then back to 1.2 m.

    Once a frame has a box at both places (a wrong class on something beside it): one
    frame together does not make two buoys.
    """
    for k in range(20):
        m.add_frame([sighting('buoy_red', 0.0, 0.0)], k * 0.1)
    for k in range(5):
        m.add_frame([sighting('buoy_red', 1.6, 0.0)], 2.0 + k * 0.1)
    m.add_frame([sighting('buoy_red', 0.0, 0.0), sighting('buoy_red', 1.6, 0.0)], 2.5)
    for k in range(10):
        m.add_frame([sighting('buoy_red', 1.2, 0.0)], 3.0 + k * 0.1)


def test_a_copy_from_the_gps_drift_is_folded_in():
    """D7: once the drift has brought the copy back within 1.5 m, the two are one."""
    m = fresh_map(copy_merge_radius_m=2.0)
    drifted_copy(m)
    (lm,) = m.snapshot()
    assert lm['sightings'] == 37 and m.copies_merged >= 1
    assert 0.0 < lm['east'] < 1.2                 # weighted mean, more of the 20 at 0
    off = fresh_map()
    drifted_copy(off)
    assert len(off.snapshot()) == 2


def test_two_real_buoys_seen_together_are_not_folded():
    """D7: two black buoys 1.7 m apart, in the same frames, stay two as they drift closer."""
    m = fresh_map(copy_merge_radius_m=2.0)
    for k in range(10):
        m.add_frame([sighting('buoy_black', 0.0, 0.0), sighting('buoy_black', 1.7, 0.0)],
                    k * 0.1)
    for k in range(10):                           # the second one seen alone, nearer
        m.add_frame([sighting('buoy_black', 1.3, 0.0)], 1.0 + k * 0.1)
    blacks = m.snapshot()
    assert len(blacks) == 2 and m.copies_merged == 0
    assert math.hypot(blacks[0]['east'] - blacks[1]['east'], 0.0) <= 1.5


def test_measure_boxes_adds_the_class_radius():
    """D6: the ZED sees the front of a yellow A-2 buoy; its centre is 0.184 m farther."""
    box = [(630, 300, 650, 340, ROBOBOAT.index('buoy_yellow'))]
    (d,) = measure_boxes(box, lambda u, v: 5.0, 1280, 720, CX, FX, 0.0, O_LAT, O_LON,
                         ROBOBOAT, add_radius=True)
    assert d['depth_m'] == 5.0 and d['distance_m'] == pytest.approx(5.184)
    flat = [(630, 300, 650, 340, ROBOBOAT.index('digit_2'))]
    (d,) = measure_boxes(flat, lambda u, v: 5.0, 1280, 720, CX, FX, 0.0, O_LAT, O_LON,
                         ROBOBOAT, add_radius=True)
    assert d['distance_m'] == 5.0


def test_a_known_flash_survives_a_look_that_cannot_tell():
    m = fresh_map()
    assert watch(m, 0.0, 3.0, flash('blue')) == 'blue_flashing'
    for k in range(30):                          # a light that shows only its bright half
        m.add(sighting('beacon_blue', 5.0, 2.0), now=20.0 + 2.0 * k)
    assert m.snapshot()[0]['color'] == 'blue_flashing'


# ---------------------------------------------------------------- D8 (R3.5)
FIELD = [('beacon_red', 6.0, 2.0), ('beacon_green', 8.5, 5.5), ('beacon_off', 3.0, 7.0)]


def frame(off, items=FIELD):
    return [sighting(cls, e + off[0], n + off[1]) for cls, e, n in items]


def drifting(tau, gone=(2.0, -1.8)):
    """Map FIELD, then again with the GPS drifted to `gone` over 20 s."""
    m = fresh_map(drift_tau_s=tau, copy_merge_radius_m=2.0)
    for k in range(90):
        m.add_frame(frame((0.0, 0.0)), k / 30.0)
    for k in range(900):
        f = min(1.0, k / 600.0)
        m.add_frame(frame((f * gone[0], f * gone[1])), 3.0 + k / 30.0)
    return m


def test_drift_is_taken_off():
    m = drifting(1.0)
    assert len(m.landmarks) == 3
    assert m.drift == pytest.approx((2.0, -1.8), abs=0.25)
    for (cls, e, n), lm in zip(FIELD, sorted(m.landmarks, key=lambda lm: lm.landmark_id)):
        assert math.hypot(lm.east - e, lm.north - n) < 0.3
        assert cls.endswith(lm.color)
    plain = drifting(0.0)                        # without it: copies or dragged landmarks
    assert len(plain.landmarks) > 3 or max(
        math.hypot(lm.east - e, lm.north - n)
        for (_, e, n), lm in zip(FIELD, plain.landmarks)) > 0.8


def test_a_jump_of_the_drift_out_of_view_does_not_swap_colours():
    """Keep a red beside a green apart when both come back 2.6 m off (sp2_l7)."""
    near = [('beacon_red', 6.0, 2.0), ('beacon_green', 6.0, 5.0)]
    m = fresh_map(drift_tau_s=1.0, copy_merge_radius_m=2.0)
    for k in range(90):
        m.add_frame(frame((0.0, 0.0), near), k / 30.0)
    for k in range(150):                         # the red now where the green was mapped
        m.add_frame(frame((0.0, 2.6), near), 60.0 + k / 30.0)
    colors = {round(lm.north): lm.color for lm in m.landmarks if m.confirmed(lm)}
    assert colors == {2: 'red', 5: 'green'}
    assert m.drift[1] == pytest.approx(2.6, abs=0.2)


def test_one_box_far_off_is_not_the_drift():
    m = fresh_map(drift_tau_s=1.0)
    for k in range(60):
        m.add_frame(frame((0.0, 0.0), FIELD[:1]), k / 30.0)
    for k in range(60):                          # another red 2.5 m beside it
        m.add_frame([sighting('beacon_red', 8.5, 2.0)], 10.0 + k / 30.0)
    assert m.drift == pytest.approx((0.0, 0.0), abs=1e-6) and len(m.landmarks) == 2


def test_no_drift_taken_off_in_a_fast_turn():
    m = fresh_map(drift_tau_s=1.0, new_landmark_max_turn_dps=20.0)
    for k in range(60):
        m.add_frame(frame((0.0, 0.0)), k / 30.0)
    for k in range(60):
        m.add_frame(frame((1.0, 0.0)), 2.0 + k / 30.0, yaw_rate_dps=40.0)
    assert m.drift == pytest.approx((0.0, 0.0), abs=1e-6)


def test_an_unlit_window_with_a_few_wrong_classes_is_off():
    """Check a window seen 2.5 s unlit with one frame in 40 called blue stays 'off' (12-02)."""
    m = fresh_map()
    for k in range(75):
        cls = 'window_blue' if k % 40 == 39 else 'window_off'
        m.add(sighting(cls, 5.0, 2.0), now=k / 30.0)
    assert m.snapshot()[0]['color'] == 'off'
    for k in range(75):                          # now lit red
        m.add(sighting('window_red', 5.0, 2.0), now=3.0 + k / 30.0)
    assert m.snapshot()[0]['color'] == 'red'


def test_marina_indicators_2m_apart_are_not_folded_together():
    """D7 folds copies within 2 m; the dock's indicators stand 2.03 m apart (2026-12-02)."""
    m = fresh_map(copy_merge_radius_m=2.0, drift_tau_s=1.0)
    for k in range(60):                          # never in one frame together
        if k % 2:
            m.add_frame([sighting('indicator_red', -1.0, 0.0)], k / 30.0)
        else:
            m.add_frame([sighting('indicator_green', 0.9, 0.0)], k / 30.0)
    assert sorted(lm['color'] for lm in m.snapshot()) == ['green', 'red']


def test_a_broken_first_fix_is_no_origin():
    m = WorldMap(MapConfig())
    m.set_origin(float('nan'), float('nan'))
    assert m.origin is None
    m.set_origin(O_LAT, O_LON)
    assert m.origin == (O_LAT, O_LON)


def test_map_frame_survives_a_mapper_restart():
    frame = MapFrame()
    first = fresh_map()
    for k in range(5):
        first.add(sighting('buoy_red', 10.0, 3.0), now=k)
    seen = first.snapshot()
    assert frame.take(first.origin, seen) == seen and frame.restarts == 0
    # The mapper starts again 60 m north: a new origin, ids from 1, the same buoy
    second = WorldMap(MapConfig())
    second.set_origin(*latlon(0.0, 60.0, O_LAT, O_LON))
    for k in range(5):
        second.add(sighting('buoy_red', 10.0, 3.0), now=k)
    (raw,) = second.snapshot()
    assert raw['north'] == pytest.approx(-57.0, abs=0.01)
    (lm,) = frame.take(second.origin, second.snapshot())
    assert frame.restarts == 1 and frame.origin == first.origin
    assert (lm['east'], lm['north']) == (pytest.approx(10.0, abs=0.01),
                                         pytest.approx(3.0, abs=0.01))
    assert lm['id'] > seen[0]['id']
    (again,) = frame.take(second.origin, second.snapshot())
    assert again['id'] == lm['id'] and frame.restarts == 1
