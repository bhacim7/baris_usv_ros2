"""Port check for usv_core.heading against the frozen legacy copies."""

import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'legacy'))

import pytest  # noqa: E402
from usv_core.heading import (  # noqa: E402
    current_heading,
    HeadingFilter, LEGACY_DECLINATION_DEG, select_heading, zed_heading)
from utils import navigasyon as legacy_nav  # noqa: E402
from utils.headingFilter import KalmanFilter as LegacyFilter  # noqa: E402


def raw_heading_stream(seed, n=3000):
    """Magnetometer-like headings: slow turns through north, noise, occasional jumps."""
    rng = random.Random(seed)
    h = rng.uniform(0, 360)
    out = []
    for _ in range(n):
        h = (h + rng.gauss(0.0, 1.5)) % 360          # turning, crossing 0/360 now and then
        sample = (h + rng.gauss(0.0, 3.0)) % 360     # magnetometer noise
        if rng.random() < 0.01:
            sample = rng.uniform(0, 360)             # disturbance spike
        out.append(sample)
    return out


@pytest.mark.parametrize('seed', range(5))
def test_filter_matches_legacy_bit_for_bit(seed):
    ours = HeadingFilter(1e-3, 1e-1)
    theirs = LegacyFilter(process_variance=1e-3, measurement_variance=1e-1)
    for raw in raw_heading_stream(seed):
        assert ours.update(raw) == theirs.update(raw)


def test_filter_crosses_north_the_short_way():
    f = HeadingFilter()
    f.update(355.0)
    for _ in range(200):
        out = f.update(5.0)
        assert out >= 355.0 - 1e-9 or out <= 5.0 + 1e-9    # never swings through 180
    assert out == pytest.approx(5.0, abs=0.5)


def test_zed_heading_is_filter_then_declination():
    # camera_process: zed_heading = magnetic_filter.update(raw); (zed_heading + 6) % 360
    legacy = LegacyFilter(process_variance=1e-3, measurement_variance=1e-1)
    ours = HeadingFilter()
    for raw in raw_heading_stream(11, 500):
        expected = (legacy.update(raw) + 6) % 360
        assert zed_heading(ours, raw) == expected
    assert LEGACY_DECLINATION_DEG == 6.0


@pytest.mark.parametrize('fps', (30, 25, 21, 15, 10))
def test_the_lag_is_the_same_at_any_frame_rate(fps):
    f, h, behind = HeadingFilter(), 350.0, None
    for _ in range(5 * fps):
        zed_heading(f, h, 0.0, 1.0 / fps)
    for _ in range(8 * fps):                              # 20 deg/s, through north
        h = (h + 20.0 / fps) % 360.0
        behind = (h - zed_heading(f, h, 0.0, 1.0 / fps) + 180.0) % 360.0 - 180.0
    assert behind / 20.0 == pytest.approx(0.30, abs=0.04)      # field_places counts on 0.35


def test_at_30_a_second_the_time_changes_nothing():
    ours, legacy = HeadingFilter(), LegacyFilter(process_variance=1e-3,
                                                 measurement_variance=1e-1)
    for raw in raw_heading_stream(3, 1000):
        assert zed_heading(ours, raw, 0.0, 1.0 / 30.0) == pytest.approx(
            legacy.update(raw), abs=1e-6)


def test_a_long_gap_does_not_stop_the_filter():
    f = HeadingFilter()
    zed_heading(f, 100.0, 0.0)
    assert 160.0 < zed_heading(f, 180.0, 0.0, 30.0) < 180.0
    assert zed_heading(f, 180.0, 0.0, 0.0) <= 180.0            # twice at the same time


def test_declination_is_a_parameter():
    assert zed_heading(HeadingFilter(), 10.0, declination_deg=-6.0) == pytest.approx(4.0)
    assert zed_heading(HeadingFilter(), 3.0, declination_deg=-6.0) == pytest.approx(357.0)


def legacy_select(heading_source, zed, fc_hdg):
    """nav_process lines 465-471, verbatim apart from the variable names."""
    if heading_source == 'FC' and fc_hdg is not None:
        magnetic_heading = fc_hdg
    elif heading_source == 'FUSED' and fc_hdg is not None:
        diff = legacy_nav.signed_angle_difference(zed, fc_hdg)
        magnetic_heading = (zed + (diff * 0.5)) % 360
    else:
        magnetic_heading = zed
    return magnetic_heading


@pytest.mark.parametrize('source', ['ZED', 'FC', 'FUSED', 'something else'])
def test_select_heading_matches_legacy(source):
    rng = random.Random(3)
    for _ in range(2000):
        zed = rng.uniform(0, 360)
        fc = None if rng.random() < 0.1 else rng.uniform(0, 360)
        assert select_heading(source, zed, fc) == legacy_select(source, zed, fc)


def test_fused_averages_across_north():
    assert select_heading('FUSED', 350.0, 10.0) == pytest.approx(0.0)


def test_no_heading_when_its_source_is_silent():
    assert current_heading('ZED', None, 90.0) is None        # legacy: 0.0 = north
    assert current_heading('FUSED', None, 90.0) is None
    assert current_heading('FC', None, None) is None
    assert current_heading('FC', None, 90.0) == 90.0
    for source in ('ZED', 'FC', 'FUSED'):
        for fc in (None, 120.0):
            assert current_heading(source, 100.0, fc) == select_heading(source, 100.0, fc)
