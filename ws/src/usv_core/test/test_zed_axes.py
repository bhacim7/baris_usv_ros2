"""Tests for the ZED's IMU in the boat's axes (usv_core.zed_axes)."""

import math

import pytest
from usv_core.zed_axes import roll_pitch_deg, to_boat, up_from_orientation


def turned(axis, deg):
    """Return the orientation of a camera turned round one of its own axes."""
    s = math.sin(math.radians(deg) / 2)
    return tuple(s * a for a in axis) + (math.cos(math.radians(deg) / 2),)


def test_axes():
    assert to_boat((0, 0, 1)) == (1, 0, 0)          # ahead
    assert to_boat((1, 0, 0)) == (0, -1, 0)         # right = minus left
    assert to_boat((0, 1, 0)) == (0, 0, -1)         # down
    # Turning to port is + round up: - round the camera's down
    assert to_boat((0, -5, 0))[2] == 5


def test_level_as_measured():
    roll, pitch = roll_pitch_deg((0.0, -9.8, 0.2))
    assert roll == pytest.approx(0) and abs(pitch) < 1.5


@pytest.mark.parametrize('deg', [-20, 5, 30])
def test_roll_and_pitch_signs(deg):
    # + round the camera's ahead: its right goes down, starboard down
    assert roll_pitch_deg(up_from_orientation(turned((0, 0, 1), deg))) == \
        pytest.approx((deg, 0), abs=1e-6)
    # + round the camera's right: it looks up, bow up
    assert roll_pitch_deg(up_from_orientation(turned((1, 0, 0), deg))) == \
        pytest.approx((0, -deg), abs=1e-6)


def test_heading_does_not_matter():
    assert roll_pitch_deg(up_from_orientation(turned((0, 1, 0), 70))) == \
        pytest.approx((0, 0), abs=1e-6)
