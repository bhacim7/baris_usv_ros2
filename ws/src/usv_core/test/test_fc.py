"""Tests for the flight controller's side without the link (usv_core.fc)."""

import math

import pytest
from usv_core import fc

CHANNELS = {'rear_left': 6, 'rear_right': 3, 'steer': 7}


def values(left, right=1500, steer=1500):
    return {'rear_left': left, 'rear_right': right, 'steer': steer}


def test_nothing_heard_yet_is_neutral_and_refreshed():
    out = fc.Outputs(CHANNELS)
    assert sorted(out.tick(0.0)) == [(3, 1500), (6, 1500), (7, 1500)]
    assert out.tick(0.1) == []
    assert len(out.tick(0.55)) == 3


def test_a_command_goes_out_and_then_only_what_changed():
    out = fc.Outputs(CHANNELS)
    out.tick(0.0)
    assert out.command(values(1600), 0.1) == [(6, 1600)]
    assert out.command(values(1601), 0.14) == []
    assert out.command(values(1601), 0.18, force=True) == [(6, 1601), (3, 1500), (7, 1500)]


def test_silence_puts_everything_to_neutral_at_once():
    out = fc.Outputs(CHANNELS, timeout_s=0.5)
    out.command(values(1700, 1700, 1800), 1.0)
    assert out.tick(1.4) == [] and not out.silent
    assert sorted(out.tick(1.52)) == [(3, 1500), (6, 1500), (7, 1500)] and out.silent
    assert out.tick(1.54) == []
    assert (6, 1700) in out.command(values(1700), 1.6)


@pytest.mark.parametrize('bad', [0, 999, 2001, 65535])
def test_what_is_no_pwm_is_not_sent_and_does_not_count_as_heard(bad):
    out = fc.Outputs(CHANNELS)
    out.command(values(1600), 0.0)
    with pytest.raises(ValueError):
        out.command(values(bad), 0.4)
    assert (6, 1500) in out.tick(0.6)


def test_two_outputs_on_one_channel_are_refused():
    with pytest.raises(ValueError):
        fc.Outputs({'rear_left': 3, 'rear_right': 3})


def test_fields():
    assert [fc.gps_status(t) for t in (0, 1, 2, 3, 4, 5, 6, 8)] == [-1, -1, -1, 0, 1, 2, 2, -1]
    assert fc.position(273700001, -824500000, 5000) == (27.3700001, -82.45, 5.0)
    assert fc.heading_deg(65535) is None and fc.heading_deg(36000) == 0.0
    assert fc.ground_speed(math.nan) is None and fc.ground_speed(1.5) == 1.5
    assert fc.relay_state(1, 1) == 1 and fc.relay_state(1, 0) == 0
    assert fc.relay_state(0, 1) is None and fc.relay_state(3, 2, 1) == 1
