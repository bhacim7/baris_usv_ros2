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


def test_motors_wait_for_the_relay_and_its_settling():
    names = ('rear_left', 'rear_right', 'front_left', 'front_right', 'steer')
    ask = dict.fromkeys(names, 1600)

    def outputs(**k):
        return fc.Outputs({n: i + 1 for i, n in enumerate(names)}, settle_s=10.0, **k)
    held, free = [(1, 1500), (2, 1500), (3, 1500), (4, 1500), (5, 1600)], \
        [(i, 1600) for i in range(1, 6)]
    o = outputs(wait_for_relay=True)
    assert not o.relay(0, 0.0)
    assert o.command(ask, 0.0, force=True) == held                # off: only the steering
    assert o.relay(1, 5.0) and not o.relay(1, 6.0)
    assert not o.relay(None, 7.0)                                 # not known: no change
    assert o.command(ask, 14.9, force=True) == held
    assert o.command(ask, 15.0, force=True) == free
    o.relay(0, 20.0)
    assert o.command(ask, 20.0, force=True) == held               # and again after the next
    assert o.relay(1, 21.0) and o.command(ask, 30.0, force=True) == held
    o = outputs(wait_for_relay=True)                              # restarted on the way
    assert o.command(ask, 0.0, force=True) == free
    assert not o.relay(1, 0.1) and o.command(ask, 0.2, force=True) == free
    o = outputs()                                                 # the channel test
    o.relay(0, 0.0)
    assert o.command(ask, 0.0, force=True) == free
    assert o.relay(1, 1.0) and o.command(ask, 2.0, force=True) == held


def test_in_manual_the_transmitter_gets_the_channels():
    neutral = [(6, 1500), (3, 1500), (7, 1500)]
    o = fc.Outputs(CHANNELS, settle_s=10.0, wait_for_relay=True, release_s=1.0)
    o.relay(1, 0.0)
    assert (6, 1700) in o.command(values(1700), 0.0)
    o.manual(True)
    assert o.command(values(1700), 0.04) == neutral               # at once, whatever is asked
    assert o.command(values(1500), 0.60) == neutral               # and once more
    assert not o.released
    assert o.command(values(1500), 1.10) == [] and o.released     # hands off
    assert o.command(values(1500), 9.0) == [] and o.tick(9.02) == []
    o.manual(False)
    assert o.command(values(1501), 9.1) == [(6, 1501), (3, 1500), (7, 1500)]
    assert not o.released                                         # AUTO takes them all back


def test_in_manual_the_motors_still_wait_for_the_relay():
    motors = [(6, 1500), (3, 1500)]
    o = fc.Outputs(CHANNELS, settle_s=10.0, wait_for_relay=True, release_s=1.0)
    o.manual(True)
    o.relay(0, 0.0)
    o.command(values(1500), 0.0)
    assert o.command(values(1500), 1.5) == motors                 # off: 1500, not the steering
    assert o.relay(1, 2.0)
    assert o.command(values(1500), 11.9) == motors                # settling
    assert o.command(values(1500), 12.5) == [] and o.released


def test_a_silent_navigator_leaves_the_boat_to_the_transmitter():
    o = fc.Outputs(CHANNELS, release_s=1.0)
    o.command(values(1700), 0.0)
    assert o.tick(0.4) == []
    assert len(o.tick(0.6)) == 3 and not o.released               # 1500 first
    assert o.tick(1.7) == [] and o.released
    o = fc.Outputs(CHANNELS)                                      # not asked for: as before
    o.manual(True)
    assert (6, 1700) in o.command(values(1700), 0.0)
    o.tick(0.6)
    assert len(o.tick(5.0)) == 3 and not o.released
