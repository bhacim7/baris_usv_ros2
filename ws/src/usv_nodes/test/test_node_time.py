"""The nodes' time goes on evenly whatever happens to the computer's clock."""

import types

import pytest
from rclpy.clock import ClockType
from usv_nodes.node_time import NodeTime


class Clock:
    """The computer's (or Gazebo's) clock, set by hand."""

    def __init__(self, seconds):
        self.seconds = seconds

    def now(self):
        return types.SimpleNamespace(nanoseconds=int(self.seconds * 1e9))


def node(clock, simulated):
    return types.SimpleNamespace(
        get_clock=lambda: clock,
        get_parameter=lambda name: types.SimpleNamespace(value=simulated))


def test_on_the_boat_a_clock_that_jumps_moves_nothing():
    wall = Clock(1798629012.0)
    t = NodeTime(node(wall, False))
    assert t.clock.clock_type == ClockType.STEADY_TIME
    before = t.now()
    assert t.of(wall.seconds - 0.2) == pytest.approx(before - 0.2, abs=0.05)
    for jump in (145.0, -3600.0):
        wall.seconds += jump
        assert t.now() - before < 1.0
        assert t.of(wall.seconds - 0.2) == pytest.approx(t.now() - 0.2, abs=0.05)


def test_in_the_simulation_it_is_gazebos():
    sim = Clock(12.5)
    t = NodeTime(node(sim, True))
    assert t.clock is sim and t.now() == 12.5 and t.of(12.3) == 12.3
