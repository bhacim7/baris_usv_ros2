"""
usv_core.side_path: paths keeping red to starboard and green to port, and the referee.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_side_path.py -v
"""

import math

import pytest
from usv_core import side_path
from usv_core.side_path import Planner, Referee

RED, GREEN, OFF, ENTRY, EXIT = 'red', 'green', 'off', 'entry', 'exit'

# The Primer's course layout, as courses/roboboat_2027.yaml has it
PRIMER = [((-138.27, 39.59), ENTRY), ((-111.31, 29.43), EXIT), ((-137.23, 47.35), GREEN),
          ((-123.71, 50.15), OFF), ((-114.19, 46.79), RED), ((-127.47, 39.59), RED),
          ((-109.15, 39.03), GREEN), ((-137.23, 29.19), RED), ((-121.15, 31.03), GREEN),
          ((-128.11, 22.79), OFF)]
# Random fields (usv_sim/task1_field.py, 30 x 22 m): (EXIT's index, buoys)
FIELDS = {
    'core 2': [((0.0, 0.0), ENTRY), ((30.0, -4.6), EXIT), ((22.0, 6.2), GREEN),
               ((16.4, 9.1), GREEN), ((27.0, 8.2), OFF), ((13.4, 3.8), RED),
               ((21.1, 0.6), RED), ((5.3, -5.9), OFF), ((8.6, 1.1), RED),
               ((7.8, 7.3), GREEN)],
    'core 22': [((0.0, 0.0), ENTRY), ((30.0, 5.5), EXIT), ((21.2, -0.6), GREEN),
                ((18.0, 9.5), OFF), ((12.5, 4.7), GREEN), ((19.9, -5.4), RED),
                ((25.5, -3.4), RED), ((7.8, 10.0), OFF), ((4.7, 4.9), GREEN),
                ((9.2, 1.9), RED)],
    'core 56': [((0.0, 0.0), ENTRY), ((30.0, 0.3), EXIT), ((29.8, -6.4), OFF),
                ((19.7, 7.7), GREEN), ((13.1, 3.8), RED), ((4.7, 8.8), OFF),
                ((9.1, 7.8), GREEN), ((18.8, 3.7), RED), ((8.4, 1.1), RED),
                ((14.2, 8.1), GREEN)],
}
# The Primer's Task 1 page: buoys and the path drawn, read off the picture (0.1 m per pixel,
# a scale made up here; y up)
PAGE = [((67.1, -40.0), ENTRY), ((76.4, -21.2), EXIT), ((69.8, -24.7), GREEN),
        ((67.3, -30.0), RED), ((76.4, -29.5), GREEN), ((82.0, -25.8), OFF),
        ((84.0, -30.0), RED), ((67.9, -35.0), OFF), ((75.0, -37.2), OFF),
        ((81.5, -34.5), RED)]
DRAWN = [(64.5, -39.0), (64.8, -34.0), (64.5, -31.0), (65.2, -29.0), (67.5, -28.1),
         (70.5, -28.5), (73.0, -30.5), (76.4, -32.1), (79.5, -32.6), (80.8, -31.0),
         (80.5, -28.5), (79.5, -26.2), (80.0, -24.5)]


def poses_along(points, step=0.2):
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / step))
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0] + k / n * (b[0] - a[0]), a[1] + k / n * (b[1] - a[1]), h)
                for k in range(n)]
    return out


def fine(path):
    out = []
    for a, b in zip(path, path[1:]):
        turn = math.remainder(b[2] - a[2], 2.0 * math.pi)
        out += [(a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * turn)
                for f in (k / 8.0 for k in range(8))]
    return out


def judge(poses, buoys):
    ref = Referee()
    for pose in poses:
        ref.update(pose, [(i, xy, role) for i, (xy, role) in enumerate(buoys)])
    return ref


def test_referee_red_to_starboard_green_to_port():
    east = [(0.0, 0.0), (10.0, 0.0)]                     # heading east: port is north
    right = judge(poses_along(east), [((5.0, 2.0), GREEN), ((6.0, -2.0), RED)])
    assert not right.wrong
    assert [(p['role'], p['side'], p['counted']) for p in right.passes] == [
        (GREEN, 'port', True), (RED, 'starboard', True)]
    assert right.passes[0]['distance'] == pytest.approx(2.0, abs=0.01)
    wrong = judge(poses_along(east), [((5.0, 2.0), RED), ((6.0, -2.0), GREEN)])
    assert len(wrong.wrong) == 2
    assert not judge(poses_along(east), [((5.0, 2.0), OFF), ((6.0, -2.0), EXIT)]).wrong


def test_referee_only_the_closest_on_that_side_counts_but_near_ones_must_be_right_too():
    east = poses_along([(0.0, 0.0), (20.0, 0.0)])
    far = judge(east, [((10.0, 9.0), RED), ((10.5, 3.0), GREEN)])       # behind a green
    assert not far.wrong and [p['counted'] for p in far.passes] == [False, True]
    near = judge(east, [((10.0, 6.0), RED), ((10.5, 3.0), GREEN)])
    assert [(p['role'], p['counted']) for p in near.wrong] == [(RED, False)]


def test_referee_ignores_turning_on_the_spot():
    spin = [(0.0, 0.0, math.radians(a)) for a in range(0, 360, 5)]
    assert judge(spin, [((2.0, 0.0), RED), ((-2.0, 0.0), GREEN)]).passes == []


def test_the_primers_drawn_path_keeps_the_rule():
    ref = judge(poses_along(DRAWN), PAGE)
    # (NEAR_M is in metres, the page's scale is made up: only the RobotX rule is checked)
    counted = [p for p in ref.passes if p['counted']]
    assert not [p for p in counted if p['wrong']]
    assert {p['id'] for p in counted} >= {2, 3, 4, 6}


@pytest.mark.parametrize('start', [(-140.8, 39.6, 90.0), (-135.8, 39.6, -90.0),
                                   (-138.3, 37.1, 180.0), (-138.3, 42.1, 0.0)])
def test_primer_field_from_anywhere_round_the_entry(start):
    start = (start[0], start[1], math.radians(start[2]))
    path = side_path.plan(start, PRIMER[1][0], PRIMER, ring_m=2.5)
    check(path, PRIMER, 1)
    assert len(path) < 60                                # m; straight it is 29


def check(path, buoys, goal):
    assert path is not None
    assert not judge(fine(path), buoys).wrong
    for x, y, _ in fine(path):
        for i, (xy, _) in enumerate(buoys):
            assert math.dist((x, y), xy) > 1.4 or i == goal
    for a, b in zip(path, path[1:]):                     # poses a step apart, gentle turns
        assert math.dist(a[:2], b[:2]) == pytest.approx(side_path.STEP_M, abs=1e-6)
        assert abs(math.remainder(b[2] - a[2], 2.0 * math.pi)) < side_path.SECTOR + 1e-6
    ahead, left = side_path.relative(path[-1], [buoys[goal][0]])[0]
    assert math.hypot(ahead, left) < 3.6 and left > 0.5   # the EXIT to port, on its ring


@pytest.mark.parametrize('name', sorted(FIELDS))
def test_random_fields(name):
    buoys = FIELDS[name]
    check(side_path.plan((-2.5, 0.0, math.pi / 2), buoys[1][0], buoys, ring_m=2.5), buoys, 1)


def test_a_colour_change_changes_the_path():
    buoys = [((10.0, 0.0), RED), ((20.0, 0.0), EXIT)]
    start = (0.0, 0.0, 0.0)
    path = side_path.plan(start, (20.0, 0.0), buoys, ring_m=2.5)
    assert max(y for x, y, _ in path if 8.0 < x < 12.0) > 1.5         # red: north of it
    buoys[0] = ((10.0, 0.0), GREEN)
    path = side_path.plan(start, (20.0, 0.0), buoys, ring_m=2.5)
    assert min(y for x, y, _ in path if 8.0 < x < 12.0) < -1.5
    buoys[0] = ((10.0, 0.0), 'unknown')                               # either side, not over
    path = side_path.plan(start, (20.0, 0.0), buoys, ring_m=2.5)
    assert all(math.dist(p[:2], (10.0, 0.0)) >= 1.6 for p in path)


def test_a_point_as_the_goal_and_the_first_heading_is_free():
    path = side_path.plan((0.0, 0.0, 0.0), (-8.0, 0.0), [])
    assert math.dist(path[-1][:2], (-8.0, 0.0)) <= side_path.GOAL_M
    assert len(path) < 10                                # turned on the spot, no loop


def test_starting_too_near_a_buoy_it_gets_away():
    path = side_path.plan((0.0, 0.0, 0.0), (8.0, 0.0), [((-0.5, 0.0), RED)])
    assert path is not None and path[1][0] > 0.0


def test_no_way_is_none_and_the_rule_is_kept_to_the_last():
    # The goal shut in by a ring of buoys 1.5 m apart
    ring = [((10.0 + 4.0 * math.cos(a), 4.0 * math.sin(a)), OFF)
            for a in (2.0 * math.pi * k / 17 for k in range(17))]
    p = Planner((0.0, 0.0, 0.0), (10.0, 0.0), ring)
    while not p.run():
        pass
    assert p.path is None and p.level == 4


def test_searching_over_many_cycles_finds_the_same_path():
    args = ((-2.5, 0.0, math.pi / 2), FIELDS['core 2'][1][0], FIELDS['core 2'])
    p = Planner(*args, ring_m=2.5)
    cycles = 0
    while not p.run(100):
        cycles += 1
    assert cycles > 2 and p.path == side_path.plan(*args, ring_m=2.5)


def test_the_path_followed_is_kept_when_two_ways_are_near_equal():
    buoys = [((10.0, 0.05), OFF)]
    old = [(x, 2.0, 0.0) for x in range(0, 21)]
    path = side_path.plan((0.0, 0.0, 0.0), (20.0, 0.0), buoys, prefer=old)
    assert max(y for x, y, _ in path if 9.0 < x < 11.0) > 1.0
    old = [(x, -2.0, 0.0) for x in range(0, 21)]
    path = side_path.plan((0.0, 0.0, 0.0), (20.0, 0.0), buoys, prefer=old)
    assert min(y for x, y, _ in path if 9.0 < x < 11.0) < -1.0


def test_through_the_field_not_round_it():
    """A path outside all the buoys breaks no rule, but it is no passage (sp2_l7)."""
    buoys = [((0.0, 0.0), ENTRY), ((30.0, 0.0), EXIT)]
    for x in (8.0, 14.0, 20.0, 25.0):
        buoys += [((x, 2.5), GREEN), ((x, -2.5), RED)]
    path = side_path.plan((-4.0, 0.0, math.pi / 2), (30.0, 0.0), buoys, ring_m=4.0)
    assert max(abs(y) for x, y, _ in path if 7.0 < x < 26.0) < 2.5


def test_walls_are_kept_off():
    wall = ((5.0, -3.0), (5.0, 3.0), 0.9)            # across the way, 6 m long
    path = side_path.plan((0.0, 0.0, 0.0), (10.0, 0.0), [], walls=[wall])
    assert path is not None
    assert all(side_path._segment_dist(p[:2], wall[0], wall[1]) >= 0.9 for p in path)
    assert max(abs(y) for _, y, _ in path) > 3.0                 # round its end


def legs(points):
    """Return poses 1 m apart along the points (the search's steps), heading along each leg."""
    out = []
    for a, b in zip(points, points[1:]):
        n = max(1, round(math.dist(a, b)))
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0] + k / n * (b[0] - a[0]), a[1] + k / n * (b[1] - a[1]), h)
                for k in range(n)]
    return out + [(*points[-1], out[-1][2])]


def test_winding_tells_which_side_a_path_goes_round():
    above, below = legs([(0, 0), (5, 2), (15, 2), (20, 0)]), \
        legs([(0, 0), (5, -2), (15, -2), (20, 0)])
    buoy = (10.0, 0.0)
    assert side_path.winding(above, buoy) < -2.0 and side_path.winding(below, buoy) > 2.0
    assert not side_path.same_way(above, below, [buoy])
    higher = legs([(0, 0), (5, 3), (15, 3), (20, 0)])
    assert side_path.same_way(above, higher, [buoy])
    assert side_path.same_way(above, below, [(10.0, 30.0)])     # too far to matter


def test_the_cost_of_a_found_path_is_what_the_search_paid():
    start = (-2.5, 0.0, math.pi / 2)
    p = Planner(start, FIELDS['core 2'][1][0], FIELDS['core 2'], ring_m=2.5)
    while not p.run():
        pass
    assert p.cost_of(start, p.path) == pytest.approx(p.cost)


def test_the_cost_of_a_path_that_now_breaks_the_rule_is_infinite():
    path = legs([(0, 0), (20, 0)])
    for role, ok in ((GREEN, True), (RED, False)):
        p = Planner((0.0, 0.0, 0.0), (20.0, 0.0), [((10.0, 2.0), role)])
        while not p.run():
            pass
        assert math.isfinite(p.cost_of((0.0, 0.0, 0.0), path)) == ok


def test_a_goal_deep_in_a_keep_is_moved_to_its_edge_and_found_at_once():
    """badge_s7: beside the START, in the other boat's 5 m; 80 000 expansions for nothing."""
    from usv_core.side_path import BOAT_EXTRA_M, GOAL_M, KEEPS_M, MAX_EXPANSIONS
    other = (0.0, 20.0)
    goal = (0.0, 16.0)                               # 4 m from the other boat: 1 m in
    p = Planner((0.0, 0.0, 90.0), goal, [(other, 'boat')])
    while not p.run(400):
        pass
    assert p.path is not None and p.level == 0 and p.expanded < MAX_EXPANSIONS / 4
    end = p.path[-1][:2]
    assert math.dist(end, other) >= KEEPS_M[0] + BOAT_EXTRA_M - 1e-6
    assert math.dist(end, goal) < 1.0 + GOAL_M


def test_a_goal_with_no_room_round_it_is_given_up_at_once():
    """badge_s5..s7: a level that cannot arrive was searched to the end, then the next."""
    from usv_core.side_path import Search
    walls = [((-3.0, 10.2), (3.0, 10.2), 1.0), ((-3.0, 11.8), (3.0, 11.8), 1.0)]
    s = Search((0.0, 0.0, 90.0), (0.0, 11.0), [], walls=walls)   # 1.6 m apart, 1 m off each
    assert s.run(400) and s.failed and s.expanded == 0
