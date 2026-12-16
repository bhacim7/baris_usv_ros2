"""
RoboBoat moves (usv_core.roboboat_drive), driven on a rough boat model.

The boat: speed from the forward PWM (1680 = 1.3 m/s, astern 1350 = -0.7 m/s), turn rate
from the yaw PWM (200 = 50 deg/s, clipped at 60), as in test_survey. Each test drives a
move to its end and checks what came out of it: got there, went between the poles, went
round the right way, found what was hidden, kept clear, got out when held.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_roboboat_drive.py -v
"""

import math

import pytest
from usv_core.nav_config import NavConfig
from usv_core.roboboat_course import Gate
from usv_core.roboboat_drive import (BACK_PWM, Circle, DriveTo, free_gap, MAX_STUCK,
                                     PassGate, Search)
from usv_core.roboboat_run import DONE, RunContext, RUNNING, SKIPPED
from usv_core.world_map import latlon

CFG = NavConfig()
ORIGIN = (27.37, -82.45)


def lm(i, kind, east, north):
    return {'id': i, 'kind': kind, 'color': '', 'east': east, 'north': north,
            'confirmed': True, 'sightings': 30}


def boat_speed(fwd):
    return (fwd - 1500) / 180.0 * 1.3 if fwd >= 1500 else (fwd - 1500) / 150.0 * 0.7


def drive(move, boat, heading, seconds=120.0, dt=0.04, landmarks=(), seen=None,
          held=None, commands=None, peers=()):
    """
    Drive a move on the rough boat; seen(t, xy) -> detections dicts for that frame.

    held(xy) -> True where the hull cannot go (it stays put); commands collects them all.
    The boat model's point is the GPS antenna (ctx.boat_xy); the track returned is the hull's
    centre, which the moves steer (DriveConfig.centre_ahead_m ahead).
    """
    ctx = RunContext(now=0.0, boat_xy=boat, heading=heading, speed=0.0,
                     landmarks=list(landmarks), map_origin=ORIGIN, peers=list(peers))
    move.start(ctx)
    track, state = [move.here(ctx)], RUNNING
    while ctx.now < seconds:
        if seen is not None:
            ctx.detections, ctx.detections_time = seen(ctx.now, ctx.boat_xy), ctx.now
        state, cmd = move.step(ctx)
        if state != RUNNING:
            break
        fwd, yaw = cmd or (1500, 0)
        if commands is not None:
            commands.append((fwd, yaw))
        speed = boat_speed(fwd)
        rate = max(-60.0, min(60.0, yaw * 0.25))
        h = (ctx.heading + rate * dt) % 360.0
        e = ctx.boat_xy[0] + speed * math.sin(math.radians(h)) * dt
        n = ctx.boat_xy[1] + speed * math.cos(math.radians(h)) * dt
        if held is not None and held((e, n)):
            e, n, speed = ctx.boat_xy[0], ctx.boat_xy[1], 0.0
        ctx.heading, ctx.speed, ctx.boat_xy = h, speed, (e, n)
        ctx.now += dt
        track.append(move.here(ctx))
    return state, track, ctx.now


def detection(name, xy):
    lat, lon = latlon(xy[0], xy[1], *ORIGIN)
    return {'class_name': name, 'position_ok': True, 'lat': lat, 'lon': lon}


def test_drive_to_a_point_in_the_open():
    state, track, t = drive(DriveTo(CFG, (15.0, 20.0), avoid=False), (0.0, 0.0), 0.0)
    assert state == DONE and math.hypot(track[-1][0] - 15.0, track[-1][1] - 20.0) <= 1.5
    assert t < 40.0                                       # ~25 m at ~1.3 m/s, plus the turn


def test_drive_to_goes_round_a_wall_of_buoys():
    wall = [lm(i, 'buoy_black', -3.0 + i * 0.5, 10.0) for i in range(13)]   # x -3 .. 3
    state, track, _ = drive(DriveTo(CFG, (0.0, 20.0)), (0.0, 0.0), 0.0, landmarks=wall)
    assert state == DONE
    # Hull centre to buoy centre: 0.39 m half beam + 0.10 m buoy radius = 0.49 m is a touch
    closest = min(math.hypot(p[0] - b['east'], p[1] - b['north']) for p in track for b in wall)
    assert closest > 0.5


def ahead(things, reach=10.0, half_fov=50.0):
    """Return seen(t, xy) for the drive: boxes of things (name, xy) in the camera's view."""
    state = {'heading': 0.0}

    def seen(t, xy):
        out = []
        for name, p in things:
            d = math.dist(xy, p)
            off = (math.degrees(math.atan2(p[0] - xy[0], p[1] - xy[1])) - state['heading']
                   + 180.0) % 360.0 - 180.0
            if 0.8 < d <= reach and abs(off) <= half_fov:
                out.append(detection(name, p))
        return out
    return seen


@pytest.mark.parametrize('see', [False, True])
def test_drive_to_with_see_goes_round_what_the_camera_sees(see):
    """fleet_s1: the map had the beacon 3 m off; the camera saw the real one."""
    real = (0.3, 10.0)
    landmarks = [lm(1, 'beacon', real[0] + 2.5, real[1] + 1.0)]    # the map's, 2.7 m off
    state, track, _ = drive(DriveTo(CFG, (0.0, 20.0), see=see), (0.0, 0.0), 0.0,
                            landmarks=landmarks, seen=ahead([('beacon_green', real)]))
    closest = min(math.dist(p, real) for p in track)
    if see:
        assert state == DONE and closest > 0.39 + 0.26      # half beam + float: clear
    else:
        assert closest < 0.39 + 0.26                        # as in fleet_s1: into it


@pytest.mark.parametrize('see', [False, True])
def test_drive_to_with_see_puts_a_near_object_where_the_camera_sees_it(see):
    """
    The map's object 1.2 m off: near and in view, it goes where the camera sees it.

    fleet_s4 (2026-12-03): Marine's map had task1_red_a 1.2 m off; the camera box was within
    EXPLAINED_M of it, so not an obstacle of its own, but past OBJECT_MATCH_M, so the map's
    place stayed: the rally drove 0.8 m past the real one and touched it.
    """
    real = (0.3, 10.0)
    landmarks = [lm(1, 'beacon', real[0] + 1.2, real[1])]          # the map's, 1.2 m off
    state, track, _ = drive(DriveTo(CFG, (0.0, 20.0), see=see), (0.0, 0.0), 0.0,
                            landmarks=landmarks, seen=ahead([('beacon_red', real)]))
    closest = min(math.dist(p, real) for p in track)
    if see:
        assert state == DONE and closest > 0.39 + 0.26 + 0.3, closest
    else:
        assert closest < 0.39 + 0.26                        # the map's place: into it


def test_drive_to_goes_round_the_other_boat_always():
    """Not only with see (fleet_s2: every move plans round the other boat)."""
    other = {'name': 'azure', 'number': 1, 'xy': (0.2, 10.0), 'age_s': 0.5}
    for see in (True, False):
        state, track, _ = drive(DriveTo(CFG, (0.0, 20.0), see=see), (0.0, 0.0), 0.0,
                                peers=[other])
        assert state == DONE
        assert min(math.dist(p, other['xy']) for p in track) > 0.95 + 0.39
    stale = dict(other, age_s=10.0)                          # not heard: not planned round
    _, track, _ = drive(DriveTo(CFG, (0.0, 20.0)), (0.0, 0.0), 0.0, peers=[stale])
    assert min(math.dist(p, other['xy']) for p in track) < 0.95


def gate(red, green):
    return Gate(lm(1, 'pole_red', *red), lm(2, 'pole_green', *green))


def test_pass_gate_goes_between_the_poles():
    g = gate((-4.3, 10.0), (4.3, 10.0))                   # through = north, red on the west
    move = PassGate(CFG, g)
    state, track, _ = drive(move, (3.0, 0.0), 40.0)
    assert state == DONE and move.result['through']
    assert abs(move.result['crossed_at']) < 1.0          # near the middle of 8.6 m
    assert track[-1][1] >= 12.0                           # 2 m past the gate line


def test_pass_gate_the_other_way():
    move = PassGate(CFG, gate((-4.3, 10.0), (4.3, 10.0)), reverse=True)
    state, track, _ = drive(move, (-2.0, 22.0), 180.0)
    assert state == DONE and move.result['through'] and track[-1][1] <= 8.0


def test_pass_gate_trusts_the_camera_over_the_map():
    """The map has the gate 1.5 m east of where it is; the camera sees it right."""
    true_red, true_green = (-1.25, 10.0), (1.25, 10.0)    # a 2.5 m channel gate
    g = Gate(lm(1, 'buoy_red', true_red[0] + 1.5, 10.0),
             lm(2, 'buoy_green', true_green[0] + 1.5, 10.0))
    move = PassGate(CFG, g)

    def seen(t, boat):
        return [detection('buoy_red', true_red), detection('buoy_green', true_green)] \
            if boat[1] < 10.0 else []

    state, track, _ = drive(move, (0.0, 0.0), 0.0, seen=seen)
    assert state == DONE and move.result['camera'] > 10
    crossing = min(track, key=lambda p: abs(p[1] - 10.0))
    assert abs(crossing[0]) < 0.6                         # true centre, not the map's 1.5


@pytest.mark.parametrize('clockwise', [True, False])
def test_circle_goes_round_the_right_way(clockwise):
    move = Circle(CFG, (0.0, 10.0), 'buoy_yellow', radius_m=2.5, clockwise=clockwise)
    state, track, _ = drive(move, (0.0, 0.0), 0.0)
    assert state == DONE and move.result['swept_deg'] >= 360.0
    # Signed area of the loop: negative = clockwise (east / north axes)
    loop = [p for p in track if math.hypot(p[0], p[1] - 10.0) < 5.0]
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(loop, loop[1:]))
    assert (area < 0) == clockwise
    radii = [math.hypot(p[0], p[1] - 10.0) for p in loop[len(loop) // 4:]]
    assert 1.2 < min(radii) and max(radii) < 4.5


def test_search_finds_what_is_hidden():
    hidden = (6.0, 9.0)

    def found(ctx):
        return math.hypot(ctx.boat_xy[0] - hidden[0], ctx.boat_xy[1] - hidden[1]) < 4.0

    state, track, t = drive(Search(CFG, (0.0, 6.0), found), (0.0, 0.0), 0.0, seconds=300.0)
    assert state == DONE and t < 300.0


def test_search_gives_up_when_nothing_is_there():
    state, _, t = drive(Search(CFG, (0.0, 6.0), lambda ctx: False, max_m=8.0), (0.0, 0.0),
                        0.0, seconds=600.0)
    assert state == SKIPPED and t < 600.0


def test_free_gap_steers_clear_of_a_buoy_in_the_gate():
    assert free_gap(2.5, 0.1, 0.1, []) == pytest.approx((0.0, 2.5 - 2 * 0.64), abs=1e-9)
    off, gap = free_gap(2.5, 0.1, 0.1, [(0.65, 0.1)])      # black 0.65 m towards red
    assert off == pytest.approx(-0.30, abs=0.01) and gap > 0.5
    assert free_gap(1.2, 0.1, 0.1, []) is None             # narrower than the hull


def test_pass_gate_goes_round_a_black_buoy_in_the_gate():
    """Channel gate 3 of the course: a black buoy 0.6 m from the red one, inside the gate."""
    red, green, black = (-1.25, 10.0), (1.25, 10.0), (-0.65, 10.2)
    move = PassGate(CFG, Gate(lm(1, 'buoy_red', *red), lm(2, 'buoy_green', *green)),
                    approach_m=2.5, exit_m=1.5)
    state, track, _ = drive(move, (0.0, 0.0), 0.0, landmarks=[lm(3, 'buoy_black', *black)])
    assert state == DONE and move.result['through']
    assert move.result['gap_offset'] == pytest.approx(-0.32, abs=0.05)
    # hull centre to buoy centre: 0.39 half beam + 0.10 buoy = 0.49 is a touch
    closest = min(math.hypot(p[0] - black[0], p[1] - black[1]) for p in track)
    assert closest > 0.49 + 0.2


def test_pass_gate_goes_round_a_black_buoy_on_the_way():
    """Go round a black buoy on the line 4 m before the gate, off the gate's line."""
    red, green, black = (-1.25, 10.0), (1.25, 10.0), (0.0, 6.0)
    move = PassGate(CFG, Gate(lm(1, 'buoy_red', *red), lm(2, 'buoy_green', *green)),
                    approach_m=2.5, exit_m=1.5, lookahead_m=2.5, avoid=True)
    state, track, _ = drive(move, (0.0, 0.0), 0.0, landmarks=[lm(3, 'buoy_black', *black)])
    assert state == DONE and move.result['through'] and move.result.get('bent', 0) > 0
    # measured on the hull's centre (0.67 m; the antenna, measured before, passed 0.70 m)
    closest = min(math.hypot(p[0] - black[0], p[1] - black[1]) for p in track)
    assert closest > 0.49 + 0.15
    for b in (red, green):
        assert min(math.hypot(p[0] - b[0], p[1] - b[1]) for p in track) > 0.49 + 0.1


def test_pass_gate_moves_the_map_by_the_camera_shift():
    """
    Move the map's black with the camera's shift of the gate.

    The map has the gate and its black 0.9 m east (GPS drift); the camera sees the gate
    where it is and not the black. Moved with the gate, the black is missed by the hull.
    """
    red, green, black = (-1.25, 10.0), (1.25, 10.0), (-0.65, 10.2)
    drift = 0.9
    move = PassGate(CFG, Gate(lm(1, 'buoy_red', red[0] + drift, red[1]),
                              lm(2, 'buoy_green', green[0] + drift, green[1])),
                    approach_m=2.5, exit_m=1.5, lookahead_m=2.5, avoid=True)

    def seen(t, boat):
        return [detection('buoy_red', red), detection('buoy_green', green)] \
            if boat[1] < 9.0 else []

    state, track, _ = drive(move, (0.0, 0.0), 0.0, seen=seen,
                            landmarks=[lm(3, 'buoy_black', black[0] + drift, black[1])])
    assert state == DONE and move.result['through']
    closest = min(math.hypot(p[0] - black[0], p[1] - black[1]) for p in track)
    assert closest > 0.49 + 0.2


def test_stuck_backs_off_then_gives_up():
    """Back off, then give up: something the map has not got holds the hull at 5 m north."""
    commands = []
    move = DriveTo(CFG, (0.0, 20.0), avoid=False)
    state, track, t = drive(move, (0.0, 0.0), 0.0, seconds=120.0, commands=commands,
                            held=lambda xy: xy[1] > 5.0)
    assert state == SKIPPED and move.result['stuck'] == MAX_STUCK + 1
    assert sum(1 for f, _ in commands if f == BACK_PWM) > 0
    assert min(p[1] for p in track[len(track) // 2:]) < 4.8     # it did go astern
    assert len(move.bumps) == MAX_STUCK and t < 60.0


def test_pass_gate_is_not_fooled_by_mislabelled_boxes():
    """
    As in t2c_s1: now and then the black is boxed as green and the green as a digit.

    The gate keeps its place and width (a pair has to be the gate's width, both shifted
    alike), no digit sign blocks the gap (single frames are not obstacles), and the hull
    goes by the black.
    """
    red, green, black = (-1.25, 10.0), (1.25, 10.0), (-0.65, 10.2)
    move = PassGate(CFG, Gate(lm(1, 'buoy_red', *red), lm(2, 'buoy_green', *green)),
                    approach_m=2.5, exit_m=1.5, lookahead_m=2.5, avoid=True)
    frame = [0]

    def seen(t, boat):
        frame[0] += 1
        if boat[1] > 9.0:
            return []
        black_as = 'buoy_green' if frame[0] % 5 == 0 else 'buoy_black'
        green_as = 'digit_1' if frame[0] % 7 == 0 else 'buoy_green'
        return [detection('buoy_red', red), detection(green_as, green),
                detection(black_as, black)]

    state, track, _ = drive(move, (0.0, 0.0), 0.0, seen=seen,
                            landmarks=[lm(3, 'buoy_black', *black)])
    assert state == DONE and move.result['through']
    assert math.hypot(move.green[0] - green[0], move.green[1] - green[1]) < 0.3
    assert move.result['gap_offset'] == pytest.approx(-0.32, abs=0.05)
    closest = min(math.hypot(p[0] - black[0], p[1] - black[1]) for p in track)
    assert closest > 0.49 + 0.2


def test_drive_to_starting_nearer_the_other_boat_than_its_keep_leads_off_it():
    """
    Already inside the other boat's keep, the way leads off it.

    fleet_s3: Azure left for home with Marine 1.2 m off. Not none found and the straight
    line. Close ahead is the mission manager's (too close: no thrust forward, astern).
    """
    other = {'name': 'marine', 'number': 2, 'xy': (1.0, 1.2), 'age_s': 0.5}
    gaps = []
    for peers in ([other], []):
        state, track, _ = drive(DriveTo(CFG, (8.0, 8.0)), (0.0, 0.0), 0.0, peers=peers)
        assert state == DONE
        gaps.append(min(math.dist(p, other['xy']) for p in track))
    assert gaps[0] > gaps[1] + 0.1, gaps


def test_the_other_boat_moving_is_kept_off_where_it_will_be():
    from usv_core.roboboat_drive import PEER_AHEAD_S, peer_marks
    still = RunContext(now=0.0, peers=[{'xy': (5.0, 0.0), 'age_s': 0.2, 'vel': (0.1, 0.0)}])
    assert peer_marks(still) == [((5.0, 0.0), 'boat')]
    moving = RunContext(now=0.0, peers=[{'xy': (5.0, 0.0), 'age_s': 0.2, 'vel': (-1.5, 0.0)}])
    assert peer_marks(moving) == [((5.0, 0.0), 'boat')] + [
        ((5.0 - 1.5 * t, 0.0), 'boat') for t in PEER_AHEAD_S]
    old = RunContext(now=0.0, peers=[{'xy': (5.0, 0.0), 'age_s': 9.0, 'vel': (-1.5, 0.0)}])
    assert peer_marks(old) == []
