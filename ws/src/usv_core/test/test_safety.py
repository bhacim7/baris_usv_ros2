"""
Emergency stop latch and pre-flight check (usv_core.safety), and how TeknofestNavigator uses them.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_safety.py -v
"""

from usv_core.nav_config import NavConfig
from usv_core.safety import EmergencyLatch, preflight_ready, SensorWatch, usable_fix
from usv_core.teknofest_navigator import TeknofestNavigator

NEUTRAL = (1500, 1500, 1500, 1500, 1500)
BOAT = (40.8085, 29.2615)        # ~70 m south-west of the legacy T1_GATE_ENTER
DT = 0.04


def pwm(cmd):
    return (cmd.rear_left, cmd.rear_right, cmd.front_left, cmd.front_right, cmd.steer)


class Run:
    """A TeknofestNavigator in AUTO, Task 1, standing still at BOAT and heading north."""

    def __init__(self):
        self.t = 100.0
        self.nav = TeknofestNavigator(NavConfig(), start_time=self.t,
                                      mission_started=True, manual=False)

    def step(self, *commands):
        for c in commands:
            self.nav.submit(c)
        self.t += DT
        return self.nav.step(self.t, BOAT, 0.0, 0.0, [])


def test_latch_keeps_the_first_reason():
    latch = EmergencyLatch()
    assert not latch.active
    latch.trip('first', 1.0)
    latch.trip('second', 2.0)
    assert (latch.active, latch.reason, latch.tripped_at) == (True, 'first', 1.0)
    latch.reset()
    assert (latch.active, latch.reason, latch.tripped_at) == (False, None, None)


def test_preflight_is_the_legacy_check():
    assert not preflight_ready(0.0, 0.0)
    assert not preflight_ready(40.7, 0.0)        # heading source silent (it publishes 0.0)
    assert not preflight_ready(0.0, 146.0)       # no GPS fix yet
    assert preflight_ready(40.7, 146.0)
    assert not preflight_ready(float('nan'), 146.0)
    assert not preflight_ready(40.7, float('nan'))


def test_usable_fix():
    assert usable_fix(27.37, -82.45)
    assert not usable_fix(27.37, -82.45, status=-1)          # the receiver has no fix
    assert not usable_fix(0.0, 0.0)
    assert not usable_fix(float('nan'), float('nan'))


def test_sensor_watch_names_what_is_silent():
    w = SensorWatch({'gps': 2.0, 'heading': 1.0})
    assert w.fault(0.0) == 'gps+heading'                     # never heard
    w.heard('gps', 10.0)
    w.heard('heading', 10.0)
    assert w.fault(11.0) == ''
    assert w.fault(11.5) == 'heading'
    w.heard('heading', 12.4)
    assert w.fault(12.5) == 'gps'
    w.heard('gps', 12.6)
    assert w.fault(12.7) == ''
    assert w.fault(3.0) == '' and w.fault(6.0) == 'gps+heading'      # the clock went back


def test_lost_sensor_stops_the_boat_and_it_goes_on_after():
    run = Run()
    for _ in range(10):
        cmd = run.step()
    assert pwm(cmd) != NEUTRAL
    task = run.nav.task
    run.nav.sensors_ok = False
    for _ in range(25):                          # eases to neutral like MANUAL, within 1 s
        run.step()
    for _ in range(50):
        assert pwm(run.step()) == NEUTRAL
    assert run.nav.manual is False and run.nav.task == task
    run.nav.sensors_ok = True
    for _ in range(10):
        cmd = run.step()
    assert pwm(cmd) != NEUTRAL


def test_command_that_fails_is_told_and_the_loop_goes_on():
    logs = []
    run = Run()
    run.nav.log = logs.append
    run.nav.commands.on_error = logs.append
    run.step({'cmd': 'set_task', 'cq': 'x', 'task_name': 'TASK2_START'})
    assert any('Command failed' in line for line in logs)
    run.step({'cmd': 'emergency_stop'})
    assert run.nav.emergency.active


def test_emergency_neutralises_in_the_same_cycle_and_holds():
    run = Run()
    for _ in range(10):
        cmd = run.step()
    assert pwm(cmd) != NEUTRAL                   # spot-turning toward the gate

    cmd = run.step({'cmd': 'emergency_stop'})
    assert pwm(cmd) == NEUTRAL
    assert cmd.force                             # bypasses slew limiting and write thinning
    assert run.nav.status['emergency'] is True
    assert run.nav.status['emergency_reason'] == 'GCS emergency_stop'
    run.nav.relay_on = 0                         # the bridge has switched the relay off

    # AUTO and task commands are still taken in, but nothing moves
    for c in ({'cmd': 'set_manual', 'value': False},
              {'cmd': 'set_task', 'task_name': 'TASK2_START'}):
        cmd = run.step(c)
        assert pwm(cmd) == NEUTRAL
    for _ in range(50):
        assert pwm(run.step()) == NEUTRAL
    assert run.nav.task == 'TASK2_START'


def stopped_run():
    """Return a run that was under way, got an emergency stop and had its relay switched off."""
    run = Run()
    for _ in range(10):
        run.step()
    run.step({'cmd': 'emergency_stop'})
    run.nav.relay_on = 0
    run.step()
    return run


def test_relay_on_alone_never_moves_the_boat():
    run = stopped_run()
    run.nav.relay_on = 1
    for _ in range(50):
        assert pwm(run.step()) == NEUTRAL
    assert run.nav.emergency.active


def test_task_chosen_before_the_relay_is_on_does_not_release():
    run = stopped_run()
    run.step({'cmd': 'set_task', 'task_name': 'TASK1_STATE_ENTER'})
    run.nav.relay_on = 1                         # operator switches the relay on afterwards
    for _ in range(50):
        assert pwm(run.step()) == NEUTRAL
    assert run.nav.emergency.active


def test_relay_on_then_task_releases_and_resumes():
    run = stopped_run()
    run.nav.relay_on = 1
    cmd = run.step({'cmd': 'set_task', 'task_name': 'TASK1_STATE_ENTER'})
    assert not run.nav.emergency.active
    assert run.nav.status['emergency'] is False
    assert run.nav.manual is False               # mode kept: AUTO resumes at once
    assert pwm(cmd) != NEUTRAL                   # fresh initial alignment toward the gate


def test_release_keeps_manual_mode():
    run = stopped_run()
    run.step({'cmd': 'set_manual', 'value': True})
    run.nav.relay_on = 1
    for _ in range(10):
        cmd = run.step({'cmd': 'set_task', 'task_name': 'TASK1_STATE_ENTER'})
    assert not run.nav.emergency.active
    assert pwm(cmd) == NEUTRAL                   # manual: stays still


def test_emergency_stop_resend_is_acked_once():
    run = Run()
    run.step({'cmd': 'emergency_stop', 'cq': 7})
    run.step({'cmd': 'emergency_stop', 'cq': 7})
    assert run.nav.status['last_cmd_ack'] == 7
    assert run.nav.emergency.active


def test_set_task_without_emergency_is_plain_legacy():
    run = Run()
    run.nav.relay_on = 1
    run.step({'cmd': 'set_task', 'task_name': 'TASK2_START'})
    assert run.nav.task == 'TASK2_START'
    assert not run.nav.emergency.active
