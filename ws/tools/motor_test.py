#!/usr/bin/env python3
"""
Turn the boat's motors one at a time, on land, through fc_bridge and the Orange Cube.

    ros2 launch usv_nodes boat.launch.py only:=fc outputs:=true     # one terminal
    python3 /ws/tools/motor_test.py --no-motors                     # another: relay stays off
    python3 /ws/tools/motor_test.py                                 # PROPELLERS REMOVED

1. Relay off: every channel gets its command and the Cube must say it has it (and the other
   channels stay at 1500). Nothing can turn, the steering servos may.
2. Not with --no-motors: relay on, 12 s of 1500 (the motor drivers start), then each motor
   for 6 s forwards and 6 s backwards, one at a time, each after Enter. You say what you
   saw. --only front_left: that one alone; --seconds 10: longer.

Whatever ends it (q, Ctrl+C, a fault, the relay switched off with the transmitter), all goes
to 1500 and the relay off. If this program is killed, fc_bridge does the 1500 after 0.5 s.
"""

import argparse
import signal
import sys
import threading
import time

NEUTRAL = 1500
MOTORS = ('rear_left', 'rear_right', 'front_left', 'front_right')
FIELDS = MOTORS + ('steer',)
STEER_STEP = 100
LISTENING = 'Is boat.launch.py running with outputs:=true?'
SILENT_S = 1.5              # the Cube reports its outputs 5 times a second


class Stop(Exception):
    pass


def name(field):
    return field.replace('_', ' ').upper()


def hold(boat, field, pwm, seconds, relay):
    """Command one output for some seconds; Stop if the Cube goes quiet or the relay moves."""
    boat.command(field, pwm)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if boat.outputs_age() > SILENT_S:
            raise Stop('the Cube stopped reporting its outputs')
        if boat.relay() != relay:
            raise Stop(f'the relay is no longer {"on" if relay else "off"}')
        time.sleep(0.05)


def reached(boat, field, pwm, timeout=2.0):
    """Wait until the Cube says field has pwm and the others 1500."""
    want = {f: pwm if f == field else NEUTRAL for f in FIELDS}
    boat.command(field, pwm)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        now = boat.outputs()
        if now and all(abs(now[f] - want[f]) <= 3 for f in FIELDS):
            return True
        time.sleep(0.05)
    return False


def check_channels(boat, step):
    print('\n1. Channels, relay off')
    if boat.relay() != 0:
        raise Stop('the relay is not off (or not known): switch it off first')
    if not reached(boat, 'steer', NEUTRAL):
        raise Stop(f'the outputs do not go to 1500: {boat.outputs()}. {LISTENING}')
    for field in FIELDS:
        pwm = NEUTRAL + (STEER_STEP if field == 'steer' else step)
        if not reached(boat, field, pwm):
            hint = LISTENING if set(boat.outputs().values()) == {NEUTRAL} else ''
            raise Stop(f'{name(field)}: asked for {pwm}, the Cube has {boat.outputs()}. {hint}')
        if not reached(boat, field, NEUTRAL):
            raise Stop(f'{name(field)} does not go back to 1500: {boat.outputs()}')
        if boat.relay() != 0:
            raise Stop('the relay came on')
        print(f'   {name(field):<12} {pwm} and back to 1500: OK')


def turn(boat, field, d, seconds):
    for pwm, how_long in ((NEUTRAL + d, seconds), (NEUTRAL, 2.0), (NEUTRAL - d, seconds),
                          (NEUTRAL, 0.5)):
        print(f'      {name(field)}  {pwm}  {how_long:g} s', flush=True)
        if not reached(boat, field, pwm):
            raise Stop(f'{name(field)}: asked for {pwm}, the Cube has {boat.outputs()}')
        hold(boat, field, pwm, how_long, relay=1)


def turn_motors(boat, step, fields, seconds, relay_wait):
    print('\n2. Motors. The relay will go ON.')
    print('   Transmitter ON (its relay switch is the emergency stop), propellers REMOVED,')
    if input('   hands and cables clear? Type yes: ').strip() != 'yes':
        raise Stop('not confirmed')
    boat.set_relay(True)
    end = time.monotonic() + 4
    while boat.relay() != 1:
        if time.monotonic() > end:
            raise Stop('the relay did not come on')
        time.sleep(0.05)
    print(f'   Relay ON; everything at 1500 for {relay_wait:g} s: the motor drivers start')
    hold(boat, 'steer', NEUTRAL, relay_wait, relay=1)
    seen = {}
    for field in fields:
        d = STEER_STEP if field == 'steer' else step
        ask = input(f'\n   {name(field)}: Enter = {NEUTRAL + d} then {NEUTRAL - d}, '
                    f'{seconds:g} s each; s = skip, q = stop: ').strip().lower()
        if ask == 'q':
            raise Stop('stopped by you')
        if ask == 's':
            seen[field] = 'skipped'
            continue
        answer = 'r'
        while answer == 'r':
            turn(boat, field, d, seconds)
            answer = input(f'   Only {name(field)} moved, both ways? Enter = yes, r = again, '
                           'else write what you saw: ').strip()
        seen[field] = answer or 'OK'
    print('\nWhat you saw:')
    for field, text in seen.items():
        print(f'   {name(field):<12} {text}')


def run(boat, step, motors, fields=FIELDS, seconds=6.0, relay_wait=12.0):
    """Do the test; return the exit code. Always ends with 1500 and the relay off."""
    code = 1
    try:
        boat.connect()
        check_channels(boat, step)
        if motors:
            turn_motors(boat, step, fields, seconds, relay_wait)
        code = 0
    except Stop as e:
        print(f'\nSTOPPED: {e}')
    except (KeyboardInterrupt, EOFError):
        print('\nSTOPPED')
    finally:
        boat.safe()
        end = time.monotonic() + 3
        while boat.relay() != 0 and time.monotonic() < end:
            time.sleep(0.05)
        if boat.relay() == 0:
            print('Outputs 1500, relay off.')
        else:
            print('!!! THE RELAY IS NOT KNOWN TO BE OFF: switch it off with the transmitter, '
                  'unplug the motor battery')
            code = 1
        boat.close()
    return code


class Boat:
    """The ROS side: fc_bridge's topics and services."""

    def __init__(self, namespace):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import Int8
        from std_srvs.srv import SetBool, Trigger
        from usv_interfaces.msg import ThrusterPwm
        self.rclpy, self.ThrusterPwm = rclpy, ThrusterPwm
        self.SetBool, self.Trigger = SetBool, Trigger
        # Ctrl+C is ours: ROS must still be alive to switch the relay off
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('motor_test', namespace=namespace)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.wanted = dict.fromkeys(FIELDS, NEUTRAL)
        self.have = self.have_time = self.relay_now = None
        self.relay_time = 0.0
        self.pub = self.node.create_publisher(ThrusterPwm, 'thrusters/pwm', 10)
        self.node.create_subscription(ThrusterPwm, 'thrusters/actual', self.on_actual, 10)
        self.node.create_subscription(Int8, 'relay_state', self.on_relay, 10)
        self.relay_client = self.node.create_client(SetBool, 'set_relay')
        self.stop_client = self.node.create_client(Trigger, 'emergency_stop')

    def connect(self):
        self.thread.start()
        if not self.relay_client.wait_for_service(timeout_sec=5):
            raise Stop('fc_bridge is not running (boat.launch.py only:=fc outputs:=true)')
        end = time.monotonic() + 5
        while (self.have is None or self.relay() is None) and time.monotonic() < end:
            time.sleep(0.05)
        if self.have is None:
            raise Stop('nothing on thrusters/actual')
        if self.node.count_publishers('thrusters/pwm') > 1:
            raise Stop('something else commands the thrusters (a navigator?)')
        self.node.create_timer(0.05, self.publish)

    def on_actual(self, msg):
        self.have = {f: getattr(msg, f) for f in FIELDS}
        self.have_time = time.monotonic()

    def on_relay(self, msg):
        self.relay_now, self.relay_time = msg.data, time.monotonic()

    def publish(self):
        msg = self.ThrusterPwm()
        for field, pwm in self.wanted.items():
            setattr(msg, field, pwm)
        self.pub.publish(msg)

    def command(self, field, pwm):
        self.wanted = {f: pwm if f == field else NEUTRAL for f in FIELDS}

    def outputs(self):
        return self.have

    def outputs_age(self):
        return time.monotonic() - self.have_time

    def relay(self):
        """Return 0 off, 1 on, None not known."""
        known = self.relay_now in (0, 1) and time.monotonic() - self.relay_time < 2
        return self.relay_now if known else None

    def set_relay(self, on):
        self.relay_client.call_async(self.SetBool.Request(data=on))

    def safe(self):
        self.wanted = dict.fromkeys(FIELDS, NEUTRAL)
        self.stop_client.call_async(self.Trigger.Request())

    def close(self):
        """End the ROS thread before Python ends (else: "terminate called", core dumped)."""
        time.sleep(0.3)                        # the last messages go out
        self.executor.shutdown(timeout_sec=2.0)
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--no-motors', action='store_true', help='channels only, the relay stays off')
    ap.add_argument('--step', type=int, default=60, help='us from 1500, 30 to 150 (default 60)')
    ap.add_argument('--seconds', type=float, default=6.0, help='each way (default 6, up to 15)')
    ap.add_argument('--relay-wait', type=float, default=12.0,
                    help='s of 1500 after the relay came on (default 12)')
    ap.add_argument('--only', choices=FIELDS, help='turn this one alone')
    ap.add_argument('--boat', default='azure')
    args = ap.parse_args()
    if not 30 <= args.step <= 150:
        ap.error('--step is 30 to 150')
    if not 1 <= args.seconds <= 15 or args.relay_wait < 11:
        ap.error('--seconds is 1 to 15, --relay-wait 11 or more (fc_bridge holds for 10)')

    def end(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, end)
    signal.signal(signal.SIGHUP, end)          # the SSH connection is gone
    return run(Boat(args.boat), args.step, not args.no_motors,
               (args.only,) if args.only else FIELDS, args.seconds, args.relay_wait)


if __name__ == '__main__':
    sys.exit(main())
