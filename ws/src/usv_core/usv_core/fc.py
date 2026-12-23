"""
The flight controller's side of the boat, without the link itself (usv_nodes.fc_bridge). ROS-free.

  ServoWriteThinning  the legacy USVController.set_servo rule (moved here from
                      usv_sim.actuators, 2026-12-23: the boat and the simulation use the same)
  Outputs             ThrusterPwm -> the DO_SET_SERVO writes to send now: thinning, the
                      command timeout, and no write at all for a message that cannot be meant
  gps_status, position, heading_deg, relay_state    MAVLink fields -> ours

DO_SET_SERVO latches: the FC holds the last value it got, also when this computer is gone.
"""

import math

NEUTRAL = 1500
PWM_MIN, PWM_MAX = 1000, 2000        # outside: not a PWM (a hand-made message is all zeros)
UNKNOWN_16 = 65535                   # MAVLink's "not known" of a uint16

# NavSatStatus
NO_FIX, FIX, SBAS_FIX, GBAS_FIX = -1, 0, 1, 2


class ServoWriteThinning:
    """
    The value the flight controller actually holds for one output channel.

    Same rule as the legacy USVController.set_servo: an update smaller than min_delta_us is
    not sent unless refresh_s passed since the last write; force always goes out.
    """

    def __init__(self, min_delta_us=3, refresh_s=0.5, initial_us=NEUTRAL):
        self.min_delta = min_delta_us
        self.refresh = refresh_s
        self.requested = None          # last value asked for (legacy self.pwms[channel])
        self.held = initial_us         # last value written to the FC
        self.last_tx = None

    def due(self, pwm, now, force=False):
        """Take a value; return whether it is to be written now."""
        prev = self.requested
        self.requested = pwm
        if (not force and prev is not None and self.last_tx is not None
                and abs(pwm - prev) < self.min_delta and (now - self.last_tx) < self.refresh):
            return False
        self.held = pwm
        self.last_tx = now
        return True

    def write(self, pwm, now, force=False):
        self.due(pwm, now, force)
        return self.held


class Outputs:
    """
    What to write to the FC's output channels, and when.

    channels: {field of ThrusterPwm: channel}. command(), neutral() and tick() return
    [(channel, pwm), ...] to write now; tick() is called all the time: without a command for
    timeout_s everything goes to neutral, once at once and then with the usual refresh.

    The motors have no power without the relay and their drivers need some seconds of 1500
    after it (Azure, 2026-12-23): told the relay's state (relay()), command() keeps everything
    but `steer` at 1500 for settle_s after it came on, and, wait_for_relay, while it is off.
    """

    def __init__(self, channels, timeout_s=0.5, min_delta_us=3, refresh_s=0.5,
                 settle_s=0.0, wait_for_relay=False):
        if len(set(channels.values())) != len(channels):
            raise ValueError(f'two outputs on one channel: {channels}')
        self.channels = dict(channels)
        self.timeout_s = timeout_s
        self.writes = {n: ServoWriteThinning(min_delta_us, refresh_s) for n in channels}
        self.heard = None             # when the last command came; None = none yet
        self.silent = True            # neutral because of that
        self.settle_s, self.wait_for_relay = settle_s, wait_for_relay
        self.relay_on = None          # the last known state
        self.settled = -math.inf      # when the motors may turn after the relay came on

    def _write(self, values, now, force):
        return [(self.channels[n], int(v)) for n, v in values.items()
                if self.writes[n].due(int(v), now, force)]

    def relay(self, state, now):
        """
        Take the relay's state (1, 0, None = not known); return whether it just came on.

        Not known changes nothing, and neither does a relay that is on when first heard of:
        this program started later than the motors, perhaps in the middle of a mission.
        """
        if state is None:
            return False
        came_on = bool(state) and self.relay_on is False
        if came_on:
            self.settled = now + self.settle_s
        self.relay_on = bool(state)
        return came_on

    def held(self, now):
        return (self.wait_for_relay and self.relay_on is False) or now < self.settled

    def command(self, values, now, force=False):
        """Take a command {field: pwm}; ValueError if it cannot be meant (nothing is sent)."""
        bad = {n: v for n, v in values.items() if not PWM_MIN <= v <= PWM_MAX}
        if bad:
            raise ValueError(f'not a PWM: {bad}')
        self.heard, self.silent = now, False
        if self.held(now):
            values = {n: v if n == 'steer' else NEUTRAL for n, v in values.items()}
        return self._write(values, now, force)

    def neutral(self, now, force=True):
        return self._write(dict.fromkeys(self.channels, NEUTRAL), now, force)

    def tick(self, now):
        if self.heard is not None and now - self.heard <= self.timeout_s:
            return []
        first, self.silent = not self.silent, True
        return self.neutral(now, force=first)


def gps_status(fix_type):
    """Return NavSatStatus of a GPS_FIX_TYPE; a 2D fix is none to steer by."""
    return {3: FIX, 4: SBAS_FIX, 5: GBAS_FIX, 6: GBAS_FIX}.get(int(fix_type), NO_FIX)


def position(lat_e7, lon_e7, alt_mm):
    return lat_e7 / 1e7, lon_e7 / 1e7, alt_mm / 1000.0


def heading_deg(hdg_cdeg):
    """Return GLOBAL_POSITION_INT.hdg in degrees, None = not known."""
    return None if hdg_cdeg == UNKNOWN_16 else (hdg_cdeg / 100.0) % 360.0


def ground_speed(value):
    """Return a speed (m/s) or None if it is not one (legacy: NaN and above 100 m/s)."""
    value = float(value)
    return abs(value) if math.isfinite(value) and abs(value) < 100.0 else None


def relay_state(present, on, instance=0):
    """Return RELAY_STATUS's word on one relay (0 based): 1 on, 0 off, None no such relay."""
    bit = 1 << instance
    return (1 if int(on) & bit else 0) if int(present) & bit else None
