"""
Emergency stop latch and the pre-flight check.

EmergencyLatch is a deliberate change from legacy (decided at the start of phase 5). In
legacy, emergency_stop set shared_state['shutdown']: that cycle still ran with normal motor
commands, then the loop ended, its `finally` neutralised and disarmed, and the orchestrator
shut every process down - the program had to be restarted. Under ROS a node that exits can
be respawned, so the stop is a latch instead: the navigator neutralises in the very cycle the
command arrives and stays neutral until it is released. fc_bridge / sim_bridge switch the
motor relay off at the same time; the latch is released by a set_task received while the
relay is on again (ARCHITECTURE.md section 9, see Navigator.set_task).

preflight_ready() is legacy main_orchestrator.pre_flight_check: the mission may start once
the GPS latitude and the heading are both non-zero (and numbers). The fix's quality and the
data's age are checked beside it, before the start and all through the run (2026-12-22):

  usable_fix   a position the boat may steer by: the receiver has a fix, not 0, 0, not NaN
  SensorWatch  how long ago the GPS and the heading were last heard. Legacy steered by the last
               value however old it was: with the GPS or the ZED gone the boat drove on
               blind. Now it stops (NavigatorBase.sensors_ok) until both are heard again.
"""

import math

# Nothing new for this long: that sensor is gone. The GPS comes at 2 Hz and was seen to pause
# for ~1.5 s on the boat (legacy MainSystem2); the heading comes at 50 Hz
FIX_MAX_AGE_S = 2.0
HEADING_MAX_AGE_S = 1.0


class EmergencyLatch:

    def __init__(self):
        self.active = False
        self.reason = None
        self.tripped_at = None

    def trip(self, reason, now=None):
        """Latch the stop; a second trip keeps the first reason and time."""
        if not self.active:
            self.active = True
            self.reason = reason
            self.tripped_at = now

    def reset(self):
        self.active = False
        self.reason = None
        self.tripped_at = None


def preflight_ready(lat, heading):
    """Return True once the GPS fix and the heading have both reported (legacy check)."""
    return math.isfinite(lat) and math.isfinite(heading) and lat != 0.0 and heading != 0.0


def usable_fix(lat, lon, status=0):
    """Return whether a fix may be used (status: NavSatStatus, below 0 = no fix)."""
    return status >= 0 and math.isfinite(lat) and math.isfinite(lon) and \
        (lat, lon) != (0.0, 0.0)


class SensorWatch:
    """How long ago each sensor was heard, against how old it may get."""

    def __init__(self, max_age_s):
        self.max_age_s = dict(max_age_s)      # name -> seconds
        self.heard_at = {}

    def heard(self, name, now):
        self.heard_at[name] = now

    def fault(self, now):
        """Return the sensors not heard lately (or never), '+'-joined; '' = all well."""
        out = []
        for name, limit in self.max_age_s.items():
            at = self.heard_at.get(name)
            if at is not None and now < at:   # the clock went back (Gazebo reset)
                at = self.heard_at[name] = now
            if at is None or now - at > limit:
                out.append(name)
        return '+'.join(out)
