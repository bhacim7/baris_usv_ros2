"""
A node's time that the computer's clock being set does not move (2026-12-30).

ROS's own timers and get_clock() go by the computer's clock. The AGX Orin's was put 145 s forward
in the middle of a run (it had started behind and heard an NTP server): tasks would have timed
out. Set back, every timer waits until the clock is where it was: nothing is sent, and
fc_bridge's watch over a silent navigator stands still too.

  NodeTime(node).now()     seconds that only go forward; in the simulation Gazebo's, as before
  NodeTime(node).of(t)     a message's stamp (s, the computer's clock) in that time
  NodeTime(node).clock     for create_timer(..., clock=)
"""

from rclpy.clock import Clock, ClockType


class NodeTime:

    def __init__(self, node):
        self.ros = node.get_clock()
        self.simulated = bool(node.get_parameter('use_sim_time').value)
        self.clock = self.ros if self.simulated else Clock(clock_type=ClockType.STEADY_TIME)

    def now(self):
        return self.clock.now().nanoseconds * 1e-9

    def of(self, stamp_s):
        if self.simulated:
            return stamp_s
        return self.now() - (self.ros.now().nanoseconds * 1e-9 - stamp_s)
