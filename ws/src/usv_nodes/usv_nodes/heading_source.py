"""heading_source: the heading the navigation steers by.

Replaces the heading selection at the top of the legacy nav loop (nav_process lines
462-471), using usv_core.heading.select_heading:

  /usv/heading/zed  std_msgs/Float32  ZED 2i magnetometer, filtered, declination added
                                      (perception on the boat, fake_perception in simulation)
  /usv/heading/fc   std_msgs/Float32  Orange Cube EKF heading (fc_bridge / sim_bridge)
  /usv/heading      std_msgs/Float32  the selected heading, at the legacy loop rate

Changed from legacy (2026-12-22): a source not heard for max_age_s counts as gone, and
without a heading to steer by nothing is published (a warning says so every 5 s); the
navigator then stops the boat. Legacy published 0.0 (north) before the first ZED sample and the
last value for ever after the ZED had died.

Topic and service names are relative to the boat's namespace (sim.launch.py
boat:=azure|marine): the /usv/... names above are /azure/... on Azure, /marine/... on Marine.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32

from usv_core.heading import current_heading, SOURCES
from usv_core.safety import HEADING_MAX_AGE_S

from usv_nodes.node_time import NodeTime


class HeadingSource(Node):

    def __init__(self):
        super().__init__('heading_source')
        self.source = self.declare_parameter('source', 'ZED').value
        rate_hz = self.declare_parameter('rate_hz', 50.0).value
        self.max_age_s = self.declare_parameter('max_age_s', HEADING_MAX_AGE_S).value
        if self.source not in SOURCES:
            self.get_logger().warn(
                f'unknown source {self.source!r}: legacy falls back to the ZED heading')

        self.time = NodeTime(self)
        self.zed = None               # (value, when heard)
        self.fc = None
        self.create_subscription(Float32, 'heading/zed', self.on_zed, 10)
        self.create_subscription(Float32, 'heading/fc', self.on_fc, 10)
        self.pub = self.create_publisher(Float32, 'heading', 10)
        self.create_timer(1.0 / rate_hz, self.publish, clock=self.time.clock)
        self.get_logger().info(f'heading_source: {self.source} at {rate_hz:.0f} Hz')

    def on_zed(self, msg):
        self.zed = (msg.data, self.now_s())

    def on_fc(self, msg):
        self.fc = (msg.data, self.now_s())

    def now_s(self):
        return self.time.now()

    def current(self, sample):
        """Return a source's value, or None if it was not heard within max_age_s."""
        if sample is None or self.now_s() - sample[1] > self.max_age_s:
            return None
        return sample[0]

    def publish(self):
        heading = current_heading(self.source, self.current(self.zed), self.current(self.fc))
        if heading is None:
            self.get_logger().warn(
                f'no {"heading" if self.source == "FC" else "ZED heading"} for '
                f'{self.max_age_s:.1f} s: publishing none, the boat stops',
                throttle_duration_sec=5.0)
            return
        self.pub.publish(Float32(data=float(heading)))


def main(args=None):
    rclpy.init(args=args)
    node = HeadingSource()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
