"""
lidar_trial: what a 3D lidar on the boat would see (sim only, lidar:=azure; 2026-12-26).

Nothing on the boat reads it: the run is the same with and without (usv_sim.lidar_objects).

  in   sim/lidar/points  sensor_msgs/PointCloud2  Gazebo's lidar, every turn
       sim/imu           sensor_msgs/Imu          roll and pitch (the Fairy has an IMU too)
       fix, heading, map                          to draw it on the boat's own map in RViz
  out  lidar/objects     std_msgs/String          JSON: t (the turn's time, s), n (points
                                                  above the water), objects (lidar_objects)
       lidar/cloud       sensor_msgs/PointCloud2  the points above the water, frame usv_map,
                                                  only while somebody (RViz) listens

  height_m, tilt_deg (parameters)  how it is mounted: as make_course_world.py put it
"""

import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2, PointField
from std_msgs.msg import Float32, String
from usv_core.world_map import enu
from usv_interfaces.msg import LandmarkArray
from usv_sim import lidar_objects

ANTENNA_BEHIND_M = 0.46


def xyz(msg):
    """Return a PointCloud2's points as an n x 3 array."""
    at = {f.name: f.offset for f in msg.fields}
    kind = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                     'offsets': [at['x'], at['y'], at['z']], 'itemsize': msg.point_step})
    p = np.frombuffer(bytes(msg.data), kind)
    return np.stack([p['x'], p['y'], p['z']], axis=1)


class LidarTrial(Node):

    def __init__(self):
        super().__init__('lidar_trial')
        p = self.declare_parameter
        self.mount = (*lidar_objects.MOUNT_M[:2],
                      float(p('height_m', lidar_objects.MOUNT_M[2]).value))
        self.mount_tilt = float(p('tilt_deg', lidar_objects.TILT_DEG).value)
        self.tilt = (0.0, 0.0)
        self.fix = self.heading = self.origin = None
        self.turns = 0
        self.create_subscription(PointCloud2, 'sim/lidar/points', self.on_points, 5)
        self.create_subscription(Imu, 'sim/imu', self.on_imu, 10)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.create_subscription(Float32, 'heading', self.on_heading, 10)
        self.create_subscription(LandmarkArray, 'map', self.on_map, 10)
        self.objects_pub = self.create_publisher(String, 'lidar/objects', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, 'lidar/cloud', 5)
        self.get_logger().info(f'waiting for the lidar: {self.mount[2]:.2f} m above the water, '
                               f'{self.mount_tilt:.0f} deg nose down')

    def on_imu(self, msg):
        q = msg.orientation
        self.tilt = lidar_objects.roll_pitch(q.x, q.y, q.z, q.w)

    def on_fix(self, msg):
        self.fix = (msg.latitude, msg.longitude)

    def on_heading(self, msg):
        self.heading = msg.data

    def on_map(self, msg):
        self.origin = (msg.origin_latitude, msg.origin_longitude)

    def on_points(self, msg):
        points = lidar_objects.level(xyz(msg), *self.tilt, self.mount, self.mount_tilt)
        found = lidar_objects.objects(points, self.mount)
        above = points[points[:, 2] > lidar_objects.ABOVE_WATER_M]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.objects_pub.publish(String(data=json.dumps(
            {'t': round(t, 3), 'n': len(above), 'objects': found}, separators=(',', ':'))))
        self.turns += 1
        if self.turns == 1 or self.turns % 300 == 0:
            self.get_logger().info(f'lidar: {len(points)} points a turn, {len(above)} above the '
                                   f'water, {len(found)} objects')
        if self.cloud_pub.get_subscription_count() and None not in (self.fix, self.heading,
                                                                    self.origin):
            self.draw(above, msg.header.stamp)

    def draw(self, points, stamp):
        yaw = math.radians(90.0 - self.heading)
        c, s = math.cos(yaw), math.sin(yaw)
        e, n = enu(*self.fix, *self.origin)
        x = points[:, 0] + ANTENNA_BEHIND_M           # the fix is the antenna's
        out = np.stack([e + c * x - s * points[:, 1], n + s * x + c * points[:, 1],
                        points[:, 2]], axis=1).astype('<f4')
        msg = PointCloud2(height=1, width=len(out), point_step=12, row_step=12 * len(out),
                          is_dense=True, data=out.tobytes(),
                          fields=[PointField(name=a, offset=4 * k, datatype=PointField.FLOAT32,
                                             count=1) for k, a in enumerate('xyz')])
        msg.header.frame_id, msg.header.stamp = 'usv_map', stamp
        self.cloud_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarTrial()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
