"""
video_recorder: writes what the simulated ZED sees to an mp4 (sim only, video:=true).

The raw left image, nothing drawn on it. Nothing on the boat reads it: fake_perception
still works its boxes out from the course, so the run is the same with and without.

  in   sim/zed/image  sensor_msgs/Image  rgb8, from Gazebo's camera (stamped with its clock)
  out  <folder>/<name>.mp4, at a constant rate of Gazebo's time (usv_sim.video)

The file is finished on Ctrl+C. Gazebo has a video recorder of its own, but it needs a stop
call before the end; without it the mp4 has no index and does not open.
"""

import os
import signal

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from usv_sim.video import FrameClock, free_path

# H.264 first (small files, plays everywhere), MPEG-4 if this OpenCV cannot write it
CODECS = ('avc1', 'mp4v')


class VideoRecorder(Node):

    def __init__(self):
        super().__init__('video_recorder')
        p = self.declare_parameter
        self.folder = p('folder', '/ws/videos').value
        self.name = p('name', 'zed').value
        self.clock_ = FrameClock(p('fps', 30.0).value)
        self.writer = None
        self.path = None
        self.size = None
        # Reliable and a long queue: a frame that waits is better than a frame lost
        self.create_subscription(Image, 'sim/zed/image', self.on_image, 60)
        self.get_logger().info('waiting for the first image')

    def open_file(self, width, height):
        os.makedirs(self.folder, exist_ok=True)
        self.path = free_path(self.folder, self.name)
        for codec in CODECS:
            writer = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*codec),
                                     self.clock_.fps, (width, height))
            if writer.isOpened():
                self.writer, self.size = writer, (width, height)
                self.get_logger().info(f'recording {width}x{height} at {self.clock_.fps:g} '
                                       f'fps ({codec}) to {self.path}')
                return
            writer.release()
        raise RuntimeError(f'cannot write {self.path} with any of {", ".join(CODECS)}')

    def on_image(self, msg):
        if msg.encoding != 'rgb8':
            raise RuntimeError(f'image encoding {msg.encoding}, expected rgb8')
        if self.writer is None:
            self.open_file(msg.width, msg.height)
        copies = self.clock_.copies(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        if not copies:
            return
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
        bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        for _ in range(copies):
            self.writer.write(bgr)

    def close(self):
        if self.writer is None:
            print('video_recorder: no image came, no video', flush=True)
            return
        self.writer.release()
        self.writer = None
        print(f'video_recorder: {self.path}, {self.clock_.written / self.clock_.fps:.1f} s',
              flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = VideoRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C comes twice (terminal and launch): the second must not cut the file short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
