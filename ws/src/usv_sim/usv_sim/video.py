"""
Timing and file names of the simulated ZED video (video:=true). ROS-free, unit tested.

The camera's frames carry Gazebo's time. The video is written at a constant rate of that
time, so it plays at the boat's own speed however slowly Gazebo ran.
"""

import os


class FrameClock:
    """How many times each camera frame goes into a constant-rate video."""

    def __init__(self, fps):
        if fps <= 0:
            raise ValueError(f'fps {fps}: must be above 0')
        self.fps = float(fps)
        self.start = None
        self.written = 0

    def copies(self, stamp_s):
        """Return the copies of the frame taken at stamp_s: 0 too early, 2+ after a gap."""
        if self.start is None:
            self.start = stamp_s
        due = int((stamp_s - self.start) * self.fps + 0.5) + 1
        n = max(0, due - self.written)
        self.written += n
        return n


def free_path(folder, name):
    """Return folder/name.mp4, or name_2, name_3, ... if taken: a video is never overwritten."""
    path = os.path.join(folder, name + '.mp4')
    k = 2
    while os.path.exists(path):
        path = os.path.join(folder, f'{name}_{k}.mp4')
        k += 1
    return path
