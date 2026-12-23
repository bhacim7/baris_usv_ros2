"""
The ZED's IMU in the boat's axes. ROS-free.

The SDK's default axes (IMAGE): x right, y down, z ahead. The boat's (ROS): x ahead, y left,
z up. Measured on Azure's ZED 2i, level and at rest (2026-12-23): acceleration 0.0, -9.8, 0.2,
i.e. up is -y.
"""

import math


def to_boat(v):
    """Return a vector of the camera's axes in the boat's."""
    x, y, z = v
    return z, -x, -y


def up_from_orientation(q):
    """Return where up is, in the camera's axes, from the IMU's orientation (x, y, z, w)."""
    x, y, z, w = q
    # The world's up, (0, -1, 0) in IMAGE axes, turned back into the camera's: minus the
    # second row of the rotation matrix
    return (-2.0 * (x * y + w * z), -(1.0 - 2.0 * (x * x + z * z)), -2.0 * (y * z - w * x))


def roll_pitch_deg(up):
    """
    Return (roll, pitch) in degrees from up in the camera's axes.

    ROS signs: roll + = starboard down, pitch + = bow down.
    """
    x, y, z = to_boat(up)
    return math.degrees(math.atan2(y, z)), math.degrees(math.atan2(-x, math.hypot(y, z)))
