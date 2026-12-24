"""
What the boat records and where it goes (boat.launch.py, usv_nodes.perception). ROS-free.

Two files a run, of one name: /ws/bags/<name> (rosbag2: every topic of BOAT_TOPICS and the
nodes' log) and /ws/videos/<name>.svo2 (the ZED's own film: both lenses and its sensors, so
depth and YOLO can be run over it again; ws/tools/svo_export.py makes an mp4 or pictures).
"""

import os
import re
import shutil

# In the boat's namespace. What the simulation records, less the truth it alone has, plus
# what only the boat has (what the flight controller really put out, the two raw headings)
BOAT_TOPICS = (
    'fix', 'speed', 'heading', 'heading/zed', 'heading/fc', 'imu', 'attitude',
    'detections', 'perception/fps', 'map', 'map/markers',
    'nav_status', 'thrusters/pwm', 'thrusters/actual', 'relay_state', 'sensor_fault', 'plan',
    'mission/waypoints', 'task_request', 'task_report', 'peers')
LOG_TOPIC = '/rosout'            # every node's log lines, not in a namespace

NO = ('no', 'none', 'false', 'off')
YES = ('yes', 'auto', 'true', 'on')
MIN_FREE_GB = 10.0               # less: no recording is started
STOP_FREE_GB = 3.0               # less while filming: the film stops, the boat goes on


def choose_name(asked, boat, now, taken=lambda name: False, always=False):
    """
    Return the recording's name, '' = none.

    asked: record:='s text: a name, yes (boat and time), no, '' (as `always`); now: a
    time.struct_time; taken(name): whether there is a recording of that name.
    """
    asked = asked.strip()
    if asked.lower() in NO or not (asked or always):
        return ''
    if asked and asked.lower() not in YES:
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', asked):
            raise ValueError(f'record:={asked}: letters, digits, _ and - only')
        if taken(asked):
            raise ValueError(f'record:={asked}: there is a recording of that name')
        return asked
    name = f'{boat}_{now.tm_year:04d}{now.tm_mon:02d}{now.tm_mday:02d}_' \
           f'{now.tm_hour:02d}{now.tm_min:02d}{now.tm_sec:02d}'
    k, out = 2, name
    while taken(out):            # a computer whose clock starts at the same time every day
        out, k = f'{name}_{k}', k + 1
    return out


def free_path(path):
    """Return path, or name_2.ext, name_3.ext, ... if taken: nothing is overwritten."""
    base, ext = os.path.splitext(path)
    k = 2
    while os.path.exists(path):
        path = f'{base}_{k}{ext}'
        k += 1
    return path


def free_gb(folder):
    return shutil.disk_usage(folder).free / 1e9
