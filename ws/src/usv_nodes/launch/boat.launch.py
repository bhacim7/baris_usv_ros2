"""
The boat's own computer: its nodes, without the simulation.

The whole boat: the camera, the Orange Cube, the map, the navigator and the GCS link. It starts
in MANUAL and, but for outputs:=true, fc_bridge only listens: the navigator's commands go
nowhere (they are recorded).

    ros2 launch usv_nodes boat.launch.py mission:=readiness                a dry run
    ros2 launch usv_nodes boat.launch.py mission:=readiness outputs:=true  THE MOTORS

    outputs:=true          the navigator drives. In MANUAL the transmitter does: nothing is
                           written to the motors. AUTO comes from the GCS, never from here
    mission:=<name>        readiness, marina, roboboat_2027 (empty = the course file's default)
    hint_task1:='11,0'     where a task is, "metres ahead,metres to the left" of the boat as it
    hint_marina:=  hint_task2:=      starts, seen from the shore; empty = it looks for it. The
                           course file's own hints are the simulation's and are left out
    gcs:=192.168.1.10      the GCS on the network; empty = telemetry_bridge.yaml's; no = none
    rfd:=<port>            the radio; empty = the serial adapter that is not the Cube, looked for
                           until it is there; no = none

Recording, with the whole boat always (record:=no: none), else with record:=<name> or yes:

    /ws/bags/<name>            every topic and the nodes' log (ros2 bag info /ws/bags/<name>)
    /ws/videos/<name>.svo2     what the ZED saw, 5 GB an hour or more; video:=false = without
                               (/ws/tools/svo_export.py makes an mp4 or pictures of it)
    record:=pier_1             the name; else azure_<date>_<time>

Parts of it, one by one. No navigator, and fc_bridge only listens (but for outputs:=true).

    ros2 launch usv_nodes boat.launch.py only:=perception     the ZED and YOLO
    ros2 launch usv_nodes boat.launch.py only:=fc             the Orange Cube and its GPS
    ros2 launch usv_nodes boat.launch.py only:=sensors        both, and the map they make
                                                              (/ws/bags/map_<boat>.json)
    ros2 launch usv_nodes boat.launch.py only:=lidar          the 3D lidar's driver, for
                                                              /ws/tools/lidar_check.py (with
                                                              record:= ~1 GB a minute)

    outputs:=true          with only:=fc: fc_bridge drives the motors and the relay, for
                           /ws/tools/motor_test.py. PROPELLERS REMOVED

For the camera, in both:

    look:=1.0              every second the picture with its boxes in /ws/bags/perception.jpg
                           (open it in VS Code); 0 = never
    declination:=-6.0      the venue's (+6 Istanbul, -6 Sarasota); empty = perception.yaml's
    model:=<file.engine>   another model in /models; empty = perception.yaml's
    zed:=<serial number>   which ZED; empty = the only one plugged in, or the one that is not
                           the turret's (its number is in Marine's profile)

The boat's nodes with Gazebo on another computer (phase 7 step 2b):

    PC   : ros2 launch usv_sim sim.launch.py course:=roboboat_2027 boat_nodes:=false
    Thor : ros2 launch usv_nodes boat.launch.py sim:=true auto:=true

Both containers on the same ROS_DOMAIN_ID, which is neither the simulation's (7) nor the
boat's (17), and ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET (docs/daily-startup.md section 16).
NOT with the Orange Cube connected: the simulation's boat and the real one are one name.

    boat:=azure            the boat's name = its namespace
    course:=<file>         the course file whose mission the navigator runs (its buoys are not
                           read: the boat finds them)
    mission:=readiness     one of the file's missions; empty = its default. Give the
                           simulation the same one
    auto:=true             starts in AUTO; else set_manual, as in the simulation. Only here
"""

import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from usv_core import gcs_link, recording, version
from usv_nodes import boat_nodes
import yaml

COURSE = '/ws/src/usv_sim/courses/roboboat_2027.yaml'
BAGS = '/ws/bags'
VIDEOS = '/ws/videos'
NO_RADIO = ('!!! NOT PLUGGED IN (or not seen: pull its USB out and put it back). It is looked '
            'for all the time')
PARTS = ('perception', 'fc', 'sensors', 'lidar')
HINT_ARGS = {task: 'hint_' + task for task in boat_nodes.HINTS}


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    def yes(name):
        return arg(name).lower() == 'true'
    only, outputs = arg('only'), yes('outputs')
    if only and only not in PARTS:
        raise RuntimeError(f'only:={only}: {", ".join(PARTS)}, or nothing for the whole boat')
    if yes('sim') and (only or outputs or arg('record')):
        raise RuntimeError('sim:=true goes without only:=, outputs:= and record:= (the '
                           "simulation's own computer records)")
    if outputs and only not in ('', 'fc'):
        raise RuntimeError('outputs:=true goes with the whole boat, or with only:=fc (the motor '
                           'test on land)')
    if yes('auto') and not yes('sim'):
        raise RuntimeError('auto:=true is for sim:=true: the real boat starts in MANUAL, the '
                           'GCS puts it in AUTO')
    return code_now() + parts(arg, yes, only, outputs)


def code_now():
    """Say which code this is, and when it was pulled but not built (new files, messages)."""
    said = [LogInfo(msg=f'Code: {version.describe()}')]
    if version.stale_build():
        said.append(LogInfo(msg='!!! PULLED AFTER THE LAST BUILD: Ctrl+C, then colcon build '
                            '--symlink-install --packages-select usv_interfaces usv_core '
                            'usv_nodes'))
    return said


def parts(arg, yes, only, outputs):
    profile = boat_nodes.load_profile(arg('boat'))
    os.makedirs(BAGS, exist_ok=True)           # not in git: a new computer has none
    if yes('sim'):
        return with_gazebo(arg, profile)

    name, film, recorder = record(arg, profile, only)
    look = {'snapshot_s': float(arg('look')), 'svo_file': film}
    if arg('declination'):
        look['magnetic_declination_deg'] = float(arg('declination'))
    if arg('model'):
        look['model_file'] = os.path.join('/models', arg('model'))
    if arg('zed'):
        look['camera_serial'] = int(arg('zed'))
    if not only:
        return recorder + whole_boat(arg, profile, outputs, look, name)
    if only == 'lidar':
        return recorder + [boat_nodes.lidar_node(profile)]
    camera = [boat_nodes.heading_node(profile, {}), boat_nodes.perception_node(profile, look)]
    cube = [boat_nodes.fc_node(profile, outputs, motors_wait_for_relay=not outputs)]
    the_map = [boat_nodes.mapper_node(
        profile, [{'drift_tau_s': 1.0}, map_file(profile)], {})]    # as the 2027 mission maps
    return recorder + {'perception': camera, 'fc': cube,
                       'sensors': camera + cube + the_map}[only]


def map_file(profile):
    return {'map_file': os.path.join(BAGS, f'map_{profile.name}.json')}


def record(arg, profile, only):
    """Return the recording's name ('' = none), its film's path and the actions that make it."""
    has_camera = only not in ('fc', 'lidar')

    def taken(name):
        return os.path.exists(os.path.join(BAGS, name)) or \
            os.path.exists(os.path.join(VIDEOS, name + '.svo2'))
    try:
        name = recording.choose_name(arg('record'), profile.name, time.localtime(), taken,
                                     always=not only)
    except ValueError as e:
        raise RuntimeError(str(e))
    if not name:
        return '', '', []
    free = recording.free_gb(BAGS)
    if free < recording.MIN_FREE_GB:
        raise RuntimeError(f'only {free:.1f} GB free on the disk: delete old recordings (after '
                           'copying them), or record:=no')
    bag = os.path.join(BAGS, name)
    film = os.path.join(VIDEOS, name + '.svo2') \
        if has_camera and arg('video').lower() == 'true' else ''
    topics = [f'/{profile.name}/{t}' for t in recording.BOAT_TOPICS] + [recording.LOG_TOPIC]
    if only == 'lidar':
        topics.append(f'/{profile.name}/lidar/points')
    return name, film, [
        LogInfo(msg=f'Recording {bag}' + (f' and {film}' if film else ', no film')
                + f' ({free:.0f} GB free)'),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', bag, '--topics'] + topics,
                       output='screen')]


def mission_of(arg):
    """Return the course file with the mission asked for, and that mission's parameters."""
    with open(arg('course')) as f:
        course = yaml.safe_load(f)
    try:
        course = boat_nodes.choose_mission(course, arg('mission'))
    except ValueError as e:
        raise RuntimeError(f'{arg("course")}: {e}')
    return course, boat_nodes.navigator_overrides(course)


def whole_boat(arg, profile, outputs, look, name):
    course, navigator = mission_of(arg)
    hints = {task: arg(a) for task, a in HINT_ARGS.items()}
    try:
        boat_nodes.set_hints(navigator, hints)
    except ValueError as e:
        raise RuntimeError(str(e))
    navigator['start_manual'] = True
    gcs, rfd = arg('gcs'), arg('rfd')
    gcs = '' if gcs.lower() in recording.NO else gcs or None
    rfd = '' if rfd.lower() in recording.NO else \
        rfd or boat_nodes.find_rfd() or gcs_link.AUTO
    given = ', '.join(f'{t} {h}' for t, h in hints.items() if h) or 'none'
    return [
        LogInfo(msg=f'Boat {profile.name} (number {profile.number}), mission '
                f'{navigator.get("roboboat.mission", "?")}, hints: {given}'),
        LogInfo(msg='MOTORS: the navigator drives them in AUTO, the transmitter in MANUAL. '
                'Starting in MANUAL' if outputs else
                'A DRY RUN: nothing goes to the motors (outputs:=true)'),
        LogInfo(msg='Radio: ' + (NO_RADIO if rfd == gcs_link.AUTO else rfd or 'NONE')),
        boat_nodes.perception_node(profile, look),
        boat_nodes.fc_node(profile, outputs, transmitter_in_manual=True),
        boat_nodes.telemetry_node(profile, boat_nodes.fleet(), rfd, gcs_host=gcs),
    ] + boat_nodes.boat_nodes(profile, [navigator],
                              [boat_nodes.mapper_overrides(course), map_file(profile)], {})


def with_gazebo(arg, profile):
    course, navigator = mission_of(arg)
    navigator['start_manual'] = arg('auto').lower() != 'true'
    return [LogInfo(msg=f'Boat {profile.name} (number {profile.number}), mission '
                    f'{navigator.get("roboboat.mission", "?")}, the sensors from Gazebo')
            ] + boat_nodes.boat_nodes(
                profile, [navigator],
                [boat_nodes.mapper_overrides(course), map_file(profile)],
                {'use_sim_time': True})


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true = the sensors come from Gazebo on another '
                              'computer'),
        DeclareLaunchArgument('only', default_value='',
                              description='perception, fc, sensors or lidar: that part alone; '
                              'empty = the whole boat'),
        DeclareLaunchArgument('outputs', default_value='false',
                              description='true = the motors and the relay are driven: by the '
                              'navigator, or with only:=fc by motor_test.py (propellers '
                              'removed)'),
        DeclareLaunchArgument('record', default_value='',
                              description='the recording: a name, yes (boat and time), no; '
                              'empty = yes for the whole boat, no for a part'),
        DeclareLaunchArgument('video', default_value='true',
                              description="the ZED's film with the recording"),
        DeclareLaunchArgument('gcs', default_value='',
                              description="the GCS's address on the network; empty = "
                              "telemetry_bridge.yaml's; no = none"),
        DeclareLaunchArgument('rfd', default_value='',
                              description="the RFD900x's port; empty = found; no = none"),
        DeclareLaunchArgument('look', default_value='1.0',
                              description='perception: seconds between two pictures in '
                              '/ws/bags/perception.jpg; 0 = none'),
        DeclareLaunchArgument('declination', default_value='',
                              description="perception: the venue's, deg; empty = "
                              "perception.yaml's"),
        DeclareLaunchArgument('model', default_value='',
                              description='perception: an .engine in /models; empty = '
                              "perception.yaml's"),
        DeclareLaunchArgument('zed', default_value='',
                              description="perception: the ZED's serial number; empty = "
                              "the only one plugged in, or the one not the turret's"),
        DeclareLaunchArgument('boat', default_value='azure', description='azure or marine'),
        DeclareLaunchArgument('course', default_value=COURSE,
                              description="the course file (its `mission` is the navigator's)"),
        DeclareLaunchArgument('mission', default_value='',
                              description="one of the course file's missions; empty = its "
                              'default'),
        DeclareLaunchArgument('auto', default_value='false',
                              description='sim:=true: the navigator starts in AUTO'),
    ] + [
        DeclareLaunchArgument(name, default_value='',
                              description=f"{task}: 'ahead,left' in metres from the boat as "
                              'it starts; empty = no hint')
        for task, name in HINT_ARGS.items()
    ] + [
        OpaqueFunction(function=setup),
    ])
