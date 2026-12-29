"""
The whole simulation with one command.

    ros2 launch usv_sim sim.launch.py                      # Golcuk course, GUI, running
    ros2 launch usv_sim sim.launch.py paused:=true         # start paused (press play)
    ros2 launch usv_sim sim.launch.py gui:=false           # no Gazebo window (faster)
    ros2 launch usv_sim sim.launch.py course:=<name>       # another usv_sim/courses/<name>.yaml
    ros2 launch usv_sim sim.launch.py start_task:=TASK1_STATE_ENTER   # not the course's own
    ros2 launch usv_sim sim.launch.py navigator:=false     # drive by hand (ros2 topic pub)
    ros2 launch usv_sim sim.launch.py rviz:=true           # also RViz on the world map
    ros2 launch usv_sim sim.launch.py boat:=marine         # the boat's name = its namespace
    ros2 launch usv_sim sim.launch.py course:=roboboat_2027 course_east:=182.5 \
        course_north:=952.2 course_heading:=180    # put the course elsewhere: boat start
                                                   # (Gazebo x, y) and heading; layout follows

RoboBoat 2027 (course:=roboboat_2027): one course file, several starts and missions
    start:=readiness           where the boat starts: before the readiness gates
    start:=competition         the start of the 2027 course: the Task 1 field ahead
    layout:=primer             Task 1 as drawn in the 2027 Primer (the course file's
                               default); layout:=<n> a random field, seed n
    level:=core                Task 1 level with a random layout: core, advanced (the EXIT
                               moves while the boat is in the field), disruptive (and up to
                               two colours swap)
    The marina window lights after the boat has stayed 3 s in the green bay; the water
    hit is, until the turret (roadmap step 7), a course event given by hand:
        ros2 topic pub --once /azure/sim/event std_msgs/msg/String "{data: fire_out}"
    mission:=roboboat_2027     what the navigator runs: the 2027 tasks (the default)
    mission:=readiness         in through both gates and stop: the Proof of Readiness video
    empty = the course file's `default` (competition, roboboat_2027); giving only one of
    start / mission takes the other of its pair (mission:=readiness starts before the gates)

Experiments (phase 5.6), one command each:
    auto:=true                 navigator starts in AUTO (no set_manual call needed)
    record:=<name>             ros2 bag record into /ws/bags/<name> (the topics run_report
                               needs); the name must not exist yet
    compass_offset_deg:=8.0    fake_perception: ZED compass reads 8 deg too high
    detect_prob:=0.5           fake_perception: YOLO finds a buoy in half of the frames
    max_range_m:=10.0          fake_perception: no detections beyond 10 m
  e.g.  ros2 launch usv_sim sim.launch.py auto:=true record:=exp_compass8 compass_offset_deg:=8.0

GCS link (RoboBoat 2027 step 5a):
    link:=true                 telemetry_bridge on the boat, over UDP on this computer (the
                               Ubiquiti network) and a pretend RFD radio (fake_radio.py:
                               /tmp/usv_rfd_gcs for the GCS, /tmp/usv_rfd_<boat> for the
                               boat); talk to it with ws/tools/gcs_cli.py
    follow:=task1              (step 11b, with boats:=azure,marine) Marine waits until
                               Azure says task1 finished (its telemetry, kd), then starts
    no_hints:=marine           these boats (comma list) get none of the course file's hints:
                               they find each task themselves or from where the other boat
                               found it (its telemetry, kf; decided 2026-12-14)

The boat's nodes on the boat's computer, Gazebo here (phase 7 step 2b):
    boat_nodes:=false          no heading_source, mapper, navigator here: boat.launch.py
                               sim:=true starts them on the Thor

Map measurements (phase 6 R1.6):
    survey:=true               no navigator; survey_drive drives the course's survey route
                               from Gazebo's true pose, the same path every run
    seed:=<n>                  the same sensor noise every run (sim_bridge, fake_perception);
                               0 = different every run
    true_distance:=false       RoboBoat detections: ZED depth used as the distance (legacy, D2)
    from_camera:=false         RoboBoat detections: placed from the GPS antenna (legacy, D1)
    add_radius:=false          RoboBoat detections: front of the object, no radius (D6)
  e.g.  ros2 launch usv_sim sim.launch.py course:=roboboat_2027 survey:=true seed:=1 \
            record:=map_base
        then: python3 /ws/tools/map_report.py /ws/bags/map_base --course roboboat_2027

What the ZED would film, as an mp4 (looks only: the boats do not use the image)
    video:=true                a camera at the ZED's left lens on every boat; on Ctrl+C
                               /ws/videos/<record name, else course>_<boat>.mp4, nothing
                               drawn on it, playing at the boat's own speed
    video_fps:=15              fewer frames, if Gazebo gets too slow
    sun:=morning               the light: morning, noon, evening (low sun ahead of the 2027
                               course)
    sky:=cloudy                the weather: clear, cloudy, overcast, storm. One of the two
                               alone goes with noon / clear; neither = VRX's own light
    buoy_base:=mixed           colour under the RoboBuoys: turquoise (RobotX 2026), purple,
                               blue, pink, yellow, or mixed

A 3D lidar on a boat (a trial: a RoboSense Fairy 48; the boat does not steer by it)
    lidar:=azure               with record:=, then ws/tools/lidar_report.py; rviz:=true shows
                               its points on the boat's map
    lidar_height:=0.8          above the water (m), and lidar_tilt:=5 nose down (deg): why
                               these, usv_sim/lidar_objects.py

What starts, in this order:
  1. make_course_world.py builds the world from the course file into /tmp, so the world
     can never be older than the course (no more "remember to regenerate").
  2. When that has finished: Gazebo (ros_gz_sim), ros_gz_bridge, sim_bridge,
     fake_perception, heading_source and navigator, each with its YAML file from config/.
     The navigator also gets the course file's `mission` section (start task, waypoints,
     Task 3 colour). It starts in MANUAL, as on the boat:
         ros2 service call /azure/set_manual std_srvs/srv/SetBool "{data: false}"
     Our nodes restart by themselves if they die (respawn), as on the boat.

The boats (RoboBoat 2027): Azure (AGX Thor) and Marine (AGX Orin). Our nodes and the bridge
run in the boat's namespace, boat:=azure (default) or boat:=marine, so every topic and
service is /azure/... or /marine/... (/azure/fix, /azure/set_manual).
    boats:=azure,marine        both boats in Gazebo (models usv_azure, usv_marine, the
                               second 6 m to the right of the first), each with all its
                               nodes; with link:=true both on the pretend RFD and on UDP
In Gazebo a boat's model is usv_<boat> (topics /usv_<boat>/...).

Clock: every node on the boat side (sim_bridge, fake_perception, heading_source, mapper,
navigator, survey_drive, RViz, the bag) runs on Gazebo's clock (use_sim_time, /clock
bridged once for all boats), so timeouts, holds and rates count simulated seconds however
slowly Gazebo runs (RTF ~68 % one boat, ~34 % two; fleet_s4 2026-12-03: Azure's task1 was
cut at 360 s of wall clock, ~120 s in Gazebo). Paused Gazebo = the boats' time stops too.
telemetry_bridge and the pretend radio stay on the wall clock: they are the radio link,
which works whatever Gazebo does (an emergency stop also while paused).

Ctrl+C stops everything.
"""

import fcntl
import math
import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from usv_core import recording
from usv_nodes import boat_nodes
from usv_sim import course as course_mod
from usv_sim import lidar_objects
from usv_sim import sky as sky_mod
from usv_sim import sun as sun_mod
import yaml

PERCEPTION_KNOBS = ('compass_offset_deg', 'detect_prob', 'max_range_m')
# Measurement-chain fixes of /usv/detections (phase 6 R1.7): launch argument -> parameter
CHAIN_SWITCHES = {'true_distance': 'detection_true_distance',
                  'from_camera': 'detection_from_camera',
                  'add_radius': 'detection_add_radius'}
# What ws/tools/run_report.py reads, plus what is handy to replay (in the boat's namespace)
RECORD_TOPICS = ('nav_status', 'thrusters/pwm', 'sim/navsat', 'sim/imu', 'fix', 'heading',
                 'buoys', 'detections', 'map', 'speed', 'imu', 'map/markers', 'peers',
                 'sensor_fault', 'relay_state', 'task_request', 'task_report')


# Gazebo's clock for the boat-side nodes (see "Clock" above)
SIM_TIME = {'use_sim_time': True}
WATER_DIR = '/tmp/usv_sim_models'       # scripts/make_course_world.py, with sun:=


_lock = []                               # held (open) as long as this launch lives


def only_one():
    """
    Stop here if another simulation is running.

    Two at once share the clock, Gazebo's topics and the files in /tmp: 2026-12-21 Marine's
    launch wrote its course over Azure's, whose camera then saw another field than Gazebo's.
    """
    f = open('/tmp/usv_sim.lock', 'w')
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.close()
        raise RuntimeError('another simulation is running: stop it first (Ctrl+C in its '
                           'terminal). Two boats in one: boats:=azure,marine') from None
    _lock.append(f)


def setup(context):
    only_one()
    share = get_package_share_directory('usv_sim')
    course = LaunchConfiguration('course').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    paused = LaunchConfiguration('paused').perform(context).lower() == 'true'
    # The boats' profiles (usv_nodes/config/boats/<boat>.yaml): a name is a namespace.
    # boats:=azure,marine puts both in Gazebo; else boat:= alone
    names = [b.strip() for b in LaunchConfiguration('boats').perform(context).split(',')
             if b.strip()] or [LaunchConfiguration('boat').perform(context)]
    if len(set(names)) != len(names):
        raise RuntimeError(f'boats:={",".join(names)}: a boat twice')
    profiles = {name: boat_nodes.load_profile(name) for name in names}
    # The boat's own nodes on another computer (boat.launch.py there, phase 7 step 2b)
    elsewhere = LaunchConfiguration('boat_nodes').perform(context).lower() == 'false'
    if elsewhere:
        if len(names) > 1:
            raise RuntimeError('boat_nodes:=false is for one boat (boat:=)')
        for arg in ('auto', 'link', 'survey'):
            if LaunchConfiguration(arg).perform(context).lower() == 'true':
                raise RuntimeError(f'{arg}:=true does nothing with boat_nodes:=false: the '
                                   "boat's nodes are on the other computer (boat.launch.py)")
    boat = names[0]                       # RViz, survey: the first boat

    course_file = os.path.join(share, 'courses', course + '.yaml')
    world_file = os.path.join('/tmp', f'usv_sim_{course}.sdf')
    config = os.path.join(share, 'config')
    nodes_config = os.path.join(get_package_share_directory('usv_nodes'), 'config')

    with open(course_file) as f:
        course_data = yaml.safe_load(f)

    # One start and one mission of the course (roboboat_2027 has several; empty = its
    # default). A start that is not the default, or a course placed elsewhere from the
    # command line: a copy in /tmp, used by the world generator and fake_perception alike
    start = LaunchConfiguration('start').perform(context)
    mission_name = LaunchConfiguration('mission').perform(context)
    survey = LaunchConfiguration('survey').perform(context).lower() == 'true'
    if survey and not start and 'readiness' in course_data.get('starts', {}):
        start = 'readiness'           # the survey route begins at the readiness start
    try:
        course_data = course_mod.select(course_data, start or None, mission_name or None)
    except ValueError as e:
        raise RuntimeError(f'course:={course}: {e}')
    placement = [LaunchConfiguration(n).perform(context)
                 for n in ('course_east', 'course_north', 'course_heading')]
    if any(placement):
        if not all(placement):
            raise RuntimeError('give course_east, course_north and course_heading together')
        course_data.pop('anchor', None)
        course_data['placement'] = {'east': float(placement[0]), 'north': float(placement[1]),
                                    'heading_deg': float(placement[2])}
    # The Task 1 field (RoboBoat 2027): another seed or level
    field_args = {k: LaunchConfiguration(k).perform(context) for k in ('layout', 'level')}
    if any(field_args.values()):
        if 'task1_field' not in course_data:
            raise RuntimeError(f'course:={course} has no task1_field for layout:= / level:=')
        course_data['task1_field'] = dict(course_data['task1_field'])
        if field_args['layout']:
            course_data['task1_field']['layout'] = field_args['layout']
        if field_args['level']:
            course_data['task1_field']['level'] = field_args['level']
    if any(placement) or start or mission_name or any(field_args.values()):
        course_file = os.path.join('/tmp', f'usv_sim_{course}_placed.yaml')
        with open(course_file, 'w') as f:
            yaml.safe_dump(course_data, f, sort_keys=False)

    # The course's mission section on top of navigator.yaml
    navigator_overrides = boat_nodes.navigator_overrides(course_data)
    start_task = LaunchConfiguration('start_task').perform(context)
    if start_task:
        navigator_overrides['start_task'] = start_task
    with_navigator = LaunchConfiguration('navigator').perform(context).lower() == 'true'
    lookahead = LaunchConfiguration('lookahead_m').perform(context)
    if lookahead:
        navigator_overrides['roboboat.drive.lookahead_m'] = float(lookahead)
    channel_lookahead = LaunchConfiguration('channel_lookahead_m').perform(context)
    if channel_lookahead:
        navigator_overrides['roboboat.drive.channel_lookahead_m'] = float(channel_lookahead)
    # The course file's hints are worked out from its layout, i.e. exact; a team member on
    # the shore is metres off. hint_error_m moves each hint that far in a random direction
    # (the same directions for the same seed), to test the boat finds the task itself.
    hint_error = LaunchConfiguration('hint_error_m').perform(context)
    if hint_error and float(hint_error) > 0:
        rng = random.Random(int(LaunchConfiguration('seed').perform(context) or 0) + 7)
        for key in [k for k in navigator_overrides if k.startswith('roboboat.hint.')
                    or k.endswith(('.entry_hint', 'marina.hint', 'sprint.hint'))]:
            text = str(navigator_overrides[key]).strip()
            if not text:
                continue
            ahead, left = (float(v) for v in text.split(','))
            a = rng.uniform(0.0, 2.0 * math.pi)
            navigator_overrides[key] = (f'{ahead + float(hint_error) * math.cos(a):.2f},'
                                        f'{left + float(hint_error) * math.sin(a):.2f}')
    # Boats without the hints: every hint key empty for them (no_hints:=)
    no_hints = [b.strip() for b in LaunchConfiguration('no_hints').perform(context).split(',')
                if b.strip()]
    unhinted = {k: '' for k in navigator_overrides if k.startswith('roboboat.hint.')
                or k.endswith(('.entry_hint', 'marina.hint', 'sprint.hint'))}
    follow = LaunchConfiguration('follow').perform(context).strip()
    if follow and LaunchConfiguration('link').perform(context).lower() != 'true':
        raise RuntimeError('follow:= needs link:=true: the boats hear each other over it')
    navigator_overrides['start_manual'] = \
        LaunchConfiguration('auto').perform(context).lower() != 'true'

    # The declination perception adds is a per-venue setting on the boat (+6 Istanbul,
    # -6 Sarasota); here it follows the course, i.e. a correctly set compass.
    # Experiment knobs: a value given on the command line replaces fake_perception.yaml
    perception_overrides = {
        'course': course,
        'course_file': course_file,
        'magnetic_declination_deg': float(course_data['magnetic_field']['declination_deg']),
    }
    for name in PERCEPTION_KNOBS:
        value = LaunchConfiguration(name).perform(context)
        if value:
            perception_overrides[name] = float(value)
    for arg, param in CHAIN_SWITCHES.items():
        value = LaunchConfiguration(arg).perform(context).lower()
        if value:
            perception_overrides[param] = value == 'true'
    # The 2027 mission maps with the GPS drift taken off (world_map D8); the readiness run
    # (frozen) as it was measured. map_drift:= tries the other
    mapper_overrides = boat_nodes.mapper_overrides(
        course_data, LaunchConfiguration('map_drift').perform(context).lower())
    record = LaunchConfiguration('record').perform(context)
    if survey:
        with_navigator = False        # survey_drive is the only one commanding the thrusters
    seed = LaunchConfiguration('seed').perform(context)
    bridge_overrides = {}
    if seed:
        # Not the same numbers in both nodes; 0 stays 0 (different every run)
        perception_overrides['random_seed'] = int(seed)
        bridge_overrides['random_seed'] = int(seed) + 1000 if int(seed) else 0

    video = LaunchConfiguration('video').perform(context).lower() == 'true'
    video_fps = float(LaunchConfiguration('video_fps').perform(context))
    if video and video_fps <= 0:
        raise RuntimeError(f'video_fps:={video_fps:g}: must be above 0')
    sun = LaunchConfiguration('sun').perform(context).strip()
    if sun and sun not in sun_mod.LOOKS:
        raise RuntimeError(f'sun:={sun}: one of {", ".join(sun_mod.LOOKS)}')
    sky = LaunchConfiguration('sky').perform(context).strip()
    if sky and sky not in sky_mod.SKIES:
        raise RuntimeError(f'sky:={sky}: one of {", ".join(sky_mod.SKIES)}')

    lidars = [b.strip() for b in LaunchConfiguration('lidar').perform(context).split(',')
              if b.strip()]
    if any(b not in names for b in lidars):
        raise RuntimeError(f'lidar:={",".join(lidars)}: not all of them are in this run '
                           f'({",".join(names)})')

    lidar_height, lidar_tilt = (float(LaunchConfiguration(a).perform(context))
                                for a in ('lidar_height', 'lidar_tilt'))

    make_world = ExecuteProcess(
        cmd=['python3', os.path.join(share, 'scripts', 'make_course_world.py'),
             course_file, world_file, ','.join(names)]
        + (['--video-fps', f'{video_fps:g}'] if video else [])
        + (['--sun', sun] if sun else [])
        + (['--sky', sky] if sky else [])
        + (['--lidar', ','.join(lidars),
            '--lidar-mount', f'{lidar_height},{lidar_tilt}'] if lidars else [])
        + ['--buoy-base', LaunchConfiguration('buoy_base').perform(context)],
        output='screen')

    # -r: run at once; -s: server only (no window); -v 3: show gzmsg lines (HullBuoyancy)
    gz_args = ' '.join(['-v 3'] + ([] if paused else ['-r']) + ([] if gui else ['-s'])
                       + [world_file])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    link = LaunchConfiguration('link').perform(context).lower() == 'true'
    with open(os.path.join(config, 'ros_gz_bridge.yaml')) as f:
        bridge_text = f.read()
    # Gazebo's /clock, once for all boats (not in a namespace)
    ours = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')]
    if any(b not in names for b in no_hints):
        raise RuntimeError(f'no_hints:={",".join(no_hints)}: not all of them are in this run '
                           f'({",".join(names)})')
    for k, name in enumerate(names):
        profile = profiles[name]
        # Its Gazebo topics live under /usv_<boat>/ (make_course_world.py)
        bridge_file = os.path.join('/tmp', f'usv_gz_bridge_{name}.yaml')
        with open(bridge_file, 'w') as f:
            f.write(bridge_text.replace('/usv_boat/', f'/usv_{name}/'))
        noise = {}
        if seed and int(seed):
            # Each boat its own noise: the same seed must not make both see alike
            noise = {'random_seed': int(seed) + 100 * k}
        ours += [
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
                 namespace=name, parameters=[{'config_file': bridge_file}], output='screen'),
            Node(package='usv_sim', executable='sim_bridge', namespace=name, output='screen',
                 parameters=[os.path.join(config, 'sim_bridge.yaml'), bridge_overrides,
                             {'random_seed': noise['random_seed'] + 1000} if noise else {},
                             SIM_TIME],
                 respawn=True, respawn_delay=2.0),
            Node(package='usv_sim', executable='fake_perception', namespace=name,
                 output='screen',
                 parameters=[os.path.join(config, 'fake_perception.yaml'),
                             perception_overrides, noise, SIM_TIME],
                 respawn=True, respawn_delay=2.0),
        ]
        if not elsewhere:
            ours += boat_nodes.boat_nodes(
                profile,
                [navigator_overrides,
                 # follow:= (step 11b): the boats after the first wait until it has finished
                 # that task
                 {'roboboat.start_after':
                  f'{names[0]}:{follow}' if follow and name != names[0] else ''},
                 unhinted if name in no_hints else {}] if with_navigator else None,
                [mapper_overrides,
                 {'map_file': os.path.join('/ws/bags', f'map_{course}'
                                           + (f'_{name}' if k else '') + '.json')}],
                SIM_TIME)
        if video:
            # A bridge of its own: the images must not hold up the thrust and the sensors
            image = f'/usv_{name}/zed/image'
            ours += [
                Node(package='ros_gz_bridge', executable='parameter_bridge',
                     name='video_bridge', namespace=name, output='screen',
                     arguments=[f'{image}@sensor_msgs/msg/Image[gz.msgs.Image'],
                     remappings=[(image, f'/{name}/sim/zed/image')]),
                Node(package='usv_sim', executable='video_recorder', namespace=name,
                     output='screen',
                     parameters=[{'name': f'{record or course}_{name}', 'fps': video_fps},
                                 SIM_TIME])]
        if name in lidars:
            points = f'/usv_{name}/lidar/points'
            ours += [
                Node(package='ros_gz_bridge', executable='parameter_bridge',
                     name='lidar_bridge', namespace=name, output='screen',
                     arguments=[f'{points}@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
                     remappings=[(points, f'/{name}/sim/lidar/points')]),
                Node(package='usv_sim', executable='lidar_trial', namespace=name,
                     output='screen',
                     parameters=[{'height_m': lidar_height, 'tilt_deg': lidar_tilt},
                                 SIM_TIME])]
        if link:
            ours.append(boat_nodes.telemetry_node(
                profile, list(profiles.values()), f'/tmp/usv_rfd_{name}',
                gcs_host='127.0.0.1', boat_host='127.0.0.1'))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        # RViz on the map: the markers live in usv_map, tied to RViz's fixed frame 'map'
        ours.append(Node(package='tf2_ros', executable='static_transform_publisher',
                         arguments=['--frame-id', 'map', '--child-frame-id', 'usv_map'],
                         parameters=[SIM_TIME], output='log'))
        # map.rviz shows Azure's markers; another boat gets a copy with its namespace
        rviz_config = os.path.join(nodes_config, 'map.rviz')
        if boat != 'azure' or lidars:
            with open(rviz_config) as f:
                shown = yaml.safe_load(f.read().replace('/azure/', f'/{boat}/'))
            shown['Visualization Manager']['Displays'] += [
                {'Class': 'rviz_default_plugins/PointCloud2', 'Name': f'Lidar {b}',
                 'Enabled': True, 'Value': True, 'Style': 'Points', 'Size (Pixels)': 4,
                 'Color Transformer': 'AxisColor', 'Axis': 'Z', 'Decay Time': 0,
                 'Position Transformer': 'XYZ',
                 'Topic': {'Value': f'/{b}/lidar/cloud', 'Depth': 5,
                           'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
                           'Reliability Policy': 'Reliable'}} for b in lidars]
            rviz_config = os.path.join('/tmp', f'usv_map_{boat}.rviz')
            with open(rviz_config, 'w') as f:
                yaml.safe_dump(shown, f, sort_keys=False)
        ours.append(Node(package='rviz2', executable='rviz2', output='log',
                         arguments=['-d', rviz_config], parameters=[SIM_TIME]))
    if survey:
        with open(os.path.join(config, 'fake_perception.yaml')) as f:
            antenna = yaml.safe_load(f)['/**']['ros__parameters'][
                'gnss_antenna_mount_m']
        ours.append(Node(package='usv_sim', executable='survey_drive', namespace=boat,
                         output='screen',
                         parameters=[{'course': course, 'course_file': course_file,
                                      'gnss_antenna_mount_m': antenna}, SIM_TIME]))
    if record:
        ours.append(ExecuteProcess(
            # Stamped with Gazebo's clock, as the nodes' own times (bag time = sim time)
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o',
                 os.path.join('/ws/bags', record)]
            + [f'/{name}/{topic}' for name in names for topic in RECORD_TOPICS]
            + [f'/{name}/lidar/objects' for name in lidars]
            + [recording.LOG_TOPIC],
            output='screen'))

    start_rest = RegisterEventHandler(OnProcessExit(
        target_action=make_world, on_exit=[gazebo] + ours))

    radio = []
    if link:
        # The pretend RFD network, before the boat's bridge opens its end
        radio.append(ExecuteProcess(
            cmd=['python3', os.path.join(share, 'scripts', 'fake_radio.py'), 'gcs', *names],
            output='screen'))
    return radio + [
        LogInfo(msg=f'Boat {p.name} (number {p.number}, {p.computer}); can: '
                + (', '.join(p.capabilities()) or 'nothing extra'))
        for p in profiles.values()] + [
        # Gazebo's parts find each other inside this computer only. Over the Wi-Fi (its own
        # choice) they print "Network is unreachable" and may lose each other when it drops
        # (2026-12-21). From another terminal: GZ_IP=127.0.0.1 gz topic -l
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        # Our boat model (usv_boat) for Gazebo; VRX and HullBuoyancy paths come from the
        # sourced setup files
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', WATER_DIR),
        make_world,
        start_rest,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value='golcuk_2026_10_14',
                              description='usv_sim/courses/<course>.yaml'),
        DeclareLaunchArgument('boat', default_value='azure',
                              description='azure or marine: the namespace of our nodes'),
        DeclareLaunchArgument('boats', default_value='',
                              description='azure,marine: both boats in Gazebo, side by side; '
                              'empty = boat:= alone'),
        DeclareLaunchArgument('start', default_value='',
                              description="one of the course's starts (roboboat_2027: "
                              "readiness, competition); empty = the course's default"),
        DeclareLaunchArgument('mission', default_value='',
                              description="one of the course's missions (roboboat_2027: "
                              "readiness); empty = the course's default"),
        DeclareLaunchArgument('layout', default_value='',
                              description='Task 1: primer (as drawn) or a random field seed; '
                              "empty = the course file's"),
        DeclareLaunchArgument('level', default_value='',
                              description='Task 1 level: core, advanced, disruptive; empty = '
                              "the course file's"),
        DeclareLaunchArgument('link', default_value='false',
                              description='true = telemetry_bridge over UDP and a pretend '
                              'RFD radio (GCS link)'),
        DeclareLaunchArgument('boat_nodes', default_value='true',
                              description="false = the boat's own nodes run on another "
                              'computer (boat.launch.py sim:=true there)'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='false = Gazebo without a window'),
        DeclareLaunchArgument('paused', default_value='false',
                              description='true = start paused, press play in Gazebo'),
        DeclareLaunchArgument('start_task', default_value='',
                              description="navigator start task; empty = the course's own"),
        DeclareLaunchArgument('navigator', default_value='true',
                              description='false = no navigator, drive with ros2 topic pub'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true = open RViz on the world map'),
        DeclareLaunchArgument('course_east', default_value='',
                              description='boat start x in the Gazebo world (m); the layout '
                              'follows. Give all three course_* or none'),
        DeclareLaunchArgument('course_north', default_value='',
                              description='boat start y in the Gazebo world (m)'),
        DeclareLaunchArgument('course_heading', default_value='',
                              description='boat start heading, compass deg (0 north, 90 east)'),
        DeclareLaunchArgument('auto', default_value='false',
                              description='true = navigator starts in AUTO'),
        DeclareLaunchArgument('record', default_value='',
                              description='bag name under /ws/bags; empty = no recording'),
        DeclareLaunchArgument('video', default_value='false',
                              description='true = film what each ZED sees to '
                              '/ws/videos/<name>_<boat>.mp4'),
        DeclareLaunchArgument('lidar', default_value='',
                              description='boats that carry a 3D lidar (a trial, recorded '
                              'only), e.g. azure'),
        DeclareLaunchArgument('lidar_height', default_value=str(lidar_objects.MOUNT_M[2]),
                              description='the lidar above the water (m)'),
        DeclareLaunchArgument('lidar_tilt', default_value=str(lidar_objects.TILT_DEG),
                              description='the lidar nose down (deg)'),
        DeclareLaunchArgument('video_fps', default_value='30',
                              description='frames per second of video:=true'),
        DeclareLaunchArgument('buoy_base', default_value='turquoise',
                              choices=['turquoise', 'purple', 'blue', 'pink', 'yellow',
                                       'mixed'],
                              description='colour of the foam under the RoboBuoys'),
        DeclareLaunchArgument('sun', default_value='',
                              description='the light: ' + ', '.join(sun_mod.LOOKS)
                              + "; empty = VRX's own"),
        DeclareLaunchArgument('sky', default_value='',
                              description='the weather: ' + ', '.join(sky_mod.SKIES)
                              + "; empty = VRX's own"),
        DeclareLaunchArgument('follow', default_value='',
                              description='a task, e.g. task1: with boats:=azure,marine '
                              'link:=true the later boats start once the first has finished '
                              'it (step 11b); empty = all start at once'),
        DeclareLaunchArgument('map_drift', default_value='',
                              description='true / false: the mapper takes the GPS drift off '
                              '(D8); empty = only for the 2027 mission'),
        DeclareLaunchArgument('survey', default_value='false',
                              description='true = no navigator, survey_drive drives the '
                              "course's survey route from the true pose"),
        DeclareLaunchArgument('lookahead_m', default_value='',
                              description='RoboBoat path following: Pure Pursuit look-ahead '
                              '(m); empty = navigator.yaml'),
        DeclareLaunchArgument('channel_lookahead_m', default_value='',
                              description='RoboBoat: Pure Pursuit look-ahead through the '
                              'Task 2 channel (m); empty = navigator.yaml'),
        DeclareLaunchArgument('no_hints', default_value='',
                              description='RoboBoat: boats (comma list) without the course '
                              "file's hints, e.g. marine"),
        DeclareLaunchArgument('hint_error_m', default_value='',
                              description="RoboBoat: move each of the course file's hints "
                              'this far in a random direction (seeded); empty = exact'),
        DeclareLaunchArgument('seed', default_value='',
                              description='sensor noise seed for sim_bridge and '
                              'fake_perception; empty = YAML value'),
    ] + [
        DeclareLaunchArgument(name, default_value='',
                              description='fake_perception override; empty = YAML value')
        for name in PERCEPTION_KNOBS
    ] + [
        DeclareLaunchArgument(arg, default_value='',
                              description=f'true/false: fake_perception {param}; empty = '
                              'YAML value (true)')
        for arg, param in CHAIN_SWITCHES.items()
    ] + [
        OpaqueFunction(function=setup),
    ])
