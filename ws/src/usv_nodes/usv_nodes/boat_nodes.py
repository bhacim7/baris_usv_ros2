"""
The nodes that run on the boat's own computer, for the launch files.

One list for both: usv_sim's sim.launch.py (everything on one computer) and boat.launch.py
(the boat's computer alone), so what is tried in simulation is what the boat starts.
"""

import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from usv_core import boat as usv_boat
import yaml


def config_dir():
    return os.path.join(get_package_share_directory('usv_nodes'), 'config')


def load_profile(name):
    """Return the boat's profile (config/boats/<name>.yaml): a name is a namespace."""
    boats = os.path.join(config_dir(), 'boats')
    path = os.path.join(boats, name + '.yaml')
    if not os.path.isfile(path):
        known = sorted(f[:-len('.yaml')] for f in os.listdir(boats) if f.endswith('.yaml'))
        raise RuntimeError(f'boat {name}: no such profile; there are {", ".join(known)}')
    with open(path) as f:
        return usv_boat.load(yaml.safe_load(f))


def navigator_overrides(course):
    """
    Return what a course file's `mission` puts on top of navigator.yaml.

    course: the file's dict with one mission (usv_sim.course.select, or choose_mission).
    """
    mission = course.get('mission', {})
    out = {k: v for k, v in mission.items() if k != 'waypoints'}
    out.update({'waypoints.' + name: [float(x) for x in latlon]
                for name, latlon in mission.get('waypoints', {}).items()})
    # The rule book follows the course: RoboBoat classes -> the RoboBoat run (phase 6 R2)
    out['competition'] = 'roboboat' if course.get('classes') == 'roboboat' else 'teknofest'
    return out


def choose_mission(course, name=''):
    """Return the course file's dict with `mission` set to one of its `missions`."""
    missions = course.get('missions')
    if missions is None:
        if name:
            raise ValueError(f'mission {name}: the course has one mission only')
        return course
    name = name or course['default']['mission']
    if name not in missions:
        raise ValueError(f'mission {name}: the course has {", ".join(sorted(missions))}')
    return dict(course, mission=missions[name])


def mapper_overrides(course, map_drift=''):
    """
    Return the mapper's drift setting (world_map D8): only the 2027 mission takes it off.

    map_drift: 'true' / 'false' to try the other; '' = by the mission.
    """
    on = map_drift == 'true' if map_drift else \
        course.get('mission', {}).get('roboboat.mission') == 'roboboat_2027'
    return {'drift_tau_s': 1.0 if on else 0.0}


def heading_node(profile, clock):
    return Node(package='usv_nodes', executable='heading_source', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'heading_source.yaml'), clock],
                respawn=True, respawn_delay=2.0)


def perception_node(profile, overrides):
    """Return the ZED and YOLO; only on the boat (the simulation has fake_perception)."""
    overrides = {'turret_serial': profile.turret_serial(), **overrides}
    return Node(package='usv_nodes', executable='perception', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'perception.yaml'), overrides],
                respawn=True, respawn_delay=2.0)


def fc_node(profile, outputs, motors_wait_for_relay=True, transmitter_in_manual=False):
    """
    Return the Orange Cube's node; outputs False = it only listens.

    transmitter_in_manual: in MANUAL nothing is written, the transmitter drives.
    """
    return Node(package='usv_nodes', executable='fc_bridge', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'fc_bridge.yaml'),
                            {'outputs': outputs,
                             'motors_wait_for_relay': motors_wait_for_relay,
                             'transmitter_in_manual': transmitter_in_manual}],
                respawn=True, respawn_delay=2.0)


def lidar_node(profile):
    """
    Return the 3D lidar's driver, RoboSense's own (docker/Dockerfile.boat); out: lidar/points.

    Without a name: the driver makes several ROS nodes, a name would go to all of them.
    """
    return Node(package='rslidar_sdk', executable='rslidar_sdk_node', namespace=profile.name,
                output='screen',
                parameters=[{'config_path': os.path.join(config_dir(), 'fairy48.yaml')}],
                respawn=True, respawn_delay=2.0)


def mapper_node(profile, overrides, clock):
    """Return the world map, from power-on (written to map_file on Ctrl+C)."""
    return Node(package='usv_nodes', executable='mapper', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'mapper.yaml'), *overrides, clock],
                respawn=True, respawn_delay=2.0)


def fleet():
    """Return the profile of every boat there is (config/boats/*.yaml), by number."""
    names = [os.path.splitext(os.path.basename(f))[0]
             for f in glob.glob(os.path.join(config_dir(), 'boats', '*.yaml'))]
    return sorted((load_profile(n) for n in names), key=lambda p: p.number)


def telemetry_node(profile, boats, serial_port, gcs_host=None, boat_host=None):
    """
    Return the GCS link's node.

    boats: the profiles of the whole fleet (step 12: they hear each other); gcs_host: None =
    telemetry_bridge.yaml's; boat_host: one address for every boat (the simulation), None =
    each profile's.
    """
    own = {'boat_number': profile.number, 'udp_listen_port': profile.udp_port,
           'serial_port': serial_port,
           'peers': ','.join(f'{p.name}={p.number}@{boat_host or p.ip}:{p.udp_port}'
                             for p in boats)}
    if gcs_host is not None:
        own['gcs_host'] = gcs_host
    return Node(package='usv_nodes', executable='telemetry_bridge', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'telemetry_bridge.yaml'), own],
                respawn=True, respawn_delay=2.0)


def find_rfd(ports=None):
    """
    Return the RFD900x radio's port: the one serial adapter that is not the Orange Cube.

    '' = none plugged in; more than one is an error (say which: rfd:=/dev/serial/by-id/...).
    """
    if ports is None:
        ports = glob.glob('/dev/serial/by-id/*')
    ports = sorted(p for p in ports
                   if not any(n in p.lower() for n in ('cube', 'ardupilot', 'hex')))
    if len(ports) > 1:
        raise RuntimeError('more than one serial adapter, say which is the radio (rfd:=...): '
                           + ', '.join(ports))
    return ports[0] if ports else ''


# The course file's hints say where things are in the simulation's course
HINTS = {'task1': 'roboboat.safe_passage.entry_hint', 'marina': 'roboboat.marina.hint',
         'task2': 'roboboat.sprint.hint'}


def set_hints(navigator, given):
    """
    Take the course file's hints out of the navigator's parameters and put in those given.

    given: {task of HINTS: 'ahead_m,left_m' from where the boat starts, '' = none}: what a
    team member on the shore says of the real course.
    """
    for key in navigator:
        if key.startswith('roboboat.hint.') or key in HINTS.values():
            navigator[key] = ''
    for task, text in given.items():
        if not text:
            continue
        try:
            ahead, left = (float(v) for v in text.split(','))
        except ValueError:
            raise ValueError(f"hint_{task}:={text}: ahead,left in metres, e.g. "
                             f"hint_{task}:='11,0'") from None
        navigator[HINTS[task]] = f'{ahead:g},{left:g}'
    return navigator


def boat_nodes(profile, navigator, mapper, clock):
    """
    Return the boat's nodes: heading_source, mapper and (navigator not None) navigator.

    navigator, mapper: lists of parameter dicts on top of the YAML files; clock: the
    parameters every node gets ({'use_sim_time': True} on Gazebo's clock).
    """
    config, name = config_dir(), profile.name
    out = [heading_node(profile, clock), mapper_node(profile, mapper, clock)]
    if navigator is not None:
        # What this boat can do (its profile): the mission manager refuses other tasks
        out.append(Node(package='usv_nodes', executable='navigator', namespace=name,
                        output='screen',
                        parameters=[os.path.join(config, 'navigator.yaml'), navigator[0],
                                    {'boat_capabilities': ','.join(profile.capabilities()),
                                     'boat_number': profile.number},
                                    *navigator[1:], clock],
                        respawn=True, respawn_delay=2.0))
    return out
