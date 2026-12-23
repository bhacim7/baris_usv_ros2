"""
The nodes that run on the boat's own computer, for the launch files.

One list for both: usv_sim's sim.launch.py (everything on one computer) and boat.launch.py
(the boat's computer alone), so what is tried in simulation is what the boat starts.
"""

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
    return Node(package='usv_nodes', executable='perception', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'perception.yaml'), overrides],
                respawn=True, respawn_delay=2.0)


def fc_node(profile, outputs, motors_wait_for_relay=True):
    """Return the Orange Cube's node; outputs False = it only listens."""
    return Node(package='usv_nodes', executable='fc_bridge', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'fc_bridge.yaml'),
                            {'outputs': outputs,
                             'motors_wait_for_relay': motors_wait_for_relay}],
                respawn=True, respawn_delay=2.0)


def mapper_node(profile, overrides, clock):
    """Return the world map, from power-on (written to map_file on Ctrl+C)."""
    return Node(package='usv_nodes', executable='mapper', namespace=profile.name,
                output='screen',
                parameters=[os.path.join(config_dir(), 'mapper.yaml'), *overrides, clock],
                respawn=True, respawn_delay=2.0)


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
