"""
The boat's own computer: its nodes, without the simulation.

Today only with Gazebo on another computer (phase 7 step 2b): the real sensors' nodes,
fc_bridge and perception, are not written yet, so it refuses to start without sim:=true.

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
    auto:=true             starts in AUTO; else set_manual, as in the simulation
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from usv_nodes import boat_nodes
import yaml

COURSE = '/ws/src/usv_sim/courses/roboboat_2027.yaml'


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()
    if arg('sim').lower() != 'true':
        raise RuntimeError('only sim:=true (Gazebo on another computer) for now: fc_bridge '
                           'and perception, the real sensors, are not written yet')
    profile = boat_nodes.load_profile(arg('boat'))
    with open(arg('course')) as f:
        course = yaml.safe_load(f)
    try:
        course = boat_nodes.choose_mission(course, arg('mission'))
    except ValueError as e:
        raise RuntimeError(f'{arg("course")}: {e}')
    navigator = boat_nodes.navigator_overrides(course)
    navigator['start_manual'] = arg('auto').lower() != 'true'
    bags = '/ws/bags'                          # not in git: a new computer has none
    os.makedirs(bags, exist_ok=True)
    mapper = [boat_nodes.mapper_overrides(course),
              {'map_file': os.path.join(bags, f'map_{profile.name}.json')}]
    return [LogInfo(msg=f'Boat {profile.name} (number {profile.number}), mission '
                    f'{navigator.get("roboboat.mission", "?")}, the sensors from Gazebo')
            ] + boat_nodes.boat_nodes(profile, [navigator], mapper, {'use_sim_time': True})


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true = the sensors come from Gazebo on another '
                              'computer'),
        DeclareLaunchArgument('boat', default_value='azure', description='azure or marine'),
        DeclareLaunchArgument('course', default_value=COURSE,
                              description="the course file (its `mission` is the navigator's)"),
        DeclareLaunchArgument('mission', default_value='',
                              description="one of the course file's missions; empty = its "
                              'default'),
        DeclareLaunchArgument('auto', default_value='false',
                              description='true = navigator starts in AUTO'),
        OpaqueFunction(function=setup),
    ])
