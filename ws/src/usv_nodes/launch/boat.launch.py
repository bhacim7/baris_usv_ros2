"""
The boat's own computer: its nodes, without the simulation.

fc_bridge (the Orange Cube) is not written yet, so there is no whole boat to start; it does
one of two things, and refuses anything else.

The camera on its own (phase 7 step 5): perception and heading_source, no thruster command:

    Thor : ros2 launch usv_nodes boat.launch.py only:=perception

    look:=1.0              every second the picture with its boxes in /ws/bags/perception.jpg
                           (open it in VS Code); 0 = never
    declination:=-6.0      the venue's (+6 Istanbul, -6 Sarasota); empty = perception.yaml's
    model:=<file.engine>   another model in /models; empty = perception.yaml's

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
    auto:=true             starts in AUTO; else set_manual, as in the simulation
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from usv_nodes import boat_nodes
import yaml

COURSE = '/ws/src/usv_sim/courses/roboboat_2027.yaml'
BAGS = '/ws/bags'


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()
    sim, only = arg('sim').lower() == 'true', arg('only')
    if sim == bool(only) or only not in ('', 'perception'):
        raise RuntimeError('give only:=perception (the camera on its own) or sim:=true '
                           '(Gazebo on another computer): fc_bridge is not written yet')
    profile = boat_nodes.load_profile(arg('boat'))
    os.makedirs(BAGS, exist_ok=True)           # not in git: a new computer has none
    if only:
        overrides = {'snapshot_s': float(arg('look'))}
        if arg('declination'):
            overrides['magnetic_declination_deg'] = float(arg('declination'))
        if arg('model'):
            overrides['model_file'] = os.path.join('/models', arg('model'))
        return [boat_nodes.heading_node(profile, {}),
                boat_nodes.perception_node(profile, overrides)]
    with open(arg('course')) as f:
        course = yaml.safe_load(f)
    try:
        course = boat_nodes.choose_mission(course, arg('mission'))
    except ValueError as e:
        raise RuntimeError(f'{arg("course")}: {e}')
    navigator = boat_nodes.navigator_overrides(course)
    navigator['start_manual'] = arg('auto').lower() != 'true'
    mapper = [boat_nodes.mapper_overrides(course),
              {'map_file': os.path.join(BAGS, f'map_{profile.name}.json')}]
    return [LogInfo(msg=f'Boat {profile.name} (number {profile.number}), mission '
                    f'{navigator.get("roboboat.mission", "?")}, the sensors from Gazebo')
            ] + boat_nodes.boat_nodes(profile, [navigator], mapper, {'use_sim_time': True})


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true = the sensors come from Gazebo on another '
                              'computer'),
        DeclareLaunchArgument('only', default_value='',
                              description='perception = the ZED and YOLO on their own'),
        DeclareLaunchArgument('look', default_value='1.0',
                              description='only:=perception: seconds between two pictures in '
                              '/ws/bags/perception.jpg; 0 = none'),
        DeclareLaunchArgument('declination', default_value='',
                              description="only:=perception: the venue's, deg; empty = "
                              "perception.yaml's"),
        DeclareLaunchArgument('model', default_value='',
                              description='only:=perception: an .engine in /models; empty = '
                              "perception.yaml's"),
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
