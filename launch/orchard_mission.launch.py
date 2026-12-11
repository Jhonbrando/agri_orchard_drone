#!/usr/bin/env python3
"""Mision completa: mundo + dron + obstacle_detector + servidor de inspeccion.

  ros2 launch agri_orchard_drone orchard_mission.launch.py rviz:=true
  # sin el sensor ambiental (US-05):  enable_env_sensor:=false
  # diagnostico (US-06):  ros2 topic echo /agri_state
  # en otra terminal:  ros2 run agri_orchard_drone inspect_client
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'agri_orchard_drone'


def generate_launch_description():
    pkg = get_package_share_directory(PKG)
    args = {k: LaunchConfiguration(k) for k in ('use_gui', 'obstacles', 'rviz', 'world')}
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'orchard_world.launch.py')),
        launch_arguments=args.items())
    detector = Node(package=PKG, executable='obstacle_detector', name='obstacle_detector',
                    output='screen')
    inspector = Node(package=PKG, executable='orchard_inspector_server', name='orchard_inspector',
                     output='screen')
    env_sensor = Node(package=PKG, executable='env_sensor_node', name='env_sensor',
                      output='screen',
                      condition=IfCondition(LaunchConfiguration('enable_env_sensor')))
    diagnostics = Node(package=PKG, executable='diagnostics_node', name='diagnostics_node',
                       output='screen',
                       parameters=[{'use_sim_time': True, 'battery_drain_rate': 0.05,
                                    'total_trees': 18}])
    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true'),
        DeclareLaunchArgument('obstacles', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('enable_env_sensor', default_value='true'),
        world, detector, inspector, env_sensor, diagnostics])
