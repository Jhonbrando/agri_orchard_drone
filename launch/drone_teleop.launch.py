#!/usr/bin/env python3
"""Vuelo manual: abre el teclado en una terminal xterm (requiere xterm).
  Terminal 1: ros2 launch agri_orchard_drone orchard_world.launch.py
  Terminal 2: ros2 launch agri_orchard_drone drone_teleop.launch.py
(o sin xterm: ros2 run agri_orchard_drone teleop)"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package='agri_orchard_drone', executable='teleop', name='teleop', output='screen',
        prefix='xterm -e', namespace='simple_drone')])
