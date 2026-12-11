#!/usr/bin/env python3
"""Huerto de cacao + dron SJTU (con LiDAR) en el origen. Todo sale de ESTE paquete.

  ros2 launch agri_orchard_drone orchard_world.launch.py              # mundo + dron
  ros2 launch agri_orchard_drone orchard_world.launch.py rviz:=true   # + RViz2 (TF, /scan, camara)
  ros2 launch agri_orchard_drone orchard_world.launch.py obstacles:=false use_gui:=false
  ros2 launch agri_orchard_drone orchard_world.launch.py world:=/ruta/mi_mundo.world
"""
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'agri_orchard_drone'


def _setup(context):
    pkg = get_package_share_directory(PKG)
    gazebo_ros = get_package_share_directory('gazebo_ros')
    lc = context.launch_configurations

    # ---- 1) mundo: plantilla .world.in -> .world con la ruta real de las mallas
    world = lc.get('world', '')
    if not world:
        name = 'orchard_trees.world.in' if lc['obstacles'] == 'true' else 'orchard_trees_clear.world.in'
        world = os.path.join(pkg, 'worlds', name)
    with open(world) as f:
        text = f.read().replace('@MODELS_DIR@', os.path.join(pkg, 'models'))
    out_dir = os.path.join(tempfile.gettempdir(), PKG)
    os.makedirs(out_dir, exist_ok=True)
    world_resolved = os.path.join(out_dir, 'orchard_world_resolved.world')
    with open(world_resolved, 'w') as f:
        f.write(text)
    print('[%s] mundo: %s' % (PKG, world_resolved))

    # ---- 2) URDF: xacro -> descripcion del robot (LiDAR incluido)
    yaml_file = os.path.join(pkg, 'config', 'drone.yaml')
    robot_desc = xacro.process_file(
        os.path.join(pkg, 'urdf', 'sjtu_drone.urdf.xacro'),
        mappings={'params_path': yaml_file}).toxml()
    with open(yaml_file) as f:
        ns = yaml.safe_load(f)['namespace']

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', namespace=ns, output='screen',
             parameters=[{'use_sim_time': True, 'robot_description': robot_desc,
                          'frame_prefix': ns + '/'}],
             arguments=[robot_desc]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', namespace=ns, output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world_resolved, 'verbose': 'true',
                              'extra_gazebo_args': 'verbose'}.items()),
        Node(package=PKG, executable='spawn_drone', arguments=[robot_desc, ns], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0', '0', '0', '0', '0', '0', 'world', ns + '/odom'], output='screen'),
    ]
    if lc.get('use_gui') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, 'launch', 'gzclient.launch.py')),
            launch_arguments={'verbose': 'true'}.items()))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('use_gui', default_value='true', choices=['true', 'false'],
                              description='Abrir gzclient'),
        DeclareLaunchArgument('obstacles', default_value='true', choices=['true', 'false'],
                              description='Obstaculos no mapeados en los pasillos'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Abrir RViz2 con la configuracion de sensores'),
        DeclareLaunchArgument('world', default_value='',
                              description='Mundo propio (.world / .world.in); vacio = huerto'),
        OpaqueFunction(function=_setup),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(pkg, 'rviz', 'drone_sensors.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
