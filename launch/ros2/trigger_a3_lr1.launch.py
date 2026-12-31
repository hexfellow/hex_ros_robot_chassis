#!/usr/bin/env python3
# -*- coding:utf-8 -*-
################################################################
# Copyright 2024 Dong Zhaorui. All rights reserved.
# Author: Dong Zhaorui 847235539@qq.com
# Date  : 2024-09-05
################################################################

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_name = "hex_ros_robot_chassis"

    # args
    robot_host_arg = DeclareLaunchArgument(
        name='robot_host',
        default_value='192.168.1.100',
        description='Robot controller IP address')
    robot_port_arg = DeclareLaunchArgument(
        name='robot_port',
        default_value='8439',
        description='Robot controller WebSocket port')
    rviz_arg = DeclareLaunchArgument(
        name='rviz',
        default_value='false',
        choices=['true', 'false'],
        description='Flag to turn on rviz')
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='Flag to use simulation time (/clock)')

    # robot node
    robot_param_path = FindPackageShare(package_name).find(
        package_name) + '/config/ros2/trigger_a3_lr1_params.yaml'
    robot_node = Node(
        package=package_name,
        executable='hex_ros_robot_trigger_a3_lr1',
        name='hex_ros_robot_trigger_a3_lr1',
        output="screen",
        emulate_tty=True,
        parameters=[
            robot_param_path,
            {
                'robot_host': LaunchConfiguration('robot_host'),
                'robot_port': LaunchConfiguration('robot_port'),
            },
        ],
    )

    # rviz group
    rviz_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('hex_ros_urdf_trigger_a'),
                'launch', 'ros2', 'rviz.launch.py',
            ])),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        robot_host_arg,
        robot_port_arg,
        rviz_arg,
        use_sim_time_arg,
        robot_node,
        rviz_group,
    ])
