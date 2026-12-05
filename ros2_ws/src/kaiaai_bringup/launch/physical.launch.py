#!/usr/bin/env python3
#
# Copyright 2023-2024 KAIA.AI
# Licensed under the Apache License, Version 2.0

import os
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def make_nodes(context: LaunchContext, robot_model, lidar_model, use_sim_time):
    lidar_model_str = context.perform_substitution(lidar_model)

    telem_package_path = get_package_share_path('kaiaai_telemetry')
    config_telem_path_name = os.path.join(
        telem_package_path,
        'config',
        'telem.yaml')

    parameters = [config_telem_path_name]
    if len(lidar_model_str) > 0:
        parameters.append({'laser_scan.lidar_model': lidar_model_str})

    print('[INFO] Telem config : {}'.format(config_telem_path_name))
    print('[INFO] LiDAR Model  : {}'.format(lidar_model_str))

    return [
        # Node giải mã gói telemetry từ ESP32 thành topic /scan và /odom
        Node(
            package="kaiaai_telemetry",
            executable="telem",
            name="kaiaai_telemetry",
            output="screen",
            parameters=parameters
        ),
        # Khung laser dựng đứng chuẩn REP-103 (roll=0); việc đảo chiều CW->CCW xử lý trong telem.yaml
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_laser',
            arguments=['--x', '0', '--y', '0', '--z', '0.08',
                       '--yaw', '0', '--pitch', '0', '--roll', '0',
                       '--frame-id', 'base_footprint', '--child-frame-id', 'laser']
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='robot_model',
            default_value='',
            description='Robot description package name'
        ),
        DeclareLaunchArgument(
            name='lidar_model',
            default_value='YDLIDAR-X3-PRO',
            choices=['YDLIDAR-X4', 'XIAOMI-LDS02RR', 'YDLIDAR-X2-X2L',
                     '3IROBOTIX-DELTA-2G', 'YDLIDAR-X3-PRO', 'YDLIDAR-X3',
                     'NEATO-XV11', 'SLAMTEC-RPLIDAR-A1', '3IROBOTIX-DELTA-2A',
                     '3IROBOTIX-DELTA-2B', 'LDROBOT-LD14P', 'CAMSENSE-X1',
                     'YDLIDAR-SCL', ''],
            description='LiDAR model'
        ),
        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation clock if true'
        ),
        OpaqueFunction(function=make_nodes, args=[
            LaunchConfiguration('robot_model'),
            LaunchConfiguration('lidar_model'),
            LaunchConfiguration('use_sim_time'),
        ]),
    ])
