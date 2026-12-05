from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import UnlessCondition
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = '/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws'
    map_yaml_file = os.path.join(ws_dir, 'maps/map_saban.yaml')
    nav2_params_file = os.path.join(ws_dir, 'config/nav2_params.yaml')

    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config_file = os.path.join(ws_dir, 'rviz/nav2.rviz')

    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
        emulate_tty=True
    )

    kaiaai_bringup_dir = get_package_share_directory('kaiaai_bringup')
    kaiaai_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kaiaai_bringup_dir, 'launch', 'physical.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )

    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml_file,
            'params_file': nav2_params_file,
            'use_sim_time': 'false',
            'autostart': 'true', 'use_composition': 'False'
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        condition=UnlessCondition(LaunchConfiguration('headless')),
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    delayed_nav2_and_rviz = TimerAction(
        period=2.5,
        actions=[nav2_bringup_launch, rviz_node]
    )

    urdf_file = os.path.join(ws_dir, 'urdf', 'amr_robot.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': False}]
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        robot_state_publisher_node,
        micro_ros_agent_node,
        kaiaai_bringup_launch,
        delayed_nav2_and_rviz
    ])
