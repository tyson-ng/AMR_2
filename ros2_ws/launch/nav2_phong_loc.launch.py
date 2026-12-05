import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = '/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws'
    kaiaai_bringup_dir = get_package_share_directory('kaiaai_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    slam_loc_params = os.path.join(ws_dir, 'config', 'slam_loc_phong.yaml')
    nav2_params_file = os.path.join(ws_dir, 'config', 'nav2_params_phong.yaml')
    rviz_config_file = os.path.join(ws_dir, 'rviz', 'nav2.rviz')
    scan_filter_script = os.path.join(ws_dir, 'scripts', 'scan_filter.py')
    teleop_script = os.path.join(ws_dir, 'scripts', 'teleop_arrows.py')
    urdf_file = os.path.join(ws_dir, 'urdf', 'amr_robot.urdf')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    physical_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kaiaai_bringup_dir, 'launch', 'physical.launch.py')
        ),
        launch_arguments={'lidar_model': 'YDLIDAR-X3-PRO'}.items()
    )

    scan_filter_node = Node(
        package='rclpy',
        executable='python3',
        name='scan_filter_wrapper',
        output='screen'
    ) if False else None

    from launch.actions import ExecuteProcess
    scan_filter_proc = ExecuteProcess(
        cmd=['python3', scan_filter_script],
        output='screen'
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': False}]
    )

    slam_localization_node = Node(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_loc_params, {'use_sim_time': False}]
    )

    lifecycle_manager_slam = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['slam_toolbox']
        }]
    )

    # Chi goi navigation_launch.py (bo qua amcl va map_server vi slam_toolbox da dam nhiem)
    nav2_navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': nav2_params_file,
            'autostart': 'true'
        }.items()
    )

    filter_mask_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='filter_mask_server',
        output='screen',
        parameters=[nav2_params_file]
    )

    costmap_filter_info_server_node = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',
        output='screen',
        parameters=[nav2_params_file]
    )

    lifecycle_manager_filters_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap_filters',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['filter_mask_server', 'costmap_filter_info_server']
        }]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        condition=UnlessCondition(LaunchConfiguration('headless')),
        output='screen'
    )

    teleop_proc = ExecuteProcess(
        cmd=['python3', teleop_script],
        output='screen'
    )

    delayed_nav2 = TimerAction(
        period=3.0,
        actions=[
            nav2_navigation_launch,
            filter_mask_server_node,
            costmap_filter_info_server_node,
            lifecycle_manager_filters_node,
            rviz_node,
            teleop_proc
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        physical_launch,
        scan_filter_proc,
        robot_state_publisher_node,
        slam_localization_node,
        lifecycle_manager_slam,
        delayed_nav2
    ])
