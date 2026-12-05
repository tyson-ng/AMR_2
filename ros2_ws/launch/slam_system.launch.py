import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = '/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws'
    slam_params_file = os.path.join(ws_dir, 'config/slam_params.yaml')
    rviz_config_file = os.path.join(ws_dir, 'rviz/slam.rviz')

    # 1. Node micro_ros_agent tiep nhan UDP tu ESP32
    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        arguments=['udp4', '--port', '8888'],
        output='screen',
        emulate_tty=True
    )

    # 2. Launch file kaiaai_bringup (TF tinh va bo giai ma telemetry)
    kaiaai_bringup_dir = get_package_share_directory('kaiaai_bringup')
    kaiaai_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(kaiaai_bringup_dir, 'launch', 'physical.launch.py')
        ),
        launch_arguments={'use_sim_time': 'false'}.items()
    )

    # 3. Launch file SLAM Toolbox (phai dung ten bien 'slam_params_file' tren ROS 2 Jazzy)
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'false'
        }.items()
    )

    # 4. Node RViz2 tu dong nap cau hinh hien thi da luu
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    delayed_slam_and_rviz = TimerAction(
        period=2.5,
        actions=[slam_toolbox_launch, rviz_node]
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
        robot_state_publisher_node,
        micro_ros_agent_node,
        kaiaai_bringup_launch,
        delayed_slam_and_rviz
    ])
