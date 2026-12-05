import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ws_dir = '/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws'

    slam_launch_file = os.path.join(ws_dir, 'launch', 'slam_phong.launch.py')
    nav2_params_file = os.path.join(ws_dir, 'config', 'nav2_explore_phong.yaml')
    explore_params_file = os.path.join(ws_dir, 'config', 'explore_phong.yaml')

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_launch_file)
    )

    wait_map_script = """import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

rclpy.init()
node = rclpy.create_node('wait_for_map_node')
received = []
qos = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE
)
node.create_subscription(OccupancyGrid, '/map', lambda msg: received.append(True), qos)
print('[AUTO EXPLORE] Dang cho /map tu SLAM Toolbox...', flush=True)
while rclpy.ok() and not received:
    rclpy.spin_once(node, timeout_sec=0.2)
time.sleep(1.0)
print('[AUTO EXPLORE] Da nhan /map! Dang khoi dong 6 node loi Nav2...', flush=True)
node.destroy_node()
rclpy.shutdown()
"""

    wait_for_map = ExecuteProcess(
        cmd=['python3', '-c', wait_map_script],
        output='screen'
    )

    wait_nav2_script = """import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid

rclpy.init()
node = rclpy.create_node('wait_for_nav2_ready')
costmap_ok = []
qos = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE
)
node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda msg: costmap_ok.append(True), qos)
nav_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

print('[AUTO EXPLORE] Dang cho /global_costmap/costmap va navigate_to_pose...', flush=True)
while rclpy.ok() and (not costmap_ok or not nav_client.wait_for_server(timeout_sec=0.5)):
    rclpy.spin_once(node, timeout_sec=0.2)
time.sleep(1.5)
print('[AUTO EXPLORE] Nav2 da san sang 100%! Bat dau Explore...', flush=True)
node.destroy_node()
rclpy.shutdown()
"""

    wait_for_nav2 = ExecuteProcess(
        cmd=['python3', '-c', wait_nav2_script],
        output='screen'
    )

    nav2_core_nodes = [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}],
            remappings=[('cmd_vel', 'cmd_vel_nav')]
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}]
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}]
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}]
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}]
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[nav2_params_file, {'use_sim_time': False}],
            remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'bond_timeout': 4.0,
                'attempt_respawn_reconnection': True,
                'node_names': [
                    'controller_server',
                    'smoother_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'velocity_smoother'
                ]
            }]
        ),
    ]

    explore_node = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[explore_params_file, {'use_sim_time': False}]
    )

    start_nav = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_map,
            on_exit=nav2_core_nodes + [wait_for_nav2]
        )
    )

    start_explore = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_for_nav2,
            on_exit=[explore_node]
        )
    )

    return LaunchDescription([
        slam_launch,
        wait_for_map,
        start_nav,
        start_explore,
    ])
