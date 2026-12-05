#!/usr/bin/env python3
import functools
import http.server
import json
import math
import os
import socket
import socketserver
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

WS_DIR = "/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
WEB_DIR = os.path.join(WS_DIR, "web")
STATIONS_FILE = os.path.join(WS_DIR, "config", "web_stations.json")
HTTP_PORT = 8080


def get_lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class WebTelemetryBridge(Node):
    def __init__(self):
        super().__init__("web_telemetry_bridge")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose_pub = self.create_publisher(PoseStamped, "/web/robot_pose", 10)
        self.state_pub = self.create_publisher(String, "/web/mission_state", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.current_goal_handle = None
        self.patrol_thread = None
        self.patrol_stop_event = threading.Event()
        self.mission_status_text = "Sẵn sàng nhận lệnh từ điện thoại"
        self.active_station_name = ""
        self.is_patrolling = False

        self.stations = self._load_stations()

        self.create_subscription(String, "/web/cmd", self._on_web_cmd, 10)
        self.create_timer(0.1, self._publish_robot_pose)
        self.create_timer(0.5, self._publish_mission_state)

        self.get_logger().info(f"WebTelemetryBridge san sang! Truy cap tren dien thoai: http://{get_lan_ip()}:{HTTP_PORT}")

    def _load_stations(self):
        if os.path.exists(STATIONS_FILE):
            try:
                with open(STATIONS_FILE, "r", encoding="utf-8") as f:
                    data = json.load(f)
                if isinstance(data, list):
                    return data
            except Exception as e:
                self.get_logger().warn(f"Khong doc duoc web_stations.json: {e}")
        default_stations = [
            {"id": "origin", "name": "Gốc (0, 0)", "x": 0.0, "y": 0.0, "yaw": 0.0},
            {"id": "st_1", "name": "Trạm 1", "x": 0.45, "y": 0.0, "yaw": 0.0},
            {"id": "st_2", "name": "Trạm 2", "x": 0.45, "y": 0.45, "yaw": 1.57},
            {"id": "st_3", "name": "Trạm 3", "x": 0.0, "y": 0.45, "yaw": 3.14},
        ]
        self._save_stations(default_stations)
        return default_stations

    def _save_stations(self, stations_list):
        os.makedirs(os.path.dirname(STATIONS_FILE), exist_ok=True)
        with open(STATIONS_FILE, "w", encoding="utf-8") as f:
            json.dump(stations_list, f, ensure_ascii=False, indent=2)

    def _publish_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                "map",
                "base_footprint",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.pose.position.x = tf.transform.translation.x
            msg.pose.position.y = tf.transform.translation.y
            msg.pose.position.z = tf.transform.translation.z
            msg.pose.orientation = tf.transform.rotation
            self.pose_pub.publish(msg)
        except TransformException:
            pass

    def _publish_mission_state(self):
        payload = {
            "status": self.mission_status_text,
            "active_station": self.active_station_name,
            "is_patrolling": self.is_patrolling,
            "stations": self.stations,
            "lan_ip": get_lan_ip(),
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.state_pub.publish(msg)

    def _on_web_cmd(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f"Loi cu phap /web/cmd: {e}")
            return

        action = cmd.get("action", "")
        if action == "estop":
            self.emergency_stop()
        elif action == "goto_pose":
            x = float(cmd.get("x", 0.0))
            y = float(cmd.get("y", 0.0))
            yaw = float(cmd.get("yaw", 0.0))
            name = str(cmd.get("name", f"({x:.2f}, {y:.2f})"))
            self.start_single_goal(x, y, yaw, name)
        elif action == "goto_station":
            st_id = cmd.get("id")
            st = next((s for s in self.stations if s["id"] == st_id), None)
            if st:
                self.start_single_goal(st["x"], st["y"], st.get("yaw", 0.0), st["name"])
        elif action == "patrol":
            loop = bool(cmd.get("loop", False))
            ids = cmd.get("ids")
            self.start_patrol(ids=ids, loop=loop)
        elif action == "add_station":
            name = str(cmd.get("name", "")).strip() or f"Trạm {len(self.stations) + 1}"
            x = round(float(cmd.get("x", 0.0)), 3)
            y = round(float(cmd.get("y", 0.0)), 3)
            yaw = round(float(cmd.get("yaw", 0.0)), 3)
            new_st = {"id": f"st_{int(time.time() * 1000)}", "name": name, "x": x, "y": y, "yaw": yaw}
            self.stations.append(new_st)
            self._save_stations(self.stations)
            self.mission_status_text = f"Đã lưu trạm mới: {name} ({x:.2f}, {y:.2f})"
            self._publish_mission_state()
        elif action == "delete_station":
            st_id = cmd.get("id")
            self.stations = [s for s in self.stations if s["id"] != st_id]
            self._save_stations(self.stations)
            self.mission_status_text = "Đã xóa trạm khỏi danh sách"
            self._publish_mission_state()
        elif action == "set_initial_pose":
            x = float(cmd.get("x", 0.0))
            y = float(cmd.get("y", 0.0))
            yaw = float(cmd.get("yaw", 0.0))
            self._send_initial_pose(x, y, yaw)

    def _send_initial_pose(self, x: float, y: float, yaw: float):
        p = PoseWithCovarianceStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = "map"
        p.pose.pose.position.x = x
        p.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        p.pose.pose.orientation.x = qx
        p.pose.pose.orientation.y = qy
        p.pose.pose.orientation.z = qz
        p.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = 0.05
        cov[7] = 0.05
        cov[35] = 0.08
        p.pose.covariance = cov
        self.init_pose_pub.publish(p)
        self.mission_status_text = f"Đã cập nhật vị trí khởi tạo AMCL: ({x:.2f}, {y:.2f})"
        self._publish_mission_state()

    def emergency_stop(self):
        self.patrol_stop_event.set()
        self.is_patrolling = False
        self.active_station_name = ""
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.current_goal_handle = None
        stop_twist = Twist()
        for _ in range(5):
            self.cmd_vel_pub.publish(stop_twist)
            time.sleep(0.02)
        self.mission_status_text = "ĐÃ DỪNG KHẨN CẤP (E-STOP)"
        self._publish_mission_state()

    def _stop_current_task(self):
        self.patrol_stop_event.set()
        if self.patrol_thread is not None and self.patrol_thread.is_alive():
            self.patrol_thread.join(timeout=1.5)
        self.patrol_stop_event.clear()
        self.is_patrolling = False
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.current_goal_handle = None

    def _navigate_blocking(self, x: float, y: float, yaw: float, label: str) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            goal_msg = PoseStamped()
            goal_msg.header.stamp = self.get_clock().now().to_msg()
            goal_msg.header.frame_id = "map"
            goal_msg.pose.position.x = x
            goal_msg.pose.position.y = y
            qx, qy, qz, qw = yaw_to_quat(yaw)
            goal_msg.pose.orientation.x = qx
            goal_msg.pose.orientation.y = qy
            goal_msg.pose.orientation.z = qz
            goal_msg.pose.orientation.w = qw
            self.goal_pub.publish(goal_msg)
            self.mission_status_text = f"Đã gửi tọa độ {label} qua /goal_pose"
            self._publish_mission_state()
            return True

        goal = NavigateToPose.Goal()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = "map"
        goal.pose.position.x = x
        goal.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.orientation.x = qx
        goal.pose.orientation.y = qy
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw

        self.active_station_name = label
        self.mission_status_text = f"Đang di chuyển tới: {label} ({x:.2f}, {y:.2f})"
        self._publish_mission_state()

        send_future = self.nav_client.send_goal_async(goal)
        while not send_future.done() and not self.patrol_stop_event.is_set():
            time.sleep(0.05)
        if self.patrol_stop_event.is_set():
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.mission_status_text = f"Nav2 từ chối điểm đến: {label}"
            self._publish_mission_state()
            return False

        self.current_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        while not res_future.done() and not self.patrol_stop_event.is_set():
            time.sleep(0.1)

        if self.patrol_stop_event.is_set():
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.current_goal_handle = None
            return False

        result = res_future.result()
        self.current_goal_handle = None
        if result is not None and result.status == GoalStatus.STATUS_SUCCEEDED:
            self.mission_status_text = f"Đã đến nơi: {label}"
            self._publish_mission_state()
            return True

        self.mission_status_text = f"Chưa hoàn thành chặng: {label}"
        self._publish_mission_state()
        return False

    def start_single_goal(self, x: float, y: float, yaw: float, label: str):
        self._stop_current_task()

        def worker():
            ok = self._navigate_blocking(x, y, yaw, label)
            if ok:
                self.active_station_name = ""
                self._publish_mission_state()

        self.patrol_thread = threading.Thread(target=worker, daemon=True)
        self.patrol_thread.start()

    def start_patrol(self, ids=None, loop: bool = False):
        self._stop_current_task()
        if ids:
            targets = [s for s in self.stations if s["id"] in ids]
        else:
            targets = list(self.stations)
        if not targets:
            self.mission_status_text = "Danh sách trạm trống!"
            self._publish_mission_state()
            return

        self.is_patrolling = True
        self._publish_mission_state()

        def worker():
            try:
                while not self.patrol_stop_event.is_set():
                    for st in targets:
                        if self.patrol_stop_event.is_set():
                            return
                        ok = self._navigate_blocking(st["x"], st["y"], st.get("yaw", 0.0), st["name"])
                        if not ok or self.patrol_stop_event.is_set():
                            return
                        for _ in range(15):
                            if self.patrol_stop_event.is_set():
                                return
                            time.sleep(0.1)
                    if not loop:
                        break
                if not self.patrol_stop_event.is_set():
                    self.mission_status_text = "Hoàn thành toàn bộ lộ trình tuần tra!"
            finally:
                self.is_patrolling = False
                self.active_station_name = ""
                self._publish_mission_state()

        self.patrol_thread = threading.Thread(target=worker, daemon=True)
        self.patrol_thread.start()


def start_http_server():
    os.makedirs(WEB_DIR, exist_ok=True)
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=WEB_DIR)
    server = ThreadedHTTPServer(("0.0.0.0", HTTP_PORT), handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    return server


def main():
    http_srv = start_http_server()
    rclpy.init()
    node = WebTelemetryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        http_srv.shutdown()


if __name__ == "__main__":
    main()
