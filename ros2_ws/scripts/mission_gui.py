#!/usr/bin/env python3
import argparse
import json
import math
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import yaml

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

WS_DIR = "/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
MAPS = {
    "saban": os.path.join(WS_DIR, "maps", "map_saban.yaml"),
    "phong": os.path.join(WS_DIR, "maps", "map_phong.yaml"),
}

ACTIONS = [
    ("wiggle_1", "Lắc báo hiệu 1 lần (Trái - Phải)"),
    ("wiggle_2", "Lắc báo hiệu 2 lần (Trái - Phải x2)"),
    ("stop_only", "Dừng tại chỗ (Không xoay)"),
]
ACTION_LABELS = dict(ACTIONS)
LABEL_TO_ACTION = {v: k for k, v in ACTIONS}

CANVAS_SIZE = 560
WIGGLE_ANGLE_RAD = 0.30   # ~17 do moi ben
SPIN_TIMEOUT_SEC = 12.0   # Gioi han thoi gian xoay tranh treo
GOAL_TIMEOUT_SEC = 50.0   # Gioi han thoi gian di chuyen 1 tram


def load_pgm_photoimage(pgm_path: str, scale: float):
    """Doc anh PGM (P5/P2) va phong to theo ty le scale ma khong can thu vien ngoai."""
    with open(pgm_path, "rb") as f:
        magic = f.readline().strip()
        if magic not in (b"P5", b"P2"):
            raise ValueError(f"Dinh dang PGM khong ho tro: {magic}")

        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                break
            line = line.split(b"#")[0].strip()
            if line:
                tokens.extend(line.split())

        w, h, maxval = int(tokens[0]), int(tokens[1]), int(tokens[2])
        if magic == b"P5":
            raw = f.read(w * h)
        else:
            vals = []
            for line in f:
                line = line.split(b"#")[0].strip()
                if line:
                    vals.extend(int(x) for x in line.split())
            raw = bytes(vals[: w * h])

    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))

    if maxval != 255 and maxval > 0:
        gray = bytes(min(255, int(b * 255 / maxval)) for b in raw)
    else:
        gray = raw

    out = bytearray(new_w * new_h * 3)
    idx = 0
    for ny in range(new_h):
        sy = min(h - 1, int(ny / scale))
        row_offset = sy * w
        for nx in range(new_w):
            sx = min(w - 1, int(nx / scale))
            v = gray[row_offset + sx]
            out[idx] = v
            out[idx + 1] = v
            out[idx + 2] = v
            idx += 3

    header = f"P6\n{new_w} {new_h}\n255\n".encode("ascii")
    photo = tk.PhotoImage(data=header + bytes(out))
    return photo, w, h, new_w, new_h


class MapMonitorNode(Node):
    """Node phu tren luong giao dien de nhan /amcl_pose, gui /initialpose va phanh khan cap."""
    def __init__(self):
        super().__init__("mission_gui_monitor")
        self.robot_pose = None  # (x, y, yaw)
        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._amcl_cb,
            amcl_qos
        )
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.robot_pose = (p.x, p.y, yaw)

    def publish_initial_pose(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self.init_pub.publish(msg)

    def publish_zero_vel(self):
        self.cmd_vel_pub.publish(Twist())


class MissionGUI:
    def __init__(self, root: tk.Tk, default_mode: str = "saban"):
        self.root = root
        self.root.title("DIEU PHOI NHIEM VU AMR - CHON DIEM TREN BAN DO")
        self.root.geometry("1060x690")
        self.root.resizable(False, False)
        self.root.configure(bg="#181a1f")

        # Tach rieng Executor cho monitor_node de khong xung dot Global Executor voi BasicNavigator
        self.monitor_node = MapMonitorNode()
        self.monitor_executor = SingleThreadedExecutor()
        self.monitor_executor.add_node(self.monitor_node)

        self.navigator = None
        self.nav2_activated = False

        self.mode_var = tk.StringVar(value=default_mode)
        self.action_var = tk.StringVar(value=ACTIONS[0][1])
        self.return_home_var = tk.BooleanVar(value=True)
        self.loops_var = tk.StringVar(value="1")
        self.cursor_var = tk.StringVar(value="Toa do con tro: (0.00 m, 0.00 m)")

        # Thong so map hien tai
        self.resolution = 0.02
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.map_w = 100
        self.map_h = 100
        self.scale = 1.0
        self.offset_x = 0
        self.offset_y = 0
        self.map_photo = None

        # Danh sach tram: [{"x": float, "y": float, "yaw": float, "action": str}, ...]
        self.waypoints = []
        self.drag_start = None
        self.temp_drag_line = None

        # Luong thuc thi nhiem vu
        self.is_running = False
        self.stop_requested = False
        self.ui_queue = queue.Queue()

        self._build_ui()
        self.load_map(default_mode)
        self._periodic_update()

    def _build_ui(self):
        # Khung ben trai: Ban do tuong tac
        left_frame = tk.Frame(self.root, bg="#181a1f")
        left_frame.pack(side="left", padx=(14, 8), pady=12, fill="y")

        lbl_map = tk.Label(
            left_frame,
            text="BAN DO TUONG TAC (Bam chuot trai dat tram - Keo de chon huong mui xe)",
            font=("Monospace", 10, "bold"),
            fg="#00ff88",
            bg="#181a1f"
        )
        lbl_map.pack(anchor="w", pady=(0, 6))

        self.canvas = tk.Canvas(
            left_frame,
            width=CANVAS_SIZE,
            height=CANVAS_SIZE,
            bg="#2b2e36",
            highlightthickness=2,
            highlightbackground="#3e4451",
            cursor="crosshair"
        )
        self.canvas.pack()
        self.canvas.bind("<ButtonPress-1>", self._on_canvas_press)
        self.canvas.bind("<B1-Motion>", self._on_canvas_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_canvas_release)
        self.canvas.bind("<Motion>", self._on_canvas_move)

        bottom_info = tk.Frame(left_frame, bg="#181a1f")
        bottom_info.pack(fill="x", pady=(6, 0))

        tk.Label(
            bottom_info,
            textvariable=self.cursor_var,
            font=("Monospace", 10, "bold"),
            fg="#61afef",
            bg="#181a1f"
        ).pack(side="left")

        tk.Label(
            bottom_info,
            text="Chu thich: [+] Goc (0,0)  |  (O) Xe thuc te",
            font=("Monospace", 9),
            fg="#abb2bf",
            bg="#181a1f"
        ).pack(side="right")

        # Khung ben phai: Bang dieu khien
        right_frame = tk.Frame(self.root, bg="#21252b", padx=12, pady=10)
        right_frame.pack(side="right", padx=(6, 14), pady=12, fill="both", expand=True)

        # 1. Chon ban do & khoa goc (0, 0)
        sec1 = tk.LabelFrame(
            right_frame, text=" 1. BAN DO & DINH VI ", font=("Monospace", 10, "bold"),
            fg="#e5c07b", bg="#21252b", padx=8, pady=6
        )
        sec1.pack(fill="x", pady=(0, 8))

        mode_row = tk.Frame(sec1, bg="#21252b")
        mode_row.pack(fill="x")
        tk.Radiobutton(
            mode_row, text="Sa ban (map_saban)", variable=self.mode_var, value="saban",
            command=lambda: self.load_map("saban"),
            font=("Monospace", 10), fg="#ffffff", bg="#21252b", selectcolor="#2c313a",
            activebackground="#21252b", activeforeground="#00ff88"
        ).pack(side="left", padx=(0, 12))
        tk.Radiobutton(
            mode_row, text="Phong that (map_phong)", variable=self.mode_var, value="phong",
            command=lambda: self.load_map("phong"),
            font=("Monospace", 10), fg="#ffffff", bg="#21252b", selectcolor="#2c313a",
            activebackground="#21252b", activeforeground="#00ff88"
        ).pack(side="left")

        tk.Button(
            sec1, text="KHOA VI TRI XE TAI GOC (0, 0)",
            font=("Monospace", 9, "bold"), fg="#ffffff", bg="#3a5f8a",
            activebackground="#4c7cb3", relief="flat", pady=4,
            command=self._set_home_pose
        ).pack(fill="x", pady=(6, 2))

        # 2. Cau hinh hanh dong & Danh sach tram
        sec2 = tk.LabelFrame(
            right_frame, text=" 2. DANH SACH TRAM & HANH DONG ", font=("Monospace", 10, "bold"),
            fg="#e5c07b", bg="#21252b", padx=8, pady=6
        )
        sec2.pack(fill="x", pady=(0, 8))

        tk.Label(
            sec2, text="Hanh dong khi toi diem:", font=("Monospace", 9),
            fg="#dcdfe4", bg="#21252b"
        ).pack(anchor="w")

        action_combo = ttk.Combobox(
            sec2, textvariable=self.action_var,
            values=[label for _, label in ACTIONS],
            state="readonly", font=("Monospace", 9)
        )
        action_combo.pack(fill="x", pady=(2, 6))

        list_frame = tk.Frame(sec2, bg="#21252b")
        list_frame.pack(fill="x")
        scrollbar = tk.Scrollbar(list_frame)
        scrollbar.pack(side="right", fill="y")

        self.wp_listbox = tk.Listbox(
            list_frame, height=7, font=("Monospace", 9),
            bg="#181a1f", fg="#ffffff", selectbackground="#3e4451",
            yscrollcommand=scrollbar.set, borderwidth=0
        )
        self.wp_listbox.pack(side="left", fill="both", expand=True)
        scrollbar.config(command=self.wp_listbox.yview)

        btn_grid = tk.Frame(sec2, bg="#21252b")
        btn_grid.pack(fill="x", pady=(6, 0))

        tk.Button(
            btn_grid, text="Gan hanh dong cho muc chon", font=("Monospace", 9),
            fg="#ffffff", bg="#2c313a", relief="flat", pady=3,
            command=self._apply_action_to_selected
        ).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 4))

        tk.Button(
            btn_grid, text="Xoa tram chon", font=("Monospace", 9),
            fg="#ffffff", bg="#7a3e3e", relief="flat", pady=3,
            command=self._delete_selected
        ).grid(row=1, column=0, sticky="ew", padx=(0, 3))

        tk.Button(
            btn_grid, text="Xoa tat ca", font=("Monospace", 9),
            fg="#ffffff", bg="#5c2b2b", relief="flat", pady=3,
            command=self._clear_all_waypoints
        ).grid(row=1, column=1, sticky="ew", padx=(3, 0))

        tk.Button(
            btn_grid, text="Luu kich ban", font=("Monospace", 9),
            fg="#ffffff", bg="#2c313a", relief="flat", pady=3,
            command=self._save_mission
        ).grid(row=2, column=0, sticky="ew", padx=(0, 3), pady=(4, 0))

        tk.Button(
            btn_grid, text="Mo kich ban", font=("Monospace", 9),
            fg="#ffffff", bg="#2c313a", relief="flat", pady=3,
            command=self._load_mission
        ).grid(row=2, column=1, sticky="ew", padx=(3, 0), pady=(4, 0))

        btn_grid.columnconfigure(0, weight=1)
        btn_grid.columnconfigure(1, weight=1)

        # 3. Tuy chon quay ve & Dieu khien chay
        sec3 = tk.LabelFrame(
            right_frame, text=" 3. VAN HANH & QUAY VE ", font=("Monospace", 10, "bold"),
            fg="#e5c07b", bg="#21252b", padx=8, pady=6
        )
        sec3.pack(fill="x", pady=(0, 8))

        tk.Checkbutton(
            sec3, text="Tu dong quay ve goc (0, 0) sau khi xong",
            variable=self.return_home_var,
            font=("Monospace", 9, "bold"), fg="#98c379", bg="#21252b",
            selectcolor="#2c313a", activebackground="#21252b", activeforeground="#98c379"
        ).pack(anchor="w")

        loop_row = tk.Frame(sec3, bg="#21252b")
        loop_row.pack(fill="x", pady=(4, 6))
        tk.Label(
            loop_row, text="So vong lap (0 = lien tuc):", font=("Monospace", 9),
            fg="#dcdfe4", bg="#21252b"
        ).pack(side="left")
        tk.Entry(
            loop_row, textvariable=self.loops_var, width=5,
            font=("Monospace", 10, "bold"), bg="#181a1f", fg="#ffffff",
            insertbackground="#ffffff", justify="center"
        ).pack(side="left", padx=(6, 0))

        self.btn_start = tk.Button(
            sec3, text="BAT DAU CHAY NHIEM VU",
            font=("Monospace", 10, "bold"), fg="#ffffff", bg="#007a4d",
            activebackground="#009e63", relief="flat", pady=6,
            command=self._start_mission
        )
        self.btn_start.pack(fill="x", pady=(2, 4))

        action_row2 = tk.Frame(sec3, bg="#21252b")
        action_row2.pack(fill="x")

        self.btn_home = tk.Button(
            action_row2, text="QUAY VE (0,0) NGAY",
            font=("Monospace", 9, "bold"), fg="#ffffff", bg="#1a5fb4",
            activebackground="#2a7bde", relief="flat", pady=5,
            command=self._go_home_now
        )
        self.btn_home.pack(side="left", expand=True, fill="x", padx=(0, 3))

        self.btn_stop = tk.Button(
            action_row2, text="DUNG KHAN CAP",
            font=("Monospace", 9, "bold"), fg="#ffffff", bg="#c01c28",
            activebackground="#e01b24", relief="flat", pady=5,
            command=self._emergency_stop
        )
        self.btn_stop.pack(side="right", expand=True, fill="x", padx=(3, 0))

        # 4. Nhat ky trang thai
        self.log_text = tk.Text(
            right_frame, height=6, font=("Monospace", 8),
            bg="#181a1f", fg="#abb2bf", borderwidth=0, state="disabled"
        )
        self.log_text.pack(fill="both", expand=True)

    def log(self, msg: str):
        self.ui_queue.put(("log", msg))

    def _append_log(self, msg: str):
        self.log_text.config(state="normal")
        self.log_text.insert("end", msg + "\n")
        self.log_text.see("end")
        self.log_text.config(state="disabled")

    def load_map(self, mode: str):
        yaml_path = MAPS.get(mode)
        if not yaml_path or not os.path.exists(yaml_path):
            self._append_log(f"[LOI] Khong tim thay file {yaml_path}")
            return

        with open(yaml_path, "r") as f:
            meta = yaml.safe_load(f)

        self.resolution = float(meta["resolution"])
        origin = meta["origin"]
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])

        img_rel = meta["image"]
        pgm_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(yaml_path), img_rel)
        if not os.path.exists(pgm_path):
            self._append_log(f"[LOI] Khong tim thay anh ban do {pgm_path}")
            return

        with open(pgm_path, "rb") as f:
            f.readline()
            tokens = []
            while len(tokens) < 2:
                line = f.readline().split(b"#")[0].strip()
                if line:
                    tokens.extend(line.split())
            raw_w, raw_h = int(tokens[0]), int(tokens[1])

        margin = 20
        avail = CANVAS_SIZE - 2 * margin
        self.scale = min(avail / raw_w, avail / raw_h)
        self.map_photo, self.map_w, self.map_h, new_w, new_h = load_pgm_photoimage(pgm_path, self.scale)
        self.offset_x = (CANVAS_SIZE - new_w) // 2
        self.offset_y = (CANVAS_SIZE - new_h) // 2

        self.waypoints.clear()
        self._refresh_listbox()
        self._redraw_canvas()
        self._append_log(f"[MAP] Da nap {mode}: {self.map_w}x{self.map_h} px ({self.resolution} m/px)")

    def world_to_canvas(self, wx: float, wy: float):
        px = (wx - self.origin_x) / self.resolution - 0.5
        py = (self.map_h - 1) - ((wy - self.origin_y) / self.resolution - 0.5)
        cx = self.offset_x + px * self.scale
        cy = self.offset_y + py * self.scale
        return cx, cy

    def canvas_to_world(self, cx: float, cy: float):
        px = (cx - self.offset_x) / self.scale
        py = (cy - self.offset_y) / self.scale
        wx = self.origin_x + (px + 0.5) * self.resolution
        wy = self.origin_y + ((self.map_h - 1 - py) + 0.5) * self.resolution
        return wx, wy

    def _redraw_canvas(self):
        self.canvas.delete("all")
        if self.map_photo is not None:
            self.canvas.create_image(self.offset_x, self.offset_y, anchor="nw", image=self.map_photo)

        # Ve moc goc HOME (0, 0)
        hx, hy = self.world_to_canvas(0.0, 0.0)
        self.canvas.create_line(hx - 10, hy, hx + 10, hy, fill="#00e5ff", width=2)
        self.canvas.create_line(hx, hy - 10, hx, hy + 10, fill="#00e5ff", width=2)
        self.canvas.create_oval(hx - 5, hy - 5, hx + 5, hy + 5, outline="#00e5ff", width=2)
        self.canvas.create_text(hx + 28, hy - 10, text="HOME (0,0)", fill="#00e5ff", font=("Monospace", 8, "bold"))

        # Ve duong noi va cac tram
        prev_cx, prev_cy = hx, hy
        for idx, wp in enumerate(self.waypoints, start=1):
            cx, cy = self.world_to_canvas(wp["x"], wp["y"])
            self.canvas.create_line(prev_cx, prev_cy, cx, cy, fill="#56b6c2", width=2, dash=(4, 3))
            prev_cx, prev_cy = cx, cy

        if self.waypoints and self.return_home_var.get():
            self.canvas.create_line(prev_cx, prev_cy, hx, hy, fill="#98c379", width=2, dash=(2, 4))

        for idx, wp in enumerate(self.waypoints, start=1):
            cx, cy = self.world_to_canvas(wp["x"], wp["y"])
            yaw = wp["yaw"]
            ax = cx + 22 * math.cos(yaw)
            ay = cy - 22 * math.sin(yaw)
            self.canvas.create_line(cx, cy, ax, ay, fill="#ff5555", width=3, arrow=tk.LAST)
            self.canvas.create_oval(cx - 10, cy - 10, cx + 10, cy + 10, fill="#e5c07b", outline="#181a1f", width=2)
            self.canvas.create_text(cx, cy, text=str(idx), fill="#181a1f", font=("Monospace", 9, "bold"))

        # Ve vi tri xe thuc te tu /amcl_pose
        if self.monitor_node.robot_pose is not None:
            rx, ry, ryaw = self.monitor_node.robot_pose
            rcx, rcy = self.world_to_canvas(rx, ry)
            rax = rcx + 18 * math.cos(ryaw)
            ray = rcy - 18 * math.sin(ryaw)
            self.canvas.create_oval(rcx - 8, rcy - 8, rcx + 8, rcy + 8, fill="#0077ff", outline="#ffffff", width=2)
            self.canvas.create_line(rcx, rcy, rax, ray, fill="#00ff88", width=3, arrow=tk.LAST)

    def _on_canvas_move(self, event):
        wx, wy = self.canvas_to_world(event.x, event.y)
        self.cursor_var.set(f"Toa do con tro: ({wx:+.2f} m, {wy:+.2f} m)")

    def _on_canvas_press(self, event):
        self.drag_start = (event.x, event.y)

    def _on_canvas_drag(self, event):
        if self.drag_start is None:
            return
        if self.temp_drag_line is not None:
            self.canvas.delete(self.temp_drag_line)
        x0, y0 = self.drag_start
        self.temp_drag_line = self.canvas.create_line(
            x0, y0, event.x, event.y, fill="#ff5555", width=2, arrow=tk.LAST
        )

    def _on_canvas_release(self, event):
        if self.drag_start is None:
            return
        if self.temp_drag_line is not None:
            self.canvas.delete(self.temp_drag_line)
            self.temp_drag_line = None

        x0, y0 = self.drag_start
        self.drag_start = None
        wx, wy = self.canvas_to_world(x0, y0)

        dx = event.x - x0
        dy = event.y - y0
        if math.hypot(dx, dy) >= 8:
            yaw = math.atan2(-dy, dx)
        else:
            if self.waypoints:
                px, py = self.waypoints[-1]["x"], self.waypoints[-1]["y"]
            else:
                px, py = 0.0, 0.0
            yaw = math.atan2(wy - py, wx - px) if math.hypot(wx - px, wy - py) > 0.02 else 0.0

        action_code = LABEL_TO_ACTION.get(self.action_var.get(), "wiggle_1")
        self.waypoints.append({"x": round(wx, 3), "y": round(wy, 3), "yaw": yaw, "action": action_code})
        self._refresh_listbox()
        self._redraw_canvas()

    def _refresh_listbox(self):
        self.wp_listbox.delete(0, "end")
        for idx, wp in enumerate(self.waypoints, start=1):
            deg = math.degrees(wp["yaw"])
            act_name = ACTION_LABELS.get(wp["action"], wp["action"])
            self.wp_listbox.insert("end", f"#{idx} ({wp['x']:+.2f},{wp['y']:+.2f}) {deg:+.0f}° | {act_name}")

    def _apply_action_to_selected(self):
        sel = self.wp_listbox.curselection()
        if not sel:
            return
        idx = sel[0]
        self.waypoints[idx]["action"] = LABEL_TO_ACTION.get(self.action_var.get(), "wiggle_1")
        self._refresh_listbox()
        self.wp_listbox.selection_set(idx)

    def _delete_selected(self):
        sel = self.wp_listbox.curselection()
        if not sel:
            return
        self.waypoints.pop(sel[0])
        self._refresh_listbox()
        self._redraw_canvas()

    def _clear_all_waypoints(self):
        self.waypoints.clear()
        self._refresh_listbox()
        self._redraw_canvas()

    def _save_mission(self):
        if not self.waypoints:
            messagebox.showinfo("Thong bao", "Chua co tram nao de luu.")
            return
        path = filedialog.asksaveasfilename(
            initialdir=WS_DIR,
            defaultextension=".json",
            filetypes=[("JSON Mission", "*.json")]
        )
        if not path:
            return
        data = {
            "mode": self.mode_var.get(),
            "return_home": self.return_home_var.get(),
            "loops": self.loops_var.get(),
            "waypoints": self.waypoints,
        }
        with open(path, "w") as f:
            json.dump(data, f, indent=2)
        self._append_log(f"[LUU] Da luu kich ban: {os.path.basename(path)}")

    def _load_mission(self):
        path = filedialog.askopenfilename(
            initialdir=WS_DIR,
            filetypes=[("JSON Mission", "*.json")]
        )
        if not path:
            return
        with open(path, "r") as f:
            data = json.load(f)
        mode = data.get("mode", "saban")
        self.mode_var.set(mode)
        self.load_map(mode)
        self.return_home_var.set(bool(data.get("return_home", True)))
        self.loops_var.set(str(data.get("loops", "1")))
        self.waypoints = data.get("waypoints", [])
        self._refresh_listbox()
        self._redraw_canvas()
        self._append_log(f"[MO] Da nap {len(self.waypoints)} tram tu {os.path.basename(path)}")

    def _set_home_pose(self):
        self.monitor_node.publish_initial_pose(0.0, 0.0, 0.0)
        self._append_log("[DINH VI] Da khoa vi tri xe tai goc (0.00, 0.00, 0°)")

    def _make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.monitor_node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _ensure_navigator(self):
        if self.navigator is None:
            self.navigator = BasicNavigator()
            self.navigator.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, False)])
        if not self.nav2_activated:
            self.log("[CHO] Dang ket noi Nav2 & AMCL...")
            self.navigator.setInitialPose(self._make_pose(0.0, 0.0, 0.0))
            self.navigator.waitUntilNav2Active()
            self.nav2_activated = True
            self.log("[SAN SANG] Nav2 da kich hoat!")

    def _execute_spin_step(self, angle_rad: float) -> bool:
        if self.stop_requested:
            return False
        try:
            self.navigator.spin(spin_dist=float(angle_rad), time_allowance=10)
            t0 = time.time()
            while not self.navigator.isTaskComplete():
                if self.stop_requested or (time.time() - t0 > SPIN_TIMEOUT_SEC):
                    self.navigator.cancelTask()
                    return False
                time.sleep(0.08)
            return self.navigator.getResult() == TaskResult.SUCCEEDED
        except Exception as ex:
            self.log(f"[CANH BAO] Bo qua nhip xoay: {ex}")
            return False

    def _perform_station_action(self, idx: int, action: str):
        if action == "stop_only":
            self.log(f"[TRAM #{idx}] Dung tai cho 1.5s...")
            time.sleep(1.5)
            return

        cycles = 1 if action == "wiggle_1" else 2
        self.log(f"[TRAM #{idx}] Xoay lac bao hieu ({cycles} lan)...")
        for _ in range(cycles):
            if self.stop_requested:
                break
            if not self._execute_spin_step(+WIGGLE_ANGLE_RAD):
                break
            if not self._execute_spin_step(-2.0 * WIGGLE_ANGLE_RAD):
                break
            if not self._execute_spin_step(+WIGGLE_ANGLE_RAD):
                break

    def _goto_target(self, label: str, x: float, y: float, yaw: float) -> bool:
        self.log(f"[CHAY] -> {label} ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+.0f}°)")
        goal = self._make_pose(x, y, yaw)
        self.navigator.goToPose(goal)
        t0 = time.time()
        last_log = 0.0

        while not self.navigator.isTaskComplete():
            if self.stop_requested:
                self.navigator.cancelTask()
                self.log("[DA DUNG] Huy nhiem vu theo lenh nguoi dung.")
                return False

            fb = self.navigator.getFeedback()
            now = time.time()
            if fb and (now - last_log >= 2.0):
                self.log(f"   ... Con cach dich {fb.distance_remaining:.2f} m")
                last_log = now

            if now - t0 > GOAL_TIMEOUT_SEC:
                self.navigator.cancelTask()
                self.log(f"[QUA THOI GIAN] Bo qua {label} do bi chan duong.")
                return False
            time.sleep(0.08)

        res = self.navigator.getResult()
        if res == TaskResult.SUCCEEDED:
            self.log(f"[TOI NOI] Da den {label}!")
            return True
        self.log(f"[THAT BAI] Khong the toi {label}.")
        return False

    def _start_mission(self):
        if self.is_running:
            return
        if not self.waypoints:
            messagebox.showwarning("Chua co diem", "Hay bam chuot len ban do de chon it nhat 1 tram.")
            return
        try:
            loops = int(self.loops_var.get())
        except ValueError:
            loops = 1

        wps_copy = [dict(w) for w in self.waypoints]
        go_home = self.return_home_var.get()

        self.is_running = True
        self.stop_requested = False
        self.btn_start.config(state="disabled")
        self.btn_home.config(state="disabled")

        threading.Thread(
            target=self._mission_worker,
            args=(wps_copy, loops, go_home),
            daemon=True
        ).start()

    def _mission_worker(self, wps, loops: int, go_home: bool):
        total_targets = 0
        succeeded_targets = 0
        failed_targets = 0
        home_ok = True

        try:
            self._ensure_navigator()
            loop_idx = 0
            while not self.stop_requested and (loops == 0 or loop_idx < loops):
                loop_idx += 1
                self.log(f"=== VONG CHAY #{loop_idx} ===")
                for idx, wp in enumerate(wps, start=1):
                    if self.stop_requested:
                        break
                    total_targets += 1
                    ok = self._goto_target(f"Tram #{idx}", wp["x"], wp["y"], wp["yaw"])
                    if ok:
                        succeeded_targets += 1
                        if not self.stop_requested:
                            self._perform_station_action(idx, wp["action"])
                    else:
                        failed_targets += 1

            if go_home and not self.stop_requested:
                self.log("=== QUAY VE DIEM XUAT PHAT (0, 0) ===")
                home_ok = self._goto_target("HOME (0, 0)", 0.0, 0.0, 0.0)

            if not self.stop_requested:
                if failed_targets == 0 and home_ok:
                    self.log(f"[HOAN THANH] Da hoan tat {succeeded_targets}/{total_targets} tram!")
                else:
                    self.log(
                        f"[KET THUC] Dat {succeeded_targets}/{total_targets} tram "
                        f"(That bai/bo qua: {failed_targets}, Ve HOME: {'OK' if home_ok else 'THAT BAI'})."
                    )
        except Exception as e:
            self.log(f"[LOI] {e}")
        finally:
            self.ui_queue.put(("done", None))

    def _go_home_now(self):
        if self.is_running:
            return
        self.is_running = True
        self.stop_requested = False
        self.btn_start.config(state="disabled")
        self.btn_home.config(state="disabled")

        def worker():
            try:
                self._ensure_navigator()
                self._goto_target("HOME (0, 0)", 0.0, 0.0, 0.0)
            except Exception as e:
                self.log(f"[LOI] {e}")
            finally:
                self.ui_queue.put(("done", None))

        threading.Thread(target=worker, daemon=True).start()

    def _emergency_stop(self):
        self.stop_requested = True
        self.monitor_node.publish_zero_vel()
        if self.navigator is not None:
            try:
                self.navigator.cancelTask()
            except Exception:
                pass
        self.log("[DUNG KHAN CAP] Da ngat chuyen dong!")

    def _periodic_update(self):
        if rclpy.ok():
            try:
                self.monitor_executor.spin_once(timeout_sec=0.0)
            except Exception:
                pass

        while not self.ui_queue.empty():
            kind, payload = self.ui_queue.get_nowait()
            if kind == "log":
                self._append_log(payload)
            elif kind == "done":
                self.is_running = False
                self.btn_start.config(state="normal")
                self.btn_home.config(state="normal")

        self._redraw_canvas()
        self.root.after(120, self._periodic_update)

    def on_close(self):
        self.stop_requested = True
        try:
            self.monitor_node.publish_zero_vel()
        except Exception:
            pass
        if self.navigator is not None:
            try:
                self.navigator.cancelTask()
            except Exception:
                pass
        try:
            self.monitor_executor.shutdown(timeout_sec=0.2)
            self.monitor_node.destroy_node()
        except Exception:
            pass
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["saban", "phong"], default="saban")
    args, _ = parser.parse_known_args()

    rclpy.init()
    root = tk.Tk()
    app = MissionGUI(root, default_mode=args.mode)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    try:
        root.mainloop()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
