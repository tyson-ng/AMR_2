#!/usr/bin/env python3
import os
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

WS_DIR = "/home/son/Son_Data/Workspace/ROS2_Workspace/ros2_project/ros2_ws"
MAPS_DIR = os.path.join(WS_DIR, "maps")
CONFIG_DIR = os.path.join(WS_DIR, "config")
LAUNCH_DIR = os.path.join(WS_DIR, "launch")
SCRIPTS_DIR = os.path.join(WS_DIR, "scripts")

DEFAULT_MAPS = {
    "saban_yaml": "map_saban.yaml",
    "phong_yaml": "map_phong.yaml",
    "phong_posegraph": "map_phong.posegraph",
}

MODES = {
    "slam_saban": {
        "code": "1",
        "title": "Quét Map Sa Bàn (SLAM Thủ Công)",
        "subtitle": "Lái tay phím mũi tên • Lưu .yaml / .pgm",
        "cmd": ["bash", os.path.join(WS_DIR, "run_slam.sh")],
        "group": "slam",
        "map_mode": "saban",
        "map_type": None,
    },
    "slam_phong": {
        "code": "2",
        "title": "Quét Map Phòng Thật (SLAM + Serialize)",
        "subtitle": "Lái tay không gian rộng • Lưu .yaml & .posegraph",
        "cmd": ["bash", os.path.join(WS_DIR, "run_slam_phong.sh")],
        "group": "slam",
        "map_mode": "phong",
        "map_type": None,
    },
    "explore_saban": {
        "code": "2A",
        "title": "Tự Động Khám Phá Sa Bàn (Auto Explore)",
        "subtitle": "SLAM + Nav2 + Frontier tự dò & quay về gốc",
        "cmd": ["bash", os.path.join(WS_DIR, "run_explore_saban.sh")],
        "group": "slam",
        "map_mode": "saban",
        "map_type": None,
    },
    "explore_phong": {
        "code": "2B",
        "title": "Tự Động Khám Phá Phòng (Auto Explore)",
        "subtitle": "Tự động mở rộng bản đồ phòng thật",
        "cmd": ["bash", os.path.join(WS_DIR, "run_explore_phong.sh")],
        "group": "slam",
        "map_mode": "phong",
        "map_type": None,
    },
    "nav_saban": {
        "code": "3",
        "title": "Nav2 Sa Bàn (AMCL + RViz2 3D)",
        "subtitle": "Định vị AMCL trên bản đồ sa bàn đã chọn",
        "cmd": ["bash", os.path.join(WS_DIR, "run_nav.sh")],
        "group": "nav_rviz",
        "map_mode": "saban",
        "map_type": "saban_yaml",
    },
    "nav_phong": {
        "code": "4",
        "title": "Nav2 Phòng (AMCL + Vùng Cấm + RViz2)",
        "subtitle": "Tự động gắn keepout_filter nếu bản đồ có mặt nạ",
        "cmd": ["bash", os.path.join(WS_DIR, "run_nav_phong.sh")],
        "group": "nav_rviz",
        "map_mode": "phong",
        "map_type": "phong_yaml",
    },
    "nav_phong_loc": {
        "code": "5",
        "title": "Nav2 Phòng (Đồ Thị .posegraph + Localization)",
        "subtitle": "Định vị SLAM Toolbox trực tiếp từ file .posegraph",
        "cmd": ["bash", os.path.join(WS_DIR, "run_nav_phong_loc.sh")],
        "group": "nav_rviz",
        "map_mode": "phong",
        "map_type": "phong_posegraph",
    },
    "auto_saban": {
        "code": "6",
        "title": "Tuần Tra Sa Bàn (Headless)",
        "subtitle": "Chạy nhiệm vụ đa điểm không bật RViz2",
        "cmd": ["bash", os.path.join(WS_DIR, "run_mission_gui.sh"), "saban"],
        "group": "headless",
        "map_mode": "saban",
        "map_type": "saban_yaml",
    },
    "auto_phong": {
        "code": "7",
        "title": "Tuần Tra Phòng (Headless)",
        "subtitle": "Chạy nhiệm vụ tuần tra phòng tối ưu tài nguyên",
        "cmd": ["bash", os.path.join(WS_DIR, "run_mission_gui.sh"), "phong"],
        "group": "headless",
        "map_mode": "phong",
        "map_type": "phong_yaml",
    },
}

PALETTE = {
    "bg_root": "#0d1117",
    "bg_panel": "#161b22",
    "bg_card": "#1c222b",
    "bg_card_hover": "#252d3a",
    "bg_card_active": "#132a24",
    "bg_console": "#090c10",
    "border": "#30363d",
    "border_active": "#10b981",
    "text_primary": "#f0f6fc",
    "text_secondary": "#8b949e",
    "text_muted": "#6e7681",
    "accent_blue": "#38bdf8",
    "accent_emerald": "#10b981",
    "accent_amber": "#f59e0b",
    "accent_purple": "#a78bfa",
    "accent_red": "#ef4444",
    "badge_slam": "#1d4ed8",
    "badge_nav": "#047857",
    "badge_auto": "#6d28d9",
}


class AMRControlCenter:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("AMR Control Center — ROS 2 Jazzy Navigation & Mapping")
        self.root.geometry("1140x790")
        self.root.minsize(1020, 720)
        self.root.configure(bg=PALETTE["bg_root"])

        self.active_proc = None
        self.aux_gui_proc = None
        self.web_proc = None
        self.active_mode_key = None
        self.is_switching = False
        self.run_start_ts = None

        self.log_queue = queue.Queue()
        self.all_logs = []
        self.mode_cards = {}

        self.saban_map_var = tk.StringVar()
        self.phong_map_var = tk.StringVar()
        self.posegraph_map_var = tk.StringVar()
        self.filter_error_only = tk.BooleanVar(value=False)
        self.auto_scroll_var = tk.BooleanVar(value=True)

        self._setup_ttk_styles()
        self._build_ui()
        self.refresh_maps(silent=True)
        self._poll_logs()
        self._tick_timer()

    def _setup_ttk_styles(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure(
            "Dark.TCombobox",
            fieldbackground=PALETTE["bg_console"],
            background=PALETTE["bg_card_hover"],
            foreground=PALETTE["text_primary"],
            arrowcolor=PALETTE["accent_blue"],
            bordercolor=PALETTE["border"],
            lightcolor=PALETTE["border"],
            darkcolor=PALETTE["border"],
            padding=5,
        )
        style.map(
            "Dark.TCombobox",
            fieldbackground=[("readonly", PALETTE["bg_console"])],
            foreground=[("readonly", PALETTE["text_primary"])],
            selectbackground=[("readonly", PALETTE["bg_console"])],
            selectforeground=[("readonly", PALETTE["text_primary"])],
        )
        self.root.option_add("*TCombobox*Listbox.background", PALETTE["bg_card"])
        self.root.option_add("*TCombobox*Listbox.foreground", PALETTE["text_primary"])
        self.root.option_add("*TCombobox*Listbox.selectBackground", PALETTE["badge_slam"])
        self.root.option_add("*TCombobox*Listbox.selectForeground", "#ffffff")

    def _build_ui(self):
        header = tk.Frame(
            self.root,
            bg=PALETTE["bg_panel"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=18,
            pady=12,
        )
        header.pack(fill="x", padx=14, pady=(12, 8))

        left_hdr = tk.Frame(header, bg=PALETTE["bg_panel"])
        left_hdr.pack(side="left", fill="y")

        title_row = tk.Frame(left_hdr, bg=PALETTE["bg_panel"])
        title_row.pack(anchor="w")

        tk.Label(
            title_row,
            text=" ROS 2 JAZZY ",
            font=("DejaVu Sans", 9, "bold"),
            fg="#090c10",
            bg=PALETTE["accent_emerald"],
            padx=6,
            pady=2,
        ).pack(side="left", padx=(0, 10))

        tk.Label(
            title_row,
            text="TRUNG TÂM ĐIỀU KHIỂN & VẬN HÀNH AMR",
            font=("DejaVu Sans", 14, "bold"),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_panel"],
        ).pack(side="left")

        tk.Label(
            left_hdr,
            text="Workspace: ros2_ws  •  YDLIDAR-X3-PRO  •  micro-ROS UDP :8888  •  Nav2 + SLAM Toolbox",
            font=("DejaVu Sans", 9),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_panel"],
        ).pack(anchor="w", pady=(4, 0))

        web_hdr = tk.Frame(header, bg=PALETTE["bg_panel"])
        web_hdr.pack(side="right", fill="y", padx=(0, 14))
        self.btn_web = tk.Button(
            web_hdr, text="🌐 WEB ĐIỆN THOẠI: TẮT", font=("DejaVu Sans", 9, "bold"),
            fg=PALETTE["accent_blue"], bg=PALETTE["bg_card_hover"],
            activebackground=PALETTE["border"], activeforeground="#ffffff",
            relief="flat", padx=12, pady=4, cursor="hand2", command=self.toggle_web_remote,
        )
        self.btn_web.pack(anchor="e")
        self.web_ip_var = tk.StringVar(value="Cổng 8080 / 9090")
        tk.Label(web_hdr, textvariable=self.web_ip_var, font=("DejaVu Sans Mono", 8),
                 fg=PALETTE["text_secondary"], bg=PALETTE["bg_panel"]).pack(anchor="e", pady=(5, 0))

        right_hdr = tk.Frame(header, bg=PALETTE["bg_panel"])
        right_hdr.pack(side="right", fill="y")

        self.status_badge = tk.Label(
            right_hdr,
            text=" ● SẴN SÀNG CHỌN CHẾ ĐỘ ",
            font=("DejaVu Sans", 10, "bold"),
            fg="#090c10",
            bg=PALETTE["accent_amber"],
            padx=10,
            pady=4,
        )
        self.status_badge.pack(anchor="e")

        self.timer_var = tk.StringVar(value="Thời gian chạy: 00:00:00")
        tk.Label(
            right_hdr,
            textvariable=self.timer_var,
            font=("DejaVu Sans Mono", 9),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_panel"],
        ).pack(anchor="e", pady=(5, 0))

        map_card = tk.Frame(
            self.root,
            bg=PALETTE["bg_panel"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=14,
            pady=10,
        )
        map_card.pack(fill="x", padx=14, pady=(0, 10))

        map_top = tk.Frame(map_card, bg=PALETTE["bg_panel"])
        map_top.pack(fill="x", pady=(0, 8))

        tk.Label(
            map_top,
            text="BỘ CHỌN BẢN ĐỒ ĐẦU VÀO (CHO CÁC CHẾ ĐỘ NAV2 & TUẦN TRA)",
            font=("DejaVu Sans", 9, "bold"),
            fg=PALETTE["accent_blue"],
            bg=PALETTE["bg_panel"],
        ).pack(side="left")

        self.map_count_var = tk.StringVar(value="")
        tk.Label(
            map_top,
            textvariable=self.map_count_var,
            font=("DejaVu Sans", 9),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_panel"],
        ).pack(side="left", padx=(12, 0))

        tk.Button(
            map_top,
            text="Mở thư mục maps",
            font=("DejaVu Sans", 8, "bold"),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_card_hover"],
            activebackground=PALETTE["border"],
            activeforeground="#ffffff",
            relief="flat",
            padx=10,
            pady=3,
            cursor="hand2",
            command=self.open_maps_folder,
        ).pack(side="right", padx=(6, 0))

        tk.Button(
            map_top,
            text="↻ Làm mới danh sách Map",
            font=("DejaVu Sans", 8, "bold"),
            fg="#090c10",
            bg=PALETTE["accent_blue"],
            activebackground="#7dd3fc",
            activeforeground="#090c10",
            relief="flat",
            padx=10,
            pady=3,
            cursor="hand2",
            command=lambda: self.refresh_maps(silent=False),
        ).pack(side="right")

        selectors_row = tk.Frame(map_card, bg=PALETTE["bg_panel"])
        selectors_row.pack(fill="x")
        selectors_row.columnconfigure(0, weight=1)
        selectors_row.columnconfigure(1, weight=1)
        selectors_row.columnconfigure(2, weight=1)

        self.cb_saban = self._create_map_dropdown(
            selectors_row,
            col=0,
            label="Map Sa Bàn (Chế độ 3, 6):",
            var=self.saban_map_var,
            pad=(0, 8),
        )
        self.cb_phong = self._create_map_dropdown(
            selectors_row,
            col=1,
            label="Map Phòng AMCL (Chế độ 4, 7):",
            var=self.phong_map_var,
            pad=(4, 4),
        )
        self.cb_posegraph = self._create_map_dropdown(
            selectors_row,
            col=2,
            label="Đồ thị SLAM (Chế độ 5):",
            var=self.posegraph_map_var,
            pad=(8, 0),
        )

        body = tk.Frame(self.root, bg=PALETTE["bg_root"])
        body.pack(fill="both", expand=True, padx=14, pady=(0, 12))

        left_col = tk.Frame(body, bg=PALETTE["bg_root"], width=470)
        left_col.pack(side="left", fill="y", padx=(0, 10))
        left_col.pack_propagate(False)

        right_col = tk.Frame(
            body,
            bg=PALETTE["bg_panel"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
        )
        right_col.pack(side="right", fill="both", expand=True)

        self._build_mode_group(
            left_col,
            title="NHÓM 1 • LẬP BẢN ĐỒ (SLAM & AUTO EXPLORE)",
            keys=["slam_saban", "slam_phong", "explore_saban", "explore_phong"],
            badge_bg=PALETTE["badge_slam"],
        )

        self._build_mode_group(
            left_col,
            title="NHÓM 2 • ĐIỀU HƯỚNG TỰ HÀNH (NAV2 + RVIZ2 3D)",
            keys=["nav_saban", "nav_phong", "nav_phong_loc"],
            badge_bg=PALETTE["badge_nav"],
        )

        grp3 = tk.Frame(
            left_col,
            bg=PALETTE["bg_panel"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=10,
            pady=8,
        )
        grp3.pack(fill="x", pady=(0, 8))

        tk.Label(
            grp3,
            text="NHÓM 3 • TUẦN TRA TỰ ĐỘNG & ĐA NHIỆM",
            font=("DejaVu Sans", 8, "bold"),
            fg=PALETTE["accent_purple"],
            bg=PALETTE["bg_panel"],
        ).pack(anchor="w", pady=(0, 6))

        headless_row = tk.Frame(grp3, bg=PALETTE["bg_panel"])
        headless_row.pack(fill="x", pady=(0, 6))
        headless_row.columnconfigure(0, weight=1)
        headless_row.columnconfigure(1, weight=1)

        for idx, key in enumerate(["auto_saban", "auto_phong"]):
            self._create_compact_mode_card(
                headless_row,
                key=key,
                col=idx,
                badge_bg=PALETTE["badge_auto"],
                pad=(0, 3) if idx == 0 else (3, 0),
            )

        self.btn_combo = tk.Button(
            grp3,
            text="▸ [KẾT HỢP] Mở Bảng Bấm Điểm Tuần Tra (mission_gui.py)",
            font=("DejaVu Sans", 9, "bold"),
            fg="#090c10",
            bg=PALETTE["accent_amber"],
            activebackground="#fbbf24",
            activeforeground="#090c10",
            relief="flat",
            pady=7,
            cursor="hand2",
            command=self.launch_combo_mission_gui,
        )
        self.btn_combo.pack(fill="x")

        self.btn_stop = tk.Button(
            left_col,
            text="■  DỪNG KHẨN CẤP & TẮT TOÀN BỘ NODE ROS 2",
            font=("DejaVu Sans", 10, "bold"),
            fg="#ffffff",
            bg="#dc2626",
            activebackground="#ef4444",
            activeforeground="#ffffff",
            relief="flat",
            pady=10,
            cursor="hand2",
            command=self.stop_current_mode,
        )
        self.btn_stop.pack(side="bottom", fill="x")

        log_hdr = tk.Frame(right_col, bg=PALETTE["bg_panel"], padx=12, pady=8)
        log_hdr.pack(fill="x")

        tk.Label(
            log_hdr,
            text="NHẬT KÝ HỆ THỐNG & CHẨN ĐOÁN TRỰC TIẾP",
            font=("DejaVu Sans", 9, "bold"),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_panel"],
        ).pack(side="left")

        tk.Button(
            log_hdr,
            text="Xóa Log",
            font=("DejaVu Sans", 8),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_card_hover"],
            activebackground=PALETTE["border"],
            activeforeground="#ffffff",
            relief="flat",
            padx=8,
            pady=2,
            cursor="hand2",
            command=self._clear_log,
        ).pack(side="right", padx=(4, 0))

        tk.Button(
            log_hdr,
            text="Sao chép",
            font=("DejaVu Sans", 8),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_card_hover"],
            activebackground=PALETTE["border"],
            activeforeground="#ffffff",
            relief="flat",
            padx=8,
            pady=2,
            cursor="hand2",
            command=self._copy_log,
        ).pack(side="right", padx=(4, 0))

        tk.Checkbutton(
            log_hdr,
            text="Chỉ Lỗi/Cảnh báo",
            variable=self.filter_error_only,
            font=("DejaVu Sans", 8),
            fg=PALETTE["accent_amber"],
            bg=PALETTE["bg_panel"],
            selectcolor=PALETTE["bg_console"],
            activebackground=PALETTE["bg_panel"],
            activeforeground=PALETTE["accent_amber"],
            command=self._rerender_logs,
        ).pack(side="right", padx=(6, 4))

        tk.Checkbutton(
            log_hdr,
            text="Tự cuộn",
            variable=self.auto_scroll_var,
            font=("DejaVu Sans", 8),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_panel"],
            selectcolor=PALETTE["bg_console"],
            activebackground=PALETTE["bg_panel"],
            activeforeground=PALETTE["text_primary"],
        ).pack(side="right")

        console_wrap = tk.Frame(right_col, bg=PALETTE["bg_console"], padx=8, pady=6)
        console_wrap.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        scroll = tk.Scrollbar(
            console_wrap,
            bg=PALETTE["bg_card"],
            troughcolor=PALETTE["bg_console"],
            activebackground=PALETTE["text_secondary"],
        )
        scroll.pack(side="right", fill="y")

        self.log_box = tk.Text(
            console_wrap,
            font=("DejaVu Sans Mono", 8),
            bg=PALETTE["bg_console"],
            fg="#cbd5e1",
            insertbackground="#ffffff",
            borderwidth=0,
            wrap="word",
            yscrollcommand=scroll.set,
            state="disabled",
        )
        self.log_box.pack(side="left", fill="both", expand=True)
        scroll.config(command=self.log_box.yview)

        self.log_box.tag_config("err", foreground="#f87171")
        self.log_box.tag_config("warn", foreground="#fbbf24")
        self.log_box.tag_config("ok", foreground="#34d399")
        self.log_box.tag_config("sys", foreground="#38bdf8", font=("DejaVu Sans Mono", 8, "bold"))
        self.log_box.tag_config("normal", foreground="#cbd5e1")

    def _create_map_dropdown(self, parent, col: int, label: str, var: tk.StringVar, pad: tuple):
        box = tk.Frame(parent, bg=PALETTE["bg_panel"])
        box.grid(row=0, column=col, sticky="ew", padx=pad)

        tk.Label(
            box,
            text=label,
            font=("DejaVu Sans", 8, "bold"),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_panel"],
        ).pack(anchor="w", pady=(0, 3))

        cb = ttk.Combobox(
            box,
            textvariable=var,
            state="readonly",
            style="Dark.TCombobox",
            font=("DejaVu Sans Mono", 9),
        )
        cb.pack(fill="x")
        return cb

    def _build_mode_group(self, parent, title: str, keys: list, badge_bg: str):
        grp = tk.Frame(
            parent,
            bg=PALETTE["bg_panel"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=10,
            pady=8,
        )
        grp.pack(fill="x", pady=(0, 8))

        tk.Label(
            grp,
            text=title,
            font=("DejaVu Sans", 8, "bold"),
            fg=PALETTE["accent_blue"],
            bg=PALETTE["bg_panel"],
        ).pack(anchor="w", pady=(0, 6))

        for key in keys:
            self._create_mode_card(grp, key, badge_bg)

    def _create_mode_card(self, parent, key: str, badge_bg: str):
        info = MODES[key]
        card = tk.Frame(
            parent,
            bg=PALETTE["bg_card"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=8,
            pady=6,
            cursor="hand2",
        )
        card.pack(fill="x", pady=2)

        badge = tk.Label(
            card,
            text=f" {info['code']} ",
            font=("DejaVu Sans Mono", 9, "bold"),
            fg="#ffffff",
            bg=badge_bg,
            width=3,
        )
        badge.pack(side="left", padx=(0, 8))

        txt_box = tk.Frame(card, bg=PALETTE["bg_card"])
        txt_box.pack(side="left", fill="x", expand=True)

        lbl_title = tk.Label(
            txt_box,
            text=info["title"],
            font=("DejaVu Sans", 9, "bold"),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_card"],
            anchor="w",
        )
        lbl_title.pack(fill="x")

        lbl_sub = tk.Label(
            txt_box,
            text=info["subtitle"],
            font=("DejaVu Sans", 8),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_card"],
            anchor="w",
        )
        lbl_sub.pack(fill="x")

        state_lbl = tk.Label(
            card,
            text="CHẠY ▸",
            font=("DejaVu Sans", 8, "bold"),
            fg=PALETTE["text_muted"],
            bg=PALETTE["bg_card"],
        )
        state_lbl.pack(side="right", padx=(6, 2))

        widgets = [card, badge, txt_box, lbl_title, lbl_sub, state_lbl]
        for w in widgets:
            w.bind("<Button-1>", lambda _e, k=key: self.switch_mode(k))
            w.bind("<Enter>", lambda _e, k=key: self._on_card_hover(k, True))
            w.bind("<Leave>", lambda _e, k=key: self._on_card_hover(k, False))

        self.mode_cards[key] = {
            "card": card,
            "txt_box": txt_box,
            "lbl_title": lbl_title,
            "lbl_sub": lbl_sub,
            "state_lbl": state_lbl,
        }

    def _create_compact_mode_card(self, parent, key: str, col: int, badge_bg: str, pad: tuple):
        info = MODES[key]
        card = tk.Frame(
            parent,
            bg=PALETTE["bg_card"],
            highlightbackground=PALETTE["border"],
            highlightthickness=1,
            padx=7,
            pady=6,
            cursor="hand2",
        )
        card.grid(row=0, column=col, sticky="ew", padx=pad)

        top = tk.Frame(card, bg=PALETTE["bg_card"])
        top.pack(fill="x")

        badge = tk.Label(
            top,
            text=f" {info['code']} ",
            font=("DejaVu Sans Mono", 8, "bold"),
            fg="#ffffff",
            bg=badge_bg,
        )
        badge.pack(side="left", padx=(0, 6))

        state_lbl = tk.Label(
            top,
            text="CHẠY ▸",
            font=("DejaVu Sans", 7, "bold"),
            fg=PALETTE["text_muted"],
            bg=PALETTE["bg_card"],
        )
        state_lbl.pack(side="right")

        short_name = "Tuần Tra Sa Bàn" if key == "auto_saban" else "Tuần Tra Phòng"
        lbl_title = tk.Label(
            card,
            text=short_name,
            font=("DejaVu Sans", 9, "bold"),
            fg=PALETTE["text_primary"],
            bg=PALETTE["bg_card"],
            anchor="w",
        )
        lbl_title.pack(fill="x", pady=(4, 0))

        lbl_sub = tk.Label(
            card,
            text="Headless (Không RViz)",
            font=("DejaVu Sans", 7),
            fg=PALETTE["text_secondary"],
            bg=PALETTE["bg_card"],
            anchor="w",
        )
        lbl_sub.pack(fill="x")

        for w in [card, top, badge, state_lbl, lbl_title, lbl_sub]:
            w.bind("<Button-1>", lambda _e, k=key: self.switch_mode(k))
            w.bind("<Enter>", lambda _e, k=key: self._on_card_hover(k, True))
            w.bind("<Leave>", lambda _e, k=key: self._on_card_hover(k, False))

        self.mode_cards[key] = {
            "card": card,
            "txt_box": top,
            "lbl_title": lbl_title,
            "lbl_sub": lbl_sub,
            "state_lbl": state_lbl,
        }

    def _on_card_hover(self, key: str, entering: bool):
        if self.is_switching or self.active_mode_key == key:
            return
        bg = PALETTE["bg_card_hover"] if entering else PALETTE["bg_card"]
        c = self.mode_cards[key]
        for w_key in ["card", "txt_box", "lbl_title", "lbl_sub", "state_lbl"]:
            c[w_key].config(bg=bg)

    def _update_cards_visual(self):
        for key, c in self.mode_cards.items():
            is_active = key == self.active_mode_key
            bg = PALETTE["bg_card_active"] if is_active else PALETTE["bg_card"]
            border = PALETTE["border_active"] if is_active else PALETTE["border"]
            c["card"].config(bg=bg, highlightbackground=border, highlightthickness=2 if is_active else 1)
            for w_key in ["txt_box", "lbl_title", "lbl_sub", "state_lbl"]:
                c[w_key].config(bg=bg)
            if is_active:
                c["state_lbl"].config(text="● ĐANG CHẠY", fg=PALETTE["accent_emerald"])
            else:
                c["state_lbl"].config(text="CHẠY ▸", fg=PALETTE["text_muted"])

    def refresh_maps(self, silent: bool = False):
        yaml_files = []
        pg_files = []
        if os.path.isdir(MAPS_DIR):
            for fn in sorted(os.listdir(MAPS_DIR)):
                if fn.endswith(".yaml") and not fn.endswith("_keepout.yaml"):
                    yaml_files.append(fn)
                elif fn.endswith(".posegraph"):
                    pg_files.append(fn)

        if not yaml_files:
            yaml_files = [DEFAULT_MAPS["saban_yaml"], DEFAULT_MAPS["phong_yaml"]]
        if not pg_files:
            pg_files = [DEFAULT_MAPS["phong_posegraph"]]

        saban_opts = [
            f"{fn} (Mặc định)" if fn == DEFAULT_MAPS["saban_yaml"] else fn for fn in yaml_files
        ]
        phong_opts = [
            f"{fn} (Mặc định)" if fn == DEFAULT_MAPS["phong_yaml"] else fn for fn in yaml_files
        ]
        pg_opts = [
            f"{fn} (Mặc định)" if fn == DEFAULT_MAPS["phong_posegraph"] else fn for fn in pg_files
        ]

        cur_saban = self._clean_map_choice(self.saban_map_var.get())
        cur_phong = self._clean_map_choice(self.phong_map_var.get())
        cur_pg = self._clean_map_choice(self.posegraph_map_var.get())

        self.cb_saban["values"] = saban_opts
        self.cb_phong["values"] = phong_opts
        self.cb_posegraph["values"] = pg_opts

        self.saban_map_var.set(
            self._match_option(saban_opts, cur_saban, DEFAULT_MAPS["saban_yaml"])
        )
        self.phong_map_var.set(
            self._match_option(phong_opts, cur_phong, DEFAULT_MAPS["phong_yaml"])
        )
        self.posegraph_map_var.set(
            self._match_option(pg_opts, cur_pg, DEFAULT_MAPS["phong_posegraph"])
        )

        self.map_count_var.set(f"({len(yaml_files)} file .yaml  •  {len(pg_files)} file .posegraph)")
        if not silent:
            self.log(
                f"[BẢN ĐỒ] Đã cập nhật danh sách từ maps/: {len(yaml_files)} bản đồ .yaml, {len(pg_files)} đồ thị .posegraph."
            )

    @staticmethod
    def _clean_map_choice(val: str) -> str:
        return val.replace(" (Mặc định)", "").strip()

    @staticmethod
    def _match_option(options: list, preferred: str, fallback: str) -> str:
        for opt in options:
            if opt.startswith(preferred):
                return opt
        for opt in options:
            if opt.startswith(fallback):
                return opt
        return options[0] if options else fallback


    def toggle_web_remote(self):
        if self.web_proc is not None and self.web_proc.poll() is None:
            self._terminate_proc_group(self.web_proc)
            self.web_proc = None
            subprocess.run(["pkill", "-9", "-f", "[r]osbridge_websocket"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["pkill", "-9", "-f", "[w]eb_telemetry_bridge.py"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.btn_web.config(text="🌐 WEB ĐIỆN THOẠI: TẮT", bg=PALETTE["bg_card_hover"], fg=PALETTE["accent_blue"])
            self.web_ip_var.set("Cổng 8080 / 9090")
            self.log("[WEB REMOTE] Đã tắt cổng điều khiển điện thoại (8080 / 9090).")
            return
        web_sh = os.path.join(WS_DIR, "run_web.sh")
        if not os.path.exists(web_sh):
            self.log("[LỖI] Không tìm thấy tệp run_web.sh!")
            return
        lan_ip = "127.0.0.1"
        try:
            out = subprocess.check_output(["hostname", "-I"], text=True).strip()
            if out:
                lan_ip = out.split()[0]
        except Exception:
            pass
        self.log(f"[WEB REMOTE] Đang bật Web Điện Thoại -> Truy cập: http://{lan_ip}:8080")
        self.web_proc = subprocess.Popen(["bash", web_sh], cwd=WS_DIR, preexec_fn=os.setsid, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.btn_web.config(text="🌐 WEB ĐIỆN THOẠI: ĐANG BẬT", bg=PALETTE["accent_emerald"], fg="#090c10")
        self.web_ip_var.set(f"http://{lan_ip}:8080")
        threading.Thread(target=lambda: [self.log(ln.rstrip()) for ln in iter(self.web_proc.stdout.readline, "") if ln], daemon=True).start()
    def open_maps_folder(self):
        os.makedirs(MAPS_DIR, exist_ok=True)
        subprocess.Popen(["xdg-open", MAPS_DIR], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _prepare_custom_phong_params(self, selected_yaml: str) -> str:
        """Tạo bản sao tạm cấu hình phòng trong /tmp để không sửa file gốc và tránh lỗi keepout lệch kích thước."""
        import yaml

        src_params = os.path.join(CONFIG_DIR, "nav2_params_phong.yaml")
        dst_params = "/tmp/nav2_params_phong_selected.yaml"
        with open(src_params, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        stem = os.path.splitext(selected_yaml)[0]
        keepout_yaml = os.path.join(MAPS_DIR, f"{stem}_keepout.yaml")
        has_matching_keepout = os.path.exists(keepout_yaml)

        if has_matching_keepout and "costmap_filter_info_server" in data:
            data["costmap_filter_info_server"]["ros__parameters"]["mask_topic"] = "/keepout_filter_mask"
            if "filter_mask_server" in data:
                data["filter_mask_server"]["ros__parameters"]["yaml_filename"] = keepout_yaml
        else:
            for cm_key in ["local_costmap", "global_costmap"]:
                if cm_key in data and cm_key in data[cm_key]:
                    cm = data[cm_key][cm_key].get("ros__parameters", {})
                    if "filters" in cm:
                        cm["filters"] = [flt for flt in cm["filters"] if flt != "keepout_filter"]
                        if len(cm["filters"]) == 0:
                            del cm["filters"]
                    cm.pop("keepout_filter", None)

        with open(dst_params, "w", encoding="utf-8") as f:
            yaml.safe_dump(data, f, sort_keys=False)
        return dst_params

    def _prepare_custom_posegraph_launch(self, selected_pg: str) -> str:
        """Tạo bản launch tạm trong /tmp cho file .posegraph tùy chọn mà vẫn giữ nguyên nav2_phong_loc.launch.py gốc."""
        import yaml

        stem = os.path.splitext(selected_pg)[0]
        src_slam = os.path.join(CONFIG_DIR, "slam_loc_phong.yaml")
        dst_slam = "/tmp/slam_loc_selected.yaml"
        with open(src_slam, "r", encoding="utf-8") as f:
            sdata = yaml.safe_load(f)
        sdata["slam_toolbox"]["ros__parameters"]["map_file_name"] = os.path.join(MAPS_DIR, stem)
        with open(dst_slam, "w", encoding="utf-8") as f:
            yaml.safe_dump(sdata, f, sort_keys=False)

        dst_params = self._prepare_custom_phong_params(f"{stem}.yaml")
        src_launch = os.path.join(LAUNCH_DIR, "nav2_phong_loc.launch.py")
        dst_launch = "/tmp/nav2_phong_loc_selected.launch.py"
        with open(src_launch, "r", encoding="utf-8") as f:
            ltxt = f.read()
        ltxt = ltxt.replace("os.path.join(ws_dir, 'config/slam_loc_phong.yaml')", f"'{dst_slam}'")
        ltxt = ltxt.replace("os.path.join(ws_dir, 'config/nav2_params_phong.yaml')", f"'{dst_params}'")
        with open(dst_launch, "w", encoding="utf-8") as f:
            f.write(ltxt)
        return dst_launch

    def _build_launch_command(self, mode_key: str):
        info = MODES[mode_key]
        map_type = info.get("map_type")

        if map_type is None:
            if mode_key == "slam_saban":
                cmd = [
                    "bash",
                    "-c",
                    f"source /opt/ros/jazzy/setup.bash && "
                    f"source {WS_DIR}/install/setup.bash && "
                    f"python3 {SCRIPTS_DIR}/scan_filter.py & "
                    f"SF_PID=$!; trap 'kill -INT $SF_PID 2>/dev/null || true' EXIT INT TERM; "
                    f"bash {WS_DIR}/run_slam.sh",
                ]
                return cmd, "Mặc định (Tạo map mới + scan_filter)"
            return info["cmd"], "Mặc định (Tạo map mới)"

        if map_type == "saban_yaml":
            selected = self._clean_map_choice(self.saban_map_var.get())
            if selected == DEFAULT_MAPS["saban_yaml"]:
                return info["cmd"], f"{selected} (Mặc định)"
            map_path = os.path.join(MAPS_DIR, selected)
            params_path = os.path.join(CONFIG_DIR, "nav2_params.yaml")
            select_launch = os.path.join(LAUNCH_DIR, "nav2_select_map.launch.py")
            if info["group"] == "headless":
                cmd = [
                    "bash",
                    "-c",
                    f"source /opt/ros/jazzy/setup.bash && "
                    f"source {WS_DIR}/install/setup.bash && "
                    f"ros2 launch {select_launch} map:={map_path} params_file:={params_path} headless:=true & "
                    f"NAV_PID=$!; trap 'kill -INT $NAV_PID 2>/dev/null || true' EXIT INT TERM; "
                    f"sleep 4.5; python3 {SCRIPTS_DIR}/mission_gui.py --mode saban",
                ]
            else:
                cmd = [
                    "bash",
                    "-c",
                    f"source /opt/ros/jazzy/setup.bash && "
                    f"source {WS_DIR}/install/setup.bash && "
                    f"exec ros2 launch {select_launch} map:={map_path} params_file:={params_path} headless:=false",
                ]
            return cmd, selected

        if map_type == "phong_yaml":
            selected = self._clean_map_choice(self.phong_map_var.get())
            if selected == DEFAULT_MAPS["phong_yaml"]:
                return info["cmd"], f"{selected} (Mặc định)"
            map_path = os.path.join(MAPS_DIR, selected)
            params_path = self._prepare_custom_phong_params(selected)
            select_launch = os.path.join(LAUNCH_DIR, "nav2_select_map.launch.py")
            if info["group"] == "headless":
                cmd = [
                    "bash",
                    "-c",
                    f"source /opt/ros/jazzy/setup.bash && "
                    f"source {WS_DIR}/install/setup.bash && "
                    f"ros2 launch {select_launch} map:={map_path} params_file:={params_path} headless:=true & "
                    f"NAV_PID=$!; trap 'kill -INT $NAV_PID 2>/dev/null || true' EXIT INT TERM; "
                    f"sleep 4.5; python3 {SCRIPTS_DIR}/mission_gui.py --mode phong",
                ]
            else:
                cmd = [
                    "bash",
                    "-c",
                    f"source /opt/ros/jazzy/setup.bash && "
                    f"source {WS_DIR}/install/setup.bash && "
                    f"exec ros2 launch {select_launch} map:={map_path} params_file:={params_path} headless:=false",
                ]
            return cmd, selected

        if map_type == "phong_posegraph":
            selected = self._clean_map_choice(self.posegraph_map_var.get())
            if selected == DEFAULT_MAPS["phong_posegraph"]:
                return info["cmd"], f"{selected} (Mặc định)"
            dst_launch = self._prepare_custom_posegraph_launch(selected)
            cmd = [
                "bash",
                "-c",
                f"source /opt/ros/jazzy/setup.bash && "
                f"source {WS_DIR}/install/setup.bash && "
                f"exec ros2 launch {dst_launch}",
            ]
            return cmd, selected

        return info["cmd"], "Mặc định"

    def log(self, text: str):
        self.log_queue.put(text)

    def _classify_line(self, line: str) -> str:
        low = line.lower()
        if any(k in low for k in ["[error]", "[fatal]", "rejected", "aborting", "failed", "traceback", "exception"]):
            return "err"
        if any(k in low for k in ["[warn]", "warning", "canh bao"]):
            return "warn"
        if any(k in low for k in ["managed nodes are active", "connected to move_base", "[ok]", "da nhan /map"]):
            return "ok"
        if line.startswith("[") or line.startswith("==="):
            return "sys"
        return "normal"

    def _clear_log(self):
        self.all_logs.clear()
        self.log_box.config(state="normal")
        self.log_box.delete("1.0", "end")
        self.log_box.config(state="disabled")

    def _copy_log(self):
        self.root.clipboard_clear()
        self.root.clipboard_append("\n".join(self.all_logs))
        self.log("[HỆ THỐNG] Đã sao chép toàn bộ nhật ký vào Clipboard.")

    def _rerender_logs(self):
        err_only = self.filter_error_only.get()
        self.log_box.config(state="normal")
        self.log_box.delete("1.0", "end")
        for line in self.all_logs:
            tag = self._classify_line(line)
            if err_only and tag not in ("err", "warn", "sys"):
                continue
            self.log_box.insert("end", line + "\n", tag)
        if self.auto_scroll_var.get():
            self.log_box.see("end")
        self.log_box.config(state="disabled")

    def _terminate_proc_group(self, proc):
        if proc is None or proc.poll() is not None:
            return
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGINT)
            for _ in range(20):
                if proc.poll() is not None:
                    return
                time.sleep(0.1)
            os.killpg(pgid, signal.SIGTERM)
            time.sleep(0.3)
            if proc.poll() is None:
                os.killpg(pgid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        except Exception as e:
            self.log(f"[CẢNH BÁO TẮT TIẾN TRÌNH] {e}")

    def _stop_all_worker(self):
        if self.aux_gui_proc is not None:
            self._terminate_proc_group(self.aux_gui_proc)
            self.aux_gui_proc = None

        if self.active_proc is not None:
            self._terminate_proc_group(self.active_proc)
            self.active_proc = None

        for proc_pat in [
            "[m]icro_ros_agent", "[p]lanner_server", "[c]ontroller_server",
            "[b]t_navigator", "[b]ehavior_server", "[s]moother_server",
            "[v]elocity_smoother", "[w]aypoint_follower", "[e]xplore_node",
            "[s]lam_toolbox", "[a]mcl", "[m]ap_server", "[l]ifecycle_manager",
            "[s]can_filter", "[r]viz2", "[k]aiaai", "[r]obot_state_publisher",
        ]:
            subprocess.run(["pkill", "-9", "-f", proc_pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.active_mode_key = None
        self.run_start_ts = None

    def stop_current_mode(self):
        if self.is_switching:
            return
        self.is_switching = True
        self.status_badge.config(text=" ● ĐANG TẮT CÁC NODE ROS 2... ", bg=PALETTE["accent_amber"], fg="#090c10")
        self.log("\n[HỆ THỐNG] Đang dừng chế độ hiện tại và giải phóng cổng 8888...")

        def worker():
            try:
                self._stop_all_worker()
                self.log("[HỆ THỐNG] Đã tắt an toàn toàn bộ tiến trình.")
            finally:
                self.root.after(0, self._on_stopped_ui)

        threading.Thread(target=worker, daemon=True).start()

    def _on_stopped_ui(self):
        self.is_switching = False
        self.status_badge.config(text=" ● SẴN SÀNG CHỌN CHẾ ĐỘ ", bg=PALETTE["accent_amber"], fg="#090c10")
        self._update_cards_visual()

    def switch_mode(self, mode_key: str):
        if self.is_switching:
            return
        self.is_switching = True
        info = MODES[mode_key]
        cmd, chosen_map_label = self._build_launch_command(mode_key)

        self.status_badge.config(
            text=f" ● ĐANG CHUYỂN: [{info['code']}] {info['title']} ",
            bg=PALETTE["accent_blue"],
            fg="#090c10",
        )
        self.log("\n==========================================")
        self.log(f"[CHUYỂN CHẾ ĐỘ] [{info['code']}] {info['title']}")
        self.log(f"[BẢN ĐỒ ÁP DỤNG] {chosen_map_label}")

        def worker():
            try:
                if self.active_proc is not None or self.aux_gui_proc is not None:
                    self.log("[1/2] Đang dừng chế độ trước đó...")
                    self._stop_all_worker()
                    time.sleep(0.5)

                self.log(f"[2/2] Khởi chạy: {' '.join(cmd)}")
                proc = subprocess.Popen(
                    cmd,
                    cwd=WS_DIR,
                    preexec_fn=os.setsid,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                self.active_proc = proc
                self.active_mode_key = mode_key
                self.run_start_ts = time.time()
                self.root.after(0, lambda: self._on_started_ui(info))

                for line in iter(proc.stdout.readline, ""):
                    if line:
                        self.log(line.rstrip())
                proc.stdout.close()
                rc = proc.wait()
                if self.active_proc is proc:
                    self.log(f"[KẾT THÚC] Chế độ đã dừng (Mã thoát: {rc}).")
                    self.active_proc = None
                    self.active_mode_key = None
                    self.run_start_ts = None
                    self.root.after(0, self._on_stopped_ui)
            except Exception as e:
                self.log(f"[LỖI KHỞI CHẠY] {e}")
                self.root.after(0, self._on_stopped_ui)

        threading.Thread(target=worker, daemon=True).start()

    def _on_started_ui(self, info: dict):
        self.is_switching = False
        self.status_badge.config(
            text=f" ● ĐANG CHẠY: [{info['code']}] {info['title']} ",
            bg=PALETTE["accent_emerald"],
            fg="#090c10",
        )
        self._update_cards_visual()

    def launch_combo_mission_gui(self):
        if self.active_mode_key is None or MODES[self.active_mode_key]["group"] != "nav_rviz":
            messagebox.showinfo(
                "Hướng dẫn chế độ kết hợp",
                "Hãy bật một trong 3 chế độ Nav2 có RViz2 (mục 3, 4 hoặc 5) trước,\n"
                "sau đó bấm nút này để mở thêm bảng Bấm Điểm Tuần Tra chạy song song!",
            )
            return

        if self.aux_gui_proc is not None and self.aux_gui_proc.poll() is None:
            self.log("[THÔNG BÁO] Bảng Mission GUI đã được mở sẵn.")
            return

        map_mode = MODES[self.active_mode_key]["map_mode"]
        self.log(f"[KẾT HỢP] Đang mở thêm mission_gui.py (--mode {map_mode}) song song RViz2...")
        cmd = [
            "bash",
            "-c",
            f"source /opt/ros/jazzy/setup.bash && python3 {SCRIPTS_DIR}/mission_gui.py --mode {map_mode}",
        ]
        self.aux_gui_proc = subprocess.Popen(
            cmd,
            cwd=WS_DIR,
            preexec_fn=os.setsid,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    def _poll_logs(self):
        updated = False
        err_only = self.filter_error_only.get()
        while not self.log_queue.empty():
            line = self.log_queue.get_nowait()
            self.all_logs.append(line)
            if len(self.all_logs) > 4000:
                self.all_logs = self.all_logs[-3000:]
            tag = self._classify_line(line)
            if not err_only or tag in ("err", "warn", "sys"):
                if not updated:
                    self.log_box.config(state="normal")
                    updated = True
                self.log_box.insert("end", line + "\n", tag)
        if updated:
            if self.auto_scroll_var.get():
                self.log_box.see("end")
            self.log_box.config(state="disabled")
        self.root.after(100, self._poll_logs)

    def _tick_timer(self):
        if self.run_start_ts is not None:
            elapsed = int(time.time() - self.run_start_ts)
            h, rem = divmod(elapsed, 3600)
            m, s = divmod(rem, 60)
            self.timer_var.set(f"Thời gian chạy: {h:02d}:{m:02d}:{s:02d}")
        else:
            self.timer_var.set("Thời gian chạy: 00:00:00")
        self.root.after(500, self._tick_timer)

    def on_close(self):
        if self.web_proc is not None:
            self._terminate_proc_group(self.web_proc)
            self.web_proc = None
        self._stop_all_worker()
        self.root.destroy()


def main():
    root = tk.Tk()
    app = AMRControlCenter(root)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
