import customtkinter as ctk
import tkinter as tk
import serial.tools.list_ports
import threading
import queue
import sys
import os
import time
import math
import socket
from datetime import datetime
from PIL import Image

import config
from brain import LAVOOKBrain
from comms import SerialThread
from vision import VisionThread


class KinematicArmCanvas(tk.Canvas):
    """Real-time 2D side-profile kinematic preview + base yaw radar for the 4-DOF arm."""

    def __init__(self, master, **kwargs):
        kwargs.setdefault("bg", config.COLOR_INPUT)
        kwargs.setdefault("highlightthickness", 1)
        kwargs.setdefault("highlightbackground", config.COLOR_BORDER)
        kwargs.setdefault("bd", 0)
        super().__init__(master, **kwargs)

        self.angles = {
            "BASE": 90,
            "SHOULDER": 150,
            "ELBOW": 120,
            "WRIST": 60,
            "WRIST_ROLL": 90,
            "WRIST_YAW": 90,
            "GRIPPER": 0,
        }
        self.dof_mode = config.DEFAULT_DOF_MODE
        self.bind("<Configure>", lambda _e: self.redraw())

    def set_angles(self, base, shoulder, elbow, wrist, gripper, wrist_roll=90, wrist_yaw=90, dof_mode="4-DOF"):
        self.angles = {
            "BASE": int(base),
            "SHOULDER": int(shoulder),
            "ELBOW": int(elbow),
            "WRIST": int(wrist),
            "WRIST_ROLL": int(wrist_roll),
            "WRIST_YAW": int(wrist_yaw),
            "GRIPPER": int(gripper),
        }
        self.dof_mode = dof_mode
        self.redraw()

    def redraw(self):
        self.delete("all")
        w = max(self.winfo_width(), 260)
        h = max(self.winfo_height(), 180)

        # Subtle engineering grid
        grid_step = 26
        for x in range(0, w, grid_step):
            self.create_line(x, 0, x, h, fill="#181C24", width=1)
        for y in range(0, h, grid_step):
            self.create_line(0, y, w, y, fill="#181C24", width=1)

        # Floor / workbench plane
        floor_y = int(h * 0.84)
        self.create_line(18, floor_y, w - 18, floor_y, fill="#2F3646", width=2)

        # Subtle HUD labels
        self.create_text(
            14, 14,
            text=f"KINEMATIC TELEMETRY // {self.dof_mode} SIDE PROFILE",
            anchor="nw",
            fill=config.COLOR_TEXT_DIM,
            font=(config.FONT_MONO_FAMILY, 9, "bold"),
        )

        # Dials (top-right corner): BASE (J1), plus ROLL (J5) and YAW (J6) in 6-DOF mode
        if self.dof_mode == "6-DOF":
            radar_r = min(22, max(16, int(min(w, h) * 0.088)))
            radar_cx = w - radar_r - 18
            gap = radar_r * 2 + 24
            start_y = radar_r + 16
            self._draw_dial(radar_cx, start_y, radar_r, self.angles["BASE"], f"J1 BASE {self.angles['BASE']}°")
            self._draw_dial(radar_cx, start_y + gap, radar_r, self.angles["WRIST_ROLL"], f"J5 ROLL {self.angles['WRIST_ROLL']}°")
            self._draw_dial(radar_cx, start_y + gap * 2, radar_r, self.angles["WRIST_YAW"], f"J6 YAW {self.angles['WRIST_YAW']}°")
        else:
            radar_r = min(28, max(20, int(min(w, h) * 0.12)))
            radar_cx = w - radar_r - 18
            radar_cy = radar_r + 20
            self._draw_dial(radar_cx, radar_cy, radar_r, self.angles["BASE"], f"J1 BASE {self.angles['BASE']}°")

        # Pedestal / Robot Base
        base_x = int(w * 0.36)
        base_y = floor_y
        ped_w = 52
        ped_h = 22
        self.create_rectangle(
            base_x - ped_w // 2, base_y - ped_h,
            base_x + ped_w // 2, base_y,
            fill="#252B37", outline="#3A4254", width=1.5
        )
        # KUKA orange industrial stripe on pedestal
        self.create_rectangle(
            base_x - ped_w // 2 + 4, base_y - 7,
            base_x + ped_w // 2 - 4, base_y - 3,
            fill=config.COLOR_ACCENT, outline=""
        )

        # Forward kinematics for 2D visual preview
        scale = min(w * 0.48, h * 0.68) / 225.0
        l1 = 78 * scale   # J2 Shoulder -> J3 Elbow
        l2 = 64 * scale   # J3 Elbow -> J4 Wrist Pitch
        l3 = 34 * scale   # J4 Wrist Pitch -> J5 / Gripper mount
        l4 = 24 * scale   # J5 Wrist Roll -> J6 Wrist Yaw flange (6-DOF)
        l5 = 18 * scale   # J6 Wrist Yaw -> Gripper mount (6-DOF)

        sh_angle = math.radians(self.angles["SHOULDER"])
        el_rel = math.radians(self.angles["ELBOW"] - 90)
        wr_rel = math.radians(self.angles["WRIST"] - 90)
        yaw_rel = math.radians((self.angles["WRIST_YAW"] - 90) * 0.65)

        # J1 Base label near pedestal
        self.create_text(
            base_x, base_y + 11,
            text="J1",
            anchor="center",
            fill=config.COLOR_TEXT_DIM,
            font=(config.FONT_MONO_FAMILY, 8, "bold"),
        )

        # Joint 2: Shoulder pivot
        x0 = base_x
        y0 = base_y - ped_h - 4

        # Joint 3: Elbow
        a1 = sh_angle
        x1 = x0 + l1 * math.cos(a1)
        y1 = y0 - l1 * math.sin(a1)

        # Joint 4: Wrist Pitch
        a2 = a1 - el_rel
        x2 = x1 + l2 * math.cos(a2)
        y2 = y1 - l2 * math.sin(a2)

        # Joint 5 / Gripper Mount
        a3 = a2 - wr_rel
        x3 = x2 + l3 * math.cos(a3)
        y3 = y2 - l3 * math.sin(a3)

        if self.dof_mode == "6-DOF":
            # J5 Wrist Roll cylindrical collar along a3
            x4 = x3 + l4 * math.cos(a3)
            y4 = y3 - l4 * math.sin(a3)
            # J6 Wrist Yaw articulating flange
            a4 = a3 - yaw_rel
            x5 = x4 + l5 * math.cos(a4)
            y5 = y4 - l5 * math.sin(a4)
            tip_x, tip_y, tip_a = x5, y5, a4
            max_reach = l1 + l2 + l3 + l4 + l5
        else:
            tip_x, tip_y, tip_a = x3, y3, a3
            max_reach = l1 + l2 + l3

        # Workspace reach reference arc
        self.create_arc(
            x0 - max_reach, y0 - max_reach,
            x0 + max_reach, y0 + max_reach,
            start=0, extent=180, style="arc", outline="#202634", dash=(4, 4), width=1
        )

        # Draw Arm Links (KUKA dark graphite body + orange accent inner line)
        self._draw_link(x0, y0, x1, y1, width=12, accent=True)
        self._draw_link(x1, y1, x2, y2, width=9, accent=True)
        self._draw_link(x2, y2, x3, y3, width=7, accent=(self.dof_mode == "6-DOF"))

        if self.dof_mode == "6-DOF":
            # J5 Wrist Roll barrel with dynamic roll indicator band
            self._draw_link(x3, y3, x4, y4, width=8, accent=False)
            roll_t = 0.25 + 0.5 * (self.angles["WRIST_ROLL"] / 180.0)
            rx = x3 + (x4 - x3) * roll_t
            ry = y3 + (y4 - y3) * roll_t
            px, py = -math.sin(a3) * 5, -math.cos(a3) * 5
            self.create_line(rx - px, ry - py, rx + px, ry + py, fill=config.COLOR_ACCENT, width=2.5, capstyle="round")
            # J6 Wrist Yaw end-flange link
            self._draw_link(x4, y4, x5, y5, width=5.5, accent=True)

        # Draw Gripper Jaws at active end-effector tip
        grip_open = (self.angles["GRIPPER"] / 180.0) * 0.55 + 0.12
        jaw_len = 16 * scale
        for sign in (-1, 1):
            ja = tip_a + sign * grip_open
            jx = tip_x + jaw_len * math.cos(ja)
            jy = tip_y - jaw_len * math.sin(ja)
            jaw_tip_a = tip_a - sign * 0.15
            tx = jx + (jaw_len * 0.55) * math.cos(jaw_tip_a)
            ty = jy - (jaw_len * 0.55) * math.sin(jaw_tip_a)
            self.create_line(tip_x, tip_y, jx, jy, tx, ty, fill=config.COLOR_TEXT_SUB, width=2.8, capstyle="round", joinstyle="round")

        # Draw Joint Hubs + Axis Labels
        self._draw_joint(x0, y0, 8.5, active=True, label="J2")
        self._draw_joint(x1, y1, 7.2, active=True, label="J3")
        self._draw_joint(x2, y2, 6.0, active=True, label="J4")
        if self.dof_mode == "6-DOF":
            self._draw_joint(x3, y3, 5.2, active=True, label="J5")
            self._draw_joint(x4, y4, 4.8, active=True, label="J6")
            self._draw_joint(x5, y5, 3.5, active=False)
        else:
            self._draw_joint(x3, y3, 4.2, active=False)

        # Bottom-left readout
        reach_px = math.hypot(tip_x - x0, y0 - tip_y) / max(scale, 0.01)
        if self.dof_mode == "6-DOF":
            readout = (
                f"J2:{self.angles['SHOULDER']}°  J3:{self.angles['ELBOW']}°  J4:{self.angles['WRIST']}°  "
                f"J5:{self.angles['WRIST_ROLL']}°  J6:{self.angles['WRIST_YAW']}°  GR:{self.angles['GRIPPER']}°  |  EXT:{int(reach_px)}mm"
            )
        else:
            readout = (
                f"SH:{self.angles['SHOULDER']}°  EL:{self.angles['ELBOW']}°  WR:{self.angles['WRIST']}°  "
                f"GR:{self.angles['GRIPPER']}°  |  EXT:{int(reach_px)}mm"
            )
        self.create_text(
            14, h - 10,
            text=readout,
            anchor="sw",
            fill=config.COLOR_TEXT_DIM,
            font=(config.FONT_MONO_FAMILY, 9),
        )

    def _draw_dial(self, cx, cy, r, deg, label):
        self.create_oval(cx - r, cy - r, cx + r, cy + r, outline="#2B313F", fill="#141820", width=1.5)
        self.create_arc(cx - r + 4, cy - r + 4, cx + r - 4, cy + r - 4, start=0, extent=180, style="arc", outline="#3A4254", width=1)
        rad = math.radians(180 - deg)
        nx = cx + (r - 5) * math.cos(rad)
        ny = cy - (r - 5) * math.sin(rad)
        self.create_line(cx, cy, nx, ny, fill=config.COLOR_ACCENT, width=2.5)
        self.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill=config.COLOR_ACCENT, outline="")
        self.create_text(cx, cy + r + 10, text=label, anchor="center", fill=config.COLOR_TEXT_SUB, font=(config.FONT_MONO_FAMILY, 8, "bold"))

    def _draw_link(self, x1, y1, x2, y2, width=10, accent=True):
        # Outer dark structural shell
        self.create_line(x1, y1, x2, y2, fill="#353D4D", width=width + 2, capstyle="round")
        self.create_line(x1, y1, x2, y2, fill="#222733", width=width - 1, capstyle="round")
        if accent:
            # KUKA industrial orange stripe along the center
            dx, dy = x2 - x1, y2 - y1
            sx1, sy1 = x1 + dx * 0.18, y1 + dy * 0.18
            sx2, sy2 = x1 + dx * 0.82, y1 + dy * 0.82
            self.create_line(sx1, sy1, sx2, sy2, fill=config.COLOR_ACCENT, width=2.5, capstyle="round")

    def _draw_joint(self, x, y, r, active=True, label=None):
        self.create_oval(x - r, y - r, x + r, y + r, fill="#1D212B", outline="#5A6478", width=2)
        ir = max(2.5, r * 0.42)
        pin_color = config.COLOR_ACCENT if active else config.COLOR_TEXT_SUB
        self.create_oval(x - ir, y - ir, x + ir, y + ir, fill=pin_color, outline="")
        if label:
            self.create_text(
                x + r + 8, y - r - 2,
                text=label,
                anchor="w",
                fill=config.COLOR_TEXT_SUB,
                font=(config.FONT_MONO_FAMILY, 8, "bold"),
            )


class RobotControllerApp(ctk.CTk):
    def __init__(self):
        self.cv2 = None  # Lazy load cv2
        super().__init__()

        self.title(config.APP_TITLE)
        self.geometry(config.APP_GEOMETRY)
        self.minsize(1200, 780)
        self.configure(fg_color=config.COLOR_BG)

        self.brain = LAVOOKBrain(config.GEMINI_API_KEY)

        self.serial_thread = None
        self.stop_event = threading.Event()
        self.command_queue = queue.Queue()
        self.response_queue = queue.Queue()
        self.vision_queue = queue.Queue()

        # Initialize Vision Thread
        self.vision_thread = VisionThread(self.brain, self.vision_queue)
        self.vision_thread.start()
        self.brain.vision_thread = self.vision_thread

        self.is_connected = False
        self.is_running_ai = False
        self.cancel_listening = False
        self.show_bboxes = True
        self.conf_threshold = 0.60
        self.live_sync = False

        # WiFi Connection
        self.connection_mode = "SERIAL"
        self.wifi_socket = None
        self.wifi_ip = "192.168.1.100"
        self.wifi_port = 8080

        # Terminal log history & filter
        self.log_entries = []
        self.active_log_filter = "ALL"

        # Joint state (supports 4-DOF and 6-DOF + Gripper)
        self.dof_mode = config.DEFAULT_DOF_MODE
        self.joint_angles = {
            "BASE": 90,
            "SHOULDER": 150,
            "ELBOW": 120,
            "WRIST": 60,
            "WRIST_ROLL": 90,
            "WRIST_YAW": 90,
            "GRIPPER": 0,
        }
        self.sliders = {}
        self.slider_cards = {}
        self.telemetry_widgets = {}
        self.telemetry_cards = {}
        self.kinematic_canvases = []

        # Root Grid Layout
        # Row 0: Top Header Bar
        # Row 1: Main Content (Tabs)
        # Row 2: Bottom Terminal
        self.grid_columnconfigure(0, weight=0, minsize=285)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=0)
        self.grid_rowconfigure(1, weight=1)
        self.grid_rowconfigure(2, weight=0)

        self.create_header_bar()
        self.create_sidebar()
        self.create_main_tabs()
        self.create_bottom_panel()

        self.check_response_queue()
        self.update_vision_feed()

        # Start Background Loading
        self.after(100, self.start_background_loading)

        # Initial sync
        self.sync_all_joint_views()
        self.on_tab_change()

    def start_background_loading(self):
        threading.Thread(target=self.brain.load_models, args=(self.log_message,), daemon=True).start()

    # ========================================================================
    #                         TOP TELEMETRY HEADER BAR
    # ========================================================================
    def create_header_bar(self):
        self.header_frame = ctk.CTkFrame(
            self,
            height=58,
            corner_radius=0,
            fg_color=config.COLOR_SURFACE,
            border_width=0,
        )
        self.header_frame.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.header_frame.grid_propagate(False)

        # Bottom hairline border
        sep = ctk.CTkFrame(self.header_frame, height=1, fg_color=config.COLOR_BORDER, corner_radius=0)
        sep.pack(side="bottom", fill="x")

        inner = ctk.CTkFrame(self.header_frame, fg_color="transparent")
        inner.pack(fill="both", expand=True, padx=16, pady=8)

        # Brand mark (Left)
        brand_wrap = ctk.CTkFrame(inner, fg_color="transparent")
        brand_wrap.pack(side="left")

        accent_bar = ctk.CTkFrame(brand_wrap, width=4, height=30, corner_radius=2, fg_color=config.COLOR_ACCENT)
        accent_bar.pack(side="left", padx=(0, 10))

        title_col = ctk.CTkFrame(brand_wrap, fg_color="transparent")
        title_col.pack(side="left")

        ctk.CTkLabel(
            title_col,
            text="L.A.V.O.O.K.",
            font=(config.FONT_UI, 18, "bold"),
            text_color=config.COLOR_TEXT,
        ).pack(anchor="w", pady=(0, 0))

        ctk.CTkLabel(
            title_col,
            text=config.APP_SUBTITLE,
            font=(config.FONT_MONO_FAMILY, 9, "bold"),
            text_color=config.COLOR_ACCENT_TEXT,
        ).pack(anchor="w")

        # Global Emergency Stop (Far Right)
        self.global_estop_btn = ctk.CTkButton(
            inner,
            text="E-STOP",
            width=104,
            height=34,
            corner_radius=6,
            fg_color=config.COLOR_DANGER,
            hover_color=config.COLOR_DANGER_HOVER,
            font=(config.FONT_UI, 12, "bold"),
            text_color="#FFFFFF",
            command=self.emergency_stop,
        )
        self.global_estop_btn.pack(side="right", padx=(12, 0))

        # Live Telemetry Pills (Right of center)
        pills_wrap = ctk.CTkFrame(inner, fg_color="transparent")
        pills_wrap.pack(side="right")

        # 4-DOF / 6-DOF Kinematics Selector
        self.dof_selector = ctk.CTkSegmentedButton(
            pills_wrap,
            values=["4-DOF", "6-DOF"],
            command=self.on_dof_mode_change,
            fg_color=config.COLOR_INPUT,
            selected_color=config.COLOR_ACCENT,
            selected_hover_color=config.COLOR_ACCENT_HOVER,
            unselected_color=config.COLOR_CARD,
            unselected_hover_color=config.COLOR_CARD_HOVER,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            height=30,
            width=116,
        )
        self.dof_selector.set(self.dof_mode)
        self.dof_selector.pack(side="left", padx=(0, 8))

        self.hdr_conn_dot, self.hdr_conn_lbl = self._create_status_pill(pills_wrap, "LINK", "OFFLINE", config.COLOR_TEXT_DIM)
        self.hdr_ai_dot, self.hdr_ai_lbl = self._create_status_pill(pills_wrap, "AI CORE", "IDLE", config.COLOR_TEXT_SUB)
        self.hdr_cam_dot, self.hdr_cam_lbl = self._create_status_pill(pills_wrap, "VISION", "STANDBY", config.COLOR_TEXT_DIM)

    def _create_status_pill(self, parent, prefix, value, dot_color):
        pill = ctk.CTkFrame(
            parent,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=6,
            height=32,
        )
        pill.pack(side="left", padx=5)

        dot = ctk.CTkLabel(pill, text="●", font=(config.FONT_UI, 11), text_color=dot_color)
        dot.pack(side="left", padx=(10, 5), pady=4)

        ctk.CTkLabel(
            pill,
            text=f"{prefix}:",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_DIM,
        ).pack(side="left", pady=4)

        val_lbl = ctk.CTkLabel(
            pill,
            text=value,
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT,
        )
        val_lbl.pack(side="left", padx=(4, 10), pady=4)
        return dot, val_lbl

    # ========================================================================
    #                              LEFT SIDEBAR
    # ========================================================================
    def create_sidebar(self):
        self.sidebar_outer = ctk.CTkFrame(
            self,
            width=285,
            corner_radius=0,
            fg_color=config.COLOR_SURFACE,
            border_width=0,
        )
        self.sidebar_outer.grid(row=1, column=0, rowspan=2, sticky="nsew")
        self.sidebar_outer.grid_propagate(False)

        # Right border line
        right_border = ctk.CTkFrame(self.sidebar_outer, width=1, fg_color=config.COLOR_BORDER, corner_radius=0)
        right_border.pack(side="right", fill="y")

        self.sidebar_frame = ctk.CTkScrollableFrame(
            self.sidebar_outer,
            fg_color="transparent",
            scrollbar_button_color=config.COLOR_CARD,
            scrollbar_button_hover_color=config.COLOR_BORDER_LIGHT,
        )
        self.sidebar_frame.pack(fill="both", expand=True, padx=10, pady=10)

        # --- CARD 1: CONNECTION ---
        conn_card = self._create_sidebar_card(self.sidebar_frame, "COMMUNICATION")

        self.mode_selector = ctk.CTkSegmentedButton(
            conn_card,
            values=["SERIAL", "WIFI"],
            command=self.on_mode_change,
            fg_color=config.COLOR_INPUT,
            selected_color=config.COLOR_ACCENT,
            selected_hover_color=config.COLOR_ACCENT_HOVER,
            unselected_color=config.COLOR_INPUT,
            unselected_hover_color=config.COLOR_CARD_HOVER,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 11, "bold"),
            height=30,
        )
        self.mode_selector.set("SERIAL")
        self.mode_selector.pack(fill="x", padx=12, pady=(4, 10))

        # Serial sub-frame
        self.serial_frame = ctk.CTkFrame(conn_card, fg_color="transparent")
        self.serial_frame.pack(fill="x", padx=12, pady=(0, 6))

        ctk.CTkLabel(
            self.serial_frame, text="SERIAL PORT", font=(config.FONT_MONO_FAMILY, 9, "bold"), text_color=config.COLOR_TEXT_SUB
        ).pack(anchor="w", pady=(0, 3))

        port_row = ctk.CTkFrame(self.serial_frame, fg_color="transparent")
        port_row.pack(fill="x", pady=(0, 8))

        self.port_option_menu = ctk.CTkComboBox(
            port_row,
            values=["Scanning..."],
            fg_color=config.COLOR_INPUT,
            button_color=config.COLOR_BORDER,
            button_hover_color=config.COLOR_BORDER_LIGHT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            dropdown_fg_color=config.COLOR_CARD,
            dropdown_hover_color=config.COLOR_CARD_HOVER,
            font=(config.FONT_MONO_FAMILY, 10),
            height=32,
        )
        self.port_option_menu.pack(side="left", fill="x", expand=True)

        self.refresh_port_btn = ctk.CTkButton(
            port_row,
            text="↻",
            width=32,
            height=32,
            fg_color=config.COLOR_INPUT,
            hover_color=config.COLOR_CARD_HOVER,
            border_width=1,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT_SUB,
            command=self.refresh_ports,
        )
        self.refresh_port_btn.pack(side="right", padx=(6, 0))

        ctk.CTkLabel(
            self.serial_frame, text="BAUD RATE", font=(config.FONT_MONO_FAMILY, 9, "bold"), text_color=config.COLOR_TEXT_SUB
        ).pack(anchor="w", pady=(0, 3))

        self.baud_option_menu = ctk.CTkComboBox(
            self.serial_frame,
            values=["9600", "115200", "250000"],
            fg_color=config.COLOR_INPUT,
            button_color=config.COLOR_BORDER,
            button_hover_color=config.COLOR_BORDER_LIGHT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            dropdown_fg_color=config.COLOR_CARD,
            dropdown_hover_color=config.COLOR_CARD_HOVER,
            font=(config.FONT_MONO_FAMILY, 10),
            height=32,
        )
        self.baud_option_menu.set("115200")
        self.baud_option_menu.pack(fill="x", pady=(0, 4))

        # WiFi sub-frame (hidden by default)
        self.wifi_frame = ctk.CTkFrame(conn_card, fg_color="transparent")

        ctk.CTkLabel(
            self.wifi_frame, text="ESP32 IP ADDRESS", font=(config.FONT_MONO_FAMILY, 9, "bold"), text_color=config.COLOR_TEXT_SUB
        ).pack(anchor="w", pady=(0, 3))

        self.ip_entry = ctk.CTkEntry(
            self.wifi_frame,
            placeholder_text="192.168.1.100",
            fg_color=config.COLOR_INPUT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_MONO_FAMILY, 11),
            height=32,
        )
        self.ip_entry.insert(0, "192.168.1.100")
        self.ip_entry.pack(fill="x", pady=(0, 8))

        ctk.CTkLabel(
            self.wifi_frame, text="TCP PORT", font=(config.FONT_MONO_FAMILY, 9, "bold"), text_color=config.COLOR_TEXT_SUB
        ).pack(anchor="w", pady=(0, 3))

        self.port_entry = ctk.CTkEntry(
            self.wifi_frame,
            placeholder_text="8080",
            fg_color=config.COLOR_INPUT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_MONO_FAMILY, 11),
            height=32,
        )
        self.port_entry.insert(0, "8080")
        self.port_entry.pack(fill="x", pady=(0, 4))

        self.connect_btn = ctk.CTkButton(
            conn_card,
            text="CONNECT CONTROLLER",
            height=36,
            corner_radius=6,
            fg_color=config.COLOR_ACCENT,
            hover_color=config.COLOR_ACCENT_HOVER,
            font=(config.FONT_UI, 12, "bold"),
            text_color="#FFFFFF",
            command=self.toggle_connection,
        )
        self.connect_btn.pack(fill="x", padx=12, pady=(8, 12))

        # --- CARD 2: CAMERA INPUT ---
        cam_card = self._create_sidebar_card(self.sidebar_frame, "OPTICAL SENSOR")

        cam_row = ctk.CTkFrame(cam_card, fg_color="transparent")
        cam_row.pack(fill="x", padx=12, pady=(2, 12))

        self.cam_option_menu = ctk.CTkComboBox(
            cam_row,
            values=["Scanning..."],
            fg_color=config.COLOR_INPUT,
            button_color=config.COLOR_BORDER,
            button_hover_color=config.COLOR_BORDER_LIGHT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            dropdown_fg_color=config.COLOR_CARD,
            dropdown_hover_color=config.COLOR_CARD_HOVER,
            font=(config.FONT_MONO_FAMILY, 10),
            height=32,
            command=self.on_cam_selection_change,
        )
        self.cam_option_menu.pack(side="left", fill="x", expand=True)

        self.refresh_cam_btn = ctk.CTkButton(
            cam_row,
            text="↻",
            width=32,
            height=32,
            fg_color=config.COLOR_INPUT,
            hover_color=config.COLOR_CARD_HOVER,
            border_width=1,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT_SUB,
            command=self.scan_cameras,
        )
        self.refresh_cam_btn.pack(side="right", padx=(6, 0))

        # --- CARD 3: AI VOICE & TEXT COMMAND ---
        ai_card = self._create_sidebar_card(self.sidebar_frame, "AI COMMAND INTERFACE")

        self.start_ai_btn = ctk.CTkButton(
            ai_card,
            text="LISTEN  (VOICE)",
            height=42,
            corner_radius=6,
            fg_color=config.COLOR_ACCENT_MUTED,
            hover_color=config.COLOR_ACCENT,
            border_width=1,
            border_color=config.COLOR_ACCENT,
            font=(config.FONT_UI, 12, "bold"),
            text_color=config.COLOR_TEXT,
            command=self.start_ai_thread,
        )
        self.start_ai_btn.pack(fill="x", padx=12, pady=(4, 10))

        input_row = ctk.CTkFrame(ai_card, fg_color="transparent")
        input_row.pack(fill="x", padx=12, pady=(0, 8))

        self.command_entry = ctk.CTkEntry(
            input_row,
            placeholder_text="Type AI or joint cmd...",
            height=34,
            fg_color=config.COLOR_INPUT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            placeholder_text_color=config.COLOR_TEXT_DIM,
            font=(config.FONT_UI, 11),
        )
        self.command_entry.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.command_entry.bind("<Return>", lambda _e: self.process_text_command())

        self.send_btn = ctk.CTkButton(
            input_row,
            text="→",
            width=36,
            height=34,
            corner_radius=6,
            fg_color=config.COLOR_ACCENT,
            hover_color=config.COLOR_ACCENT_HOVER,
            text_color="#FFFFFF",
            font=(config.FONT_UI, 14, "bold"),
            command=self.process_text_command,
        )
        self.send_btn.pack(side="right")

        # Quick command chips
        chips_row = ctk.CTkFrame(ai_card, fg_color="transparent")
        chips_row.pack(fill="x", padx=12, pady=(0, 12))
        chips_row.grid_columnconfigure((0, 1, 2), weight=1)
        for idx, (chip_lbl, chip_cmd) in enumerate([("Wave", "wave"), ("Dance", "dance"), ("Home", "home")]):
            ctk.CTkButton(
                chips_row,
                text=chip_lbl,
                width=50,
                height=26,
                corner_radius=5,
                fg_color=config.COLOR_INPUT,
                hover_color=config.COLOR_CARD_HOVER,
                border_width=1,
                border_color=config.COLOR_BORDER,
                text_color=config.COLOR_TEXT_SUB,
                font=(config.FONT_MONO_FAMILY, 10),
                command=lambda c=chip_cmd: self.run_quick_command(c),
            ).grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else 3, 0))

        # Credits subtle footer in sidebar
        ctk.CTkLabel(
            self.sidebar_frame,
            text="LAVOOK ARM SUITE  ·  @btdelen",
            font=(config.FONT_MONO_FAMILY, 9),
            text_color=config.COLOR_TEXT_DIM,
        ).pack(pady=(8, 2))

        self.refresh_ports()
        self.after(500, self.scan_cameras)

    def _create_sidebar_card(self, parent, title):
        card = ctk.CTkFrame(
            parent,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        card.pack(fill="x", pady=(0, 12))

        hdr = ctk.CTkFrame(card, fg_color="transparent")
        hdr.pack(fill="x", padx=12, pady=(10, 6))

        ctk.CTkFrame(hdr, width=6, height=6, corner_radius=2, fg_color=config.COLOR_ACCENT).pack(side="left", padx=(0, 7))
        ctk.CTkLabel(
            hdr,
            text=title,
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(side="left")
        return card

    # ========================================================================
    #                            MAIN WORKSPACE TABS
    # ========================================================================
    def create_main_tabs(self):
        self.tab_view = ctk.CTkTabview(
            self,
            fg_color=config.COLOR_SURFACE,
            corner_radius=10,
            border_width=1,
            border_color=config.COLOR_BORDER,
            segmented_button_fg_color=config.COLOR_INPUT,
            segmented_button_selected_color=config.COLOR_ACCENT,
            segmented_button_selected_hover_color=config.COLOR_ACCENT_HOVER,
            segmented_button_unselected_color=config.COLOR_INPUT,
            segmented_button_unselected_hover_color=config.COLOR_CARD_HOVER,
            text_color=config.COLOR_TEXT,
            command=self.on_tab_change,
        )
        self.tab_view.grid(row=1, column=1, sticky="nsew", padx=14, pady=(12, 8))
        self.tab_view._segmented_button.configure(font=(config.FONT_UI, 11, "bold"), height=32)

        self.tab_ctrl = self.tab_view.add("CONTROL CENTER")
        self.tab_manual = self.tab_view.add("MANUAL JOINTS")
        self.tab_vis = self.tab_view.add("VISION FEED")

        self.setup_control_tab()
        self.setup_manual_tab()
        self.setup_vision_tab()

    # --- TAB 1: CONTROL CENTER ---
    def setup_control_tab(self):
        self.tab_ctrl.grid_columnconfigure(0, weight=1)
        self.tab_ctrl.grid_columnconfigure(1, weight=0, minsize=335)
        self.tab_ctrl.grid_rowconfigure(0, weight=1)

        # LEFT COLUMN: Kinematic Preview + 5-Axis Telemetry Bar
        left_col = ctk.CTkFrame(self.tab_ctrl, fg_color="transparent")
        left_col.grid(row=0, column=0, sticky="nsew", padx=(8, 6), pady=8)
        left_col.grid_columnconfigure(0, weight=1)
        left_col.grid_rowconfigure(0, weight=1)
        left_col.grid_rowconfigure(1, weight=0)

        # Kinematic preview card
        kin_card = ctk.CTkFrame(
            left_col,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        kin_card.grid(row=0, column=0, sticky="nsew", pady=(0, 10))
        kin_card.grid_columnconfigure(0, weight=1)
        kin_card.grid_rowconfigure(0, weight=1)

        self.ctrl_kin_canvas = KinematicArmCanvas(kin_card)
        self.ctrl_kin_canvas.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)
        self.kinematic_canvases.append(self.ctrl_kin_canvas)

        # Dynamic Multi-Axis Telemetry Strip (5 cards in 4-DOF, 7 cards in 6-DOF)
        self.telem_row = ctk.CTkFrame(left_col, fg_color="transparent")
        self.telem_row.grid(row=1, column=0, sticky="ew")
        self._build_telemetry_strip()

        # RIGHT COLUMN: AI Status + Motion Override + Quick Macros
        right_col = ctk.CTkFrame(self.tab_ctrl, fg_color="transparent")
        right_col.grid(row=0, column=1, sticky="nsew", padx=(6, 8), pady=8)
        right_col.grid_columnconfigure(0, weight=1)

        # Card 1: AI Mission Status
        ai_card = ctk.CTkFrame(
            right_col,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        ai_card.pack(fill="x", pady=(0, 10))

        ctk.CTkLabel(
            ai_card,
            text="AI MISSION STATUS",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(anchor="w", padx=14, pady=(12, 8))

        self.status_badge = ctk.CTkFrame(
            ai_card,
            fg_color=config.COLOR_INPUT,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=6,
            height=42,
        )
        self.status_badge.pack(fill="x", padx=14, pady=(0, 8))

        self.ai_status_dot = ctk.CTkLabel(self.status_badge, text="●", font=(config.FONT_UI, 15), text_color=config.COLOR_TEXT_SUB)
        self.ai_status_dot.pack(side="left", padx=(14, 8), pady=8)

        self.ai_status_label = ctk.CTkLabel(
            self.status_badge,
            text="SYSTEM IDLE",
            font=(config.FONT_MONO_FAMILY, 12, "bold"),
            text_color=config.COLOR_TEXT,
        )
        self.ai_status_label.pack(side="left", pady=8)

        self.last_cmd_label = ctk.CTkLabel(
            ai_card,
            text="Last command: —",
            font=(config.FONT_MONO_FAMILY, 10),
            text_color=config.COLOR_TEXT_DIM,
            anchor="w",
        )
        self.last_cmd_label.pack(fill="x", padx=14, pady=(0, 12))

        # Card 2: Motion Override (GRBL / Cycle Controls)
        override_card = ctk.CTkFrame(
            right_col,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        override_card.pack(fill="x", pady=(0, 10))

        ctk.CTkLabel(
            override_card,
            text="MOTION OVERRIDE",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(anchor="w", padx=14, pady=(12, 8))

        ov_grid = ctk.CTkFrame(override_card, fg_color="transparent")
        ov_grid.pack(fill="x", padx=14, pady=(0, 14))
        ov_grid.grid_columnconfigure((0, 1, 2), weight=1)

        self.pause_btn = ctk.CTkButton(
            ov_grid,
            text="PAUSE",
            width=70,
            height=40,
            corner_radius=6,
            fg_color=config.COLOR_WARNING_BG,
            hover_color=config.COLOR_WARNING,
            border_width=1,
            border_color=config.COLOR_WARNING,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 11, "bold"),
            command=lambda: self.send_command(config.CMD_HOLD),
        )
        self.pause_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))

        self.resume_btn = ctk.CTkButton(
            ov_grid,
            text="RESUME",
            width=70,
            height=40,
            corner_radius=6,
            fg_color=config.COLOR_SUCCESS_BG,
            hover_color=config.COLOR_SUCCESS,
            border_width=1,
            border_color=config.COLOR_SUCCESS,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 11, "bold"),
            command=lambda: self.send_command(config.CMD_RESUME),
        )
        self.resume_btn.grid(row=0, column=1, sticky="ew", padx=4)

        self.home_btn = ctk.CTkButton(
            ov_grid,
            text="HOME $H",
            width=70,
            height=40,
            corner_radius=6,
            fg_color=config.COLOR_ACCENT_MUTED,
            hover_color=config.COLOR_ACCENT,
            border_width=1,
            border_color=config.COLOR_ACCENT,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 11, "bold"),
            command=lambda: self.send_command(config.CMD_HOME),
        )
        self.home_btn.grid(row=0, column=2, sticky="ew", padx=(4, 0))

        # Card 3: Quick Macros
        macro_card = ctk.CTkFrame(
            right_col,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        macro_card.pack(fill="both", expand=True)

        ctk.CTkLabel(
            macro_card,
            text="QUICK ROUTINES & POSES",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(anchor="w", padx=14, pady=(12, 8))

        macro_grid = ctk.CTkFrame(macro_card, fg_color="transparent")
        macro_grid.pack(fill="both", expand=True, padx=14, pady=(0, 14))
        macro_grid.grid_columnconfigure((0, 1), weight=1)
        macro_grid.grid_rowconfigure((0, 1), weight=1)

        macros = [
            ("HOME POSE", "90·150·120·60", self.move_to_zero),
            ("READY POSE", "90·110·90·90", lambda: self.apply_preset("Ready")),
            ("WAVE", "Wrist 3× cycle", lambda: self.run_quick_command("wave")),
            ("DANCE", "5s multi-axis", lambda: self.run_quick_command("dance")),
        ]
        for idx, (m_title, m_sub, m_cmd) in enumerate(macros):
            r, c = divmod(idx, 2)
            btn = ctk.CTkButton(
                macro_grid,
                text=f"{m_title}\n{m_sub}",
                width=100,
                height=52,
                corner_radius=6,
                fg_color=config.COLOR_INPUT,
                hover_color=config.COLOR_CARD_HOVER,
                border_width=1,
                border_color=config.COLOR_BORDER,
                text_color=config.COLOR_TEXT,
                font=(config.FONT_UI, 11, "bold"),
                command=m_cmd,
            )
            btn.grid(row=r, column=c, sticky="nsew", padx=(0 if c == 0 else 4, 4 if c == 0 else 0), pady=(0 if r == 0 else 4, 4 if r == 0 else 0))

    # --- TAB 2: MANUAL JOINTS ---
    def setup_manual_tab(self):
        self.tab_manual.grid_columnconfigure(0, weight=14)
        self.tab_manual.grid_columnconfigure(1, weight=10)
        self.tab_manual.grid_rowconfigure(0, weight=1)

        # LEFT COLUMN: Sliders + Bottom Actions
        left_panel = ctk.CTkFrame(self.tab_manual, fg_color="transparent")
        left_panel.grid(row=0, column=0, sticky="nsew", padx=(8, 6), pady=8)
        left_panel.grid_columnconfigure(0, weight=1)
        left_panel.grid_rowconfigure(1, weight=1)

        # Top control bar
        top_bar = ctk.CTkFrame(left_panel, fg_color="transparent")
        top_bar.grid(row=0, column=0, sticky="ew", pady=(0, 8))

        self.manual_header_lbl = ctk.CTkLabel(
            top_bar,
            text=f"AXIS ACTUATORS ({self.dof_mode} + GRIPPER)",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        )
        self.manual_header_lbl.pack(side="left", padx=4)

        self.live_sync_switch = ctk.CTkSwitch(
            top_bar,
            text="Live Sync",
            font=(config.FONT_UI, 11),
            text_color=config.COLOR_TEXT_SUB,
            progress_color=config.COLOR_ACCENT,
            button_color=config.COLOR_TEXT,
            button_hover_color="#FFFFFF",
            command=self.toggle_live_sync,
        )
        self.live_sync_switch.pack(side="right", padx=4)

        # Scrollable sliders container
        self.manual_frame = ctk.CTkScrollableFrame(
            left_panel,
            fg_color="transparent",
            scrollbar_button_color=config.COLOR_CARD,
            scrollbar_button_hover_color=config.COLOR_BORDER_LIGHT,
        )
        self.manual_frame.grid(row=1, column=0, sticky="nsew")

        def create_slider_row(parent, label_text, axis_key, default_val, highlight=False):
            frame = ctk.CTkFrame(
                parent,
                fg_color=config.COLOR_CARD,
                border_width=1,
                border_color=config.COLOR_ACCENT if highlight else config.COLOR_BORDER,
                corner_radius=8,
            )
            frame.pack(fill="x", pady=(0, 6))

            top_row = ctk.CTkFrame(frame, fg_color="transparent")
            top_row.pack(fill="x", padx=12, pady=(6, 0))

            ctk.CTkLabel(
                top_row,
                text=label_text.upper(),
                font=(config.FONT_MONO_FAMILY, 10, "bold"),
                text_color=config.COLOR_ACCENT_TEXT if highlight else config.COLOR_TEXT_SUB,
            ).pack(side="left")

            val_lbl = ctk.CTkLabel(
                top_row,
                text=f"{default_val}°",
                font=(config.FONT_MONO_FAMILY, 13, "bold"),
                text_color=config.COLOR_TEXT,
            )
            val_lbl.pack(side="right")

            ctrl_row = ctk.CTkFrame(frame, fg_color="transparent")
            ctrl_row.pack(fill="x", padx=10, pady=(2, 7))

            dec_btn = ctk.CTkButton(
                ctrl_row,
                text="-5",
                width=34,
                height=28,
                corner_radius=5,
                fg_color=config.COLOR_INPUT,
                hover_color=config.COLOR_CARD_HOVER,
                border_width=1,
                border_color=config.COLOR_BORDER,
                text_color=config.COLOR_TEXT_SUB,
                font=(config.FONT_MONO_FAMILY, 10, "bold"),
                command=lambda k=axis_key: self.nudge_joint(k, -5),
            )
            dec_btn.pack(side="left", padx=(0, 6))

            slider = ctk.CTkSlider(
                ctrl_row,
                from_=0,
                to=180,
                number_of_steps=180,
                fg_color=config.COLOR_INPUT,
                progress_color=config.COLOR_ACCENT,
                button_color=config.COLOR_TEXT,
                button_hover_color=config.COLOR_ACCENT,
                command=lambda v, k=axis_key: self.on_slider_change(k, v),
            )
            slider.set(default_val)
            slider.pack(side="left", fill="x", expand=True, padx=4)

            inc_btn = ctk.CTkButton(
                ctrl_row,
                text="+5",
                width=34,
                height=28,
                corner_radius=5,
                fg_color=config.COLOR_INPUT,
                hover_color=config.COLOR_CARD_HOVER,
                border_width=1,
                border_color=config.COLOR_BORDER,
                text_color=config.COLOR_TEXT_SUB,
                font=(config.FONT_MONO_FAMILY, 10, "bold"),
                command=lambda k=axis_key: self.nudge_joint(k, 5),
            )
            inc_btn.pack(side="left", padx=(6, 8))

            go_btn = ctk.CTkButton(
                ctrl_row,
                text="GO",
                width=52,
                height=28,
                corner_radius=5,
                fg_color=config.COLOR_ACCENT_MUTED,
                hover_color=config.COLOR_ACCENT,
                border_width=1,
                border_color=config.COLOR_ACCENT,
                text_color=config.COLOR_TEXT,
                font=(config.FONT_UI, 10, "bold"),
                command=lambda k=axis_key: self.move_single_axis(k, self.sliders[k][0].get()),
            )
            go_btn.pack(side="right")

            self.sliders[axis_key] = (slider, val_lbl, label_text)
            self.slider_cards[axis_key] = frame

        create_slider_row(self.manual_frame, "Base (J1)", "BASE", self.joint_angles["BASE"])
        create_slider_row(self.manual_frame, "Shoulder (J2)", "SHOULDER", self.joint_angles["SHOULDER"])
        create_slider_row(self.manual_frame, "Elbow (J3)", "ELBOW", self.joint_angles["ELBOW"])
        create_slider_row(self.manual_frame, "Wrist Pitch (J4)", "WRIST", self.joint_angles["WRIST"])
        create_slider_row(self.manual_frame, "Wrist Roll (J5 · 6-DOF)", "WRIST_ROLL", self.joint_angles["WRIST_ROLL"])
        create_slider_row(self.manual_frame, "Wrist Yaw (J6 · 6-DOF)", "WRIST_YAW", self.joint_angles["WRIST_YAW"])
        create_slider_row(self.manual_frame, "Gripper (End Effector)", "GRIPPER", self.joint_angles["GRIPPER"], highlight=True)
        self._apply_dof_slider_visibility()

        # Bottom action buttons
        btn_frame = ctk.CTkFrame(left_panel, fg_color="transparent")
        btn_frame.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        btn_frame.grid_columnconfigure((0, 1), weight=1)

        self.zero_btn = ctk.CTkButton(
            btn_frame,
            text="HOME POSITION",
            height=38,
            corner_radius=6,
            fg_color=config.COLOR_CARD,
            hover_color=config.COLOR_CARD_HOVER,
            border_width=1,
            border_color=config.COLOR_BORDER_LIGHT,
            text_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 12, "bold"),
            command=self.move_to_zero,
        )
        self.zero_btn.grid(row=0, column=0, sticky="ew", padx=(0, 5))

        self.move_all_btn = ctk.CTkButton(
            btn_frame,
            text="MOVE ALL MOTORS",
            height=38,
            corner_radius=6,
            fg_color=config.COLOR_ACCENT,
            hover_color=config.COLOR_ACCENT_HOVER,
            text_color="#FFFFFF",
            font=(config.FONT_UI, 12, "bold"),
            command=self.move_all_joints,
        )
        self.move_all_btn.grid(row=0, column=1, sticky="ew", padx=(5, 0))

        # RIGHT COLUMN: Live Pose Canvas + Presets
        right_panel = ctk.CTkFrame(self.tab_manual, fg_color="transparent")
        right_panel.grid(row=0, column=1, sticky="nsew", padx=(6, 8), pady=8)
        right_panel.grid_columnconfigure(0, weight=1)
        right_panel.grid_rowconfigure(0, weight=1)
        right_panel.grid_rowconfigure(1, weight=0)

        preview_card = ctk.CTkFrame(
            right_panel,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        preview_card.grid(row=0, column=0, sticky="nsew", pady=(0, 10))
        preview_card.grid_columnconfigure(0, weight=1)
        preview_card.grid_rowconfigure(0, weight=1)

        self.manual_kin_canvas = KinematicArmCanvas(preview_card)
        self.manual_kin_canvas.grid(row=0, column=0, sticky="nsew", padx=8, pady=8)
        self.kinematic_canvases.append(self.manual_kin_canvas)

        presets_card = ctk.CTkFrame(
            right_panel,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        presets_card.grid(row=1, column=0, sticky="ew")

        ctk.CTkLabel(
            presets_card,
            text="POSITION PRESETS",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(anchor="w", padx=12, pady=(10, 6))

        presets_grid = ctk.CTkFrame(presets_card, fg_color="transparent")
        presets_grid.pack(fill="x", padx=12, pady=(0, 12))
        presets_grid.grid_columnconfigure((0, 1), weight=1)

        for idx, preset_name in enumerate(config.JOINT_PRESETS.keys()):
            r, c = divmod(idx, 2)
            ctk.CTkButton(
                presets_grid,
                text=preset_name.upper(),
                height=34,
                corner_radius=6,
                fg_color=config.COLOR_INPUT,
                hover_color=config.COLOR_ACCENT_MUTED,
                border_width=1,
                border_color=config.COLOR_BORDER,
                text_color=config.COLOR_TEXT,
                font=(config.FONT_UI, 11, "bold"),
                command=lambda p=preset_name: self.apply_preset(p),
            ).grid(row=r, column=c, sticky="ew", padx=(0 if c == 0 else 4, 4 if c == 0 else 0), pady=3)

    # --- TAB 3: VISION FEED ---
    def setup_vision_tab(self):
        self.tab_vis.grid_columnconfigure(0, weight=1)
        self.tab_vis.grid_rowconfigure(0, weight=0)
        self.tab_vis.grid_rowconfigure(1, weight=1)
        self.tab_vis.grid_rowconfigure(2, weight=0)

        # HUD Status Strip
        hud_bar = ctk.CTkFrame(
            self.tab_vis,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=6,
            height=34,
        )
        hud_bar.grid(row=0, column=0, sticky="ew", padx=8, pady=(8, 6))

        ctk.CTkLabel(
            hud_bar,
            text="●  OPTICAL FEED // YOLOv8 DETECTOR",
            font=(config.FONT_MONO_FAMILY, 10, "bold"),
            text_color=config.COLOR_ACCENT_TEXT,
        ).pack(side="left", padx=12, pady=6)

        self.vis_hud_info = ctk.CTkLabel(
            hud_bar,
            text="RES: 640×480   |   CONF: 0.60   |   BBOX: ON",
            font=(config.FONT_MONO_FAMILY, 10),
            text_color=config.COLOR_TEXT_SUB,
        )
        self.vis_hud_info.pack(side="right", padx=12, pady=6)

        # Camera Feed Viewport
        feed_frame = ctk.CTkFrame(
            self.tab_vis,
            fg_color="#0A0C10",
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        feed_frame.grid(row=1, column=0, sticky="nsew", padx=8, pady=4)
        feed_frame.grid_columnconfigure(0, weight=1)
        feed_frame.grid_rowconfigure(0, weight=1)

        self.video_label = ctk.CTkLabel(
            feed_frame,
            text="OPTICAL SENSOR STANDBY\nSelect an active camera from the left panel",
            fg_color="transparent",
            text_color=config.COLOR_TEXT_DIM,
            font=(config.FONT_MONO_FAMILY, 12),
        )
        self.video_label.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)

        # Bottom Controls Card
        self.vis_controls = ctk.CTkFrame(
            self.tab_vis,
            fg_color=config.COLOR_CARD,
            border_width=1,
            border_color=config.COLOR_BORDER,
            corner_radius=8,
        )
        self.vis_controls.grid(row=2, column=0, padx=8, pady=(6, 8), sticky="ew")

        self.bbox_switch = ctk.CTkSwitch(
            self.vis_controls,
            text="Bounding Boxes",
            command=self.toggle_bboxes,
            onvalue=True,
            offvalue=False,
            progress_color=config.COLOR_ACCENT,
            button_color=config.COLOR_TEXT,
            font=(config.FONT_UI, 11, "bold"),
            text_color=config.COLOR_TEXT,
        )
        self.bbox_switch.select()
        self.bbox_switch.pack(side="left", padx=16, pady=10)

        self.conf_label = ctk.CTkLabel(
            self.vis_controls,
            text="Confidence: 0.60",
            font=(config.FONT_MONO_FAMILY, 11),
            text_color=config.COLOR_TEXT_SUB,
        )
        self.conf_label.pack(side="left", padx=(16, 6), pady=10)

        self.conf_slider = ctk.CTkSlider(
            self.vis_controls,
            from_=0.1,
            to=1.0,
            number_of_steps=90,
            width=180,
            fg_color=config.COLOR_INPUT,
            progress_color=config.COLOR_ACCENT,
            button_color=config.COLOR_TEXT,
            button_hover_color=config.COLOR_ACCENT,
            command=self.update_conf_threshold,
        )
        self.conf_slider.set(0.60)
        self.conf_slider.pack(side="left", padx=6, pady=10)

        self.res_option_menu = ctk.CTkComboBox(
            self.vis_controls,
            values=["640x480 (Fast)", "800x600 (Balanced)", "1280x720 (HD/Slow)"],
            width=170,
            fg_color=config.COLOR_INPUT,
            button_color=config.COLOR_BORDER,
            button_hover_color=config.COLOR_BORDER_LIGHT,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT,
            dropdown_fg_color=config.COLOR_CARD,
            font=(config.FONT_MONO_FAMILY, 10),
            command=self.update_resolution,
        )
        self.res_option_menu.set("640x480 (Fast)")
        self.res_option_menu.pack(side="right", padx=14, pady=10)

        ctk.CTkLabel(
            self.vis_controls,
            text="Resolution:",
            font=(config.FONT_UI, 11),
            text_color=config.COLOR_TEXT_SUB,
        ).pack(side="right", padx=(10, 4), pady=10)

    # ========================================================================
    #                          BOTTOM TERMINAL PANEL
    # ========================================================================
    def create_bottom_panel(self):
        self.log_frame = ctk.CTkFrame(
            self,
            height=190,
            corner_radius=10,
            fg_color=config.COLOR_SURFACE,
            border_width=1,
            border_color=config.COLOR_BORDER,
        )
        self.log_frame.grid(row=2, column=1, sticky="nsew", padx=14, pady=(0, 12))
        self.log_frame.grid_propagate(False)
        self.log_frame.grid_columnconfigure(0, weight=1)
        self.log_frame.grid_rowconfigure(1, weight=1)

        # Header Bar with Filter Pills + Clear
        header_row = ctk.CTkFrame(self.log_frame, fg_color="transparent")
        header_row.grid(row=0, column=0, sticky="ew", padx=12, pady=(8, 4))

        ctk.CTkFrame(header_row, width=7, height=7, corner_radius=2, fg_color=config.COLOR_ACCENT).pack(side="left", padx=(0, 8))

        self.log_header = ctk.CTkLabel(
            header_row,
            text="DATA STREAM // TERMINAL",
            font=(config.FONT_MONO_FAMILY, 11, "bold"),
            text_color=config.COLOR_TEXT_SUB,
        )
        self.log_header.pack(side="left")

        ctk.CTkButton(
            header_row,
            text="CLEAR",
            width=58,
            height=24,
            corner_radius=5,
            fg_color=config.COLOR_INPUT,
            hover_color=config.COLOR_CARD_HOVER,
            border_width=1,
            border_color=config.COLOR_BORDER,
            text_color=config.COLOR_TEXT_SUB,
            font=(config.FONT_MONO_FAMILY, 9, "bold"),
            command=self.clear_terminal,
        ).pack(side="right", padx=(8, 0))

        self.filter_buttons = {}
        for flt in reversed(["ALL", "TX/RX", "AI", "ERR"]):
            btn = ctk.CTkButton(
                header_row,
                text=flt,
                width=48,
                height=24,
                corner_radius=5,
                fg_color=config.COLOR_ACCENT_MUTED if flt == "ALL" else config.COLOR_INPUT,
                hover_color=config.COLOR_CARD_HOVER,
                border_width=1,
                border_color=config.COLOR_ACCENT if flt == "ALL" else config.COLOR_BORDER,
                text_color=config.COLOR_TEXT if flt == "ALL" else config.COLOR_TEXT_SUB,
                font=(config.FONT_MONO_FAMILY, 9, "bold"),
                command=lambda f=flt: self.set_log_filter(f),
            )
            btn.pack(side="right", padx=2)
            self.filter_buttons[flt] = btn

        # Terminal textbox
        self.log_textbox = ctk.CTkTextbox(
            self.log_frame,
            font=config.FONT_MONO,
            fg_color=config.COLOR_INPUT,
            text_color=config.COLOR_TEXT,
            corner_radius=6,
            border_width=1,
            border_color=config.COLOR_BORDER,
        )
        self.log_textbox.grid(row=1, column=0, sticky="nsew", padx=10, pady=(2, 10))
        self.log_textbox.configure(state="disabled")

        # Configure Tags for Colors
        self.log_textbox._textbox.tag_config("time", foreground=config.TERM_COLORS["TIME"])
        self.log_textbox._textbox.tag_config("tx", foreground=config.TERM_COLORS["[TX]"])
        self.log_textbox._textbox.tag_config("rx", foreground=config.TERM_COLORS["[RX]"])
        self.log_textbox._textbox.tag_config("err", foreground=config.TERM_COLORS["[ERR]"])
        self.log_textbox._textbox.tag_config("ai", foreground=config.TERM_COLORS["[AI]"])
        self.log_textbox._textbox.tag_config("vis", foreground=config.TERM_COLORS["[VIS]"])
        self.log_textbox._textbox.tag_config("nav", foreground=config.TERM_COLORS["[NAV]"])
        self.log_textbox._textbox.tag_config("sys", foreground=config.TERM_COLORS["[SYS]"])

    def on_tab_change(self):
        # Compact terminal slightly in Vision Feed for more viewport height, without ever overlapping sidebar
        if self.tab_view.get() == "VISION FEED":
            self.log_frame.configure(height=135)
        else:
            self.log_frame.configure(height=190)
        # Refresh canvases when switching tabs
        self.after(20, self.update_kinematic_previews)

    # ========================================================================
    #                      JOINT & KINEMATIC SYNC HELPERS
    # ========================================================================
    def _build_telemetry_strip(self):
        for child in self.telem_row.winfo_children():
            child.destroy()
        self.telemetry_widgets.clear()

        if self.dof_mode == "6-DOF":
            axes = [
                ("BASE", "J1 BASE"),
                ("SHOULDER", "J2 SHLDR"),
                ("ELBOW", "J3 ELBOW"),
                ("WRIST", "J4 PITCH"),
                ("WRIST_ROLL", "J5 ROLL"),
                ("WRIST_YAW", "J6 YAW"),
                ("GRIPPER", "GRIP"),
            ]
            font_sz = 14
            bar_w = 42
        else:
            axes = [
                ("BASE", "BASE"),
                ("SHOULDER", "SHLDR"),
                ("ELBOW", "ELBOW"),
                ("WRIST", "WRIST"),
                ("GRIPPER", "GRIP"),
            ]
            font_sz = 16
            bar_w = 60

        for col_idx in range(7):
            self.telem_row.grid_columnconfigure(col_idx, weight=0)

        for idx, (axis_key, short_name) in enumerate(axes):
            self.telem_row.grid_columnconfigure(idx, weight=1)
            t_card = ctk.CTkFrame(
                self.telem_row,
                fg_color=config.COLOR_CARD,
                border_width=1,
                border_color=config.COLOR_BORDER,
                corner_radius=8,
            )
            t_card.grid(row=0, column=idx, sticky="ew", padx=(0 if idx == 0 else 4, 0))

            ctk.CTkLabel(
                t_card,
                text=short_name,
                font=(config.FONT_MONO_FAMILY, 9, "bold"),
                text_color=config.COLOR_TEXT_DIM,
            ).pack(pady=(8, 0))

            val_lbl = ctk.CTkLabel(
                t_card,
                text=f"{self.joint_angles[axis_key]}°",
                font=(config.FONT_MONO_FAMILY, font_sz, "bold"),
                text_color=config.COLOR_TEXT,
            )
            val_lbl.pack(pady=(1, 4))

            bar = ctk.CTkProgressBar(
                t_card,
                width=bar_w,
                height=4,
                corner_radius=2,
                fg_color=config.COLOR_INPUT,
                progress_color=config.COLOR_ACCENT,
            )
            bar.set(self.joint_angles[axis_key] / 180.0)
            bar.pack(fill="x", padx=8, pady=(0, 10))
            self.telemetry_widgets[axis_key] = (val_lbl, bar)

    def _apply_dof_slider_visibility(self):
        if self.dof_mode == "6-DOF":
            for k in ("WRIST_ROLL", "WRIST_YAW"):
                if k in self.slider_cards:
                    self.slider_cards[k].pack(fill="x", pady=(0, 6), before=self.slider_cards["GRIPPER"])
        else:
            for k in ("WRIST_ROLL", "WRIST_YAW"):
                if k in self.slider_cards:
                    self.slider_cards[k].pack_forget()
        if hasattr(self, "manual_header_lbl"):
            self.manual_header_lbl.configure(text=f"AXIS ACTUATORS ({self.dof_mode} + GRIPPER)")

    def on_dof_mode_change(self, mode):
        self.dof_mode = mode
        self._build_telemetry_strip()
        self._apply_dof_slider_visibility()
        self.update_kinematic_previews()
        proto = "7-axis (J1-J6 + Gripper)" if mode == "6-DOF" else "5-axis (J1-J4 + Gripper)"
        self.log_message(f"[SYS] Kinematics profile switched to {mode} — protocol: {proto}")

    def build_joint_command(self, angles=None):
        a = angles if angles is not None else self.joint_angles
        if self.dof_mode == "6-DOF":
            return f"{a['BASE']},{a['SHOULDER']},{a['ELBOW']},{a['WRIST']},{a['WRIST_ROLL']},{a['WRIST_YAW']},{a['GRIPPER']}"
        return f"{a['BASE']},{a['SHOULDER']},{a['ELBOW']},{a['WRIST']},{a['GRIPPER']}"

    def on_slider_change(self, axis_key, value):
        val = int(round(float(value)))
        self.joint_angles[axis_key] = val
        if axis_key in self.sliders:
            self.sliders[axis_key][1].configure(text=f"{val}°")
        self.update_telemetry_card(axis_key, val)
        self.update_kinematic_previews()

        if self.live_sync and self.is_connected:
            self.move_single_axis(axis_key, val)

    def nudge_joint(self, axis_key, delta):
        new_val = max(0, min(180, self.joint_angles[axis_key] + delta))
        self.joint_angles[axis_key] = new_val
        if axis_key in self.sliders:
            self.sliders[axis_key][0].set(new_val)
            self.sliders[axis_key][1].configure(text=f"{new_val}°")
        self.update_telemetry_card(axis_key, new_val)
        self.update_kinematic_previews()
        if self.live_sync and self.is_connected:
            self.move_single_axis(axis_key, new_val)

    def toggle_live_sync(self):
        self.live_sync = bool(self.live_sync_switch.get())
        state = "ENABLED" if self.live_sync else "DISABLED"
        self.log_message(f"[SYS] Live slider sync {state}.")

    def update_telemetry_card(self, axis_key, val):
        if axis_key in self.telemetry_widgets:
            lbl, bar = self.telemetry_widgets[axis_key]
            lbl.configure(text=f"{int(val)}°")
            bar.set(max(0.0, min(1.0, val / 180.0)))

    def update_kinematic_previews(self):
        a = self.joint_angles
        for canvas in self.kinematic_canvases:
            try:
                canvas.set_angles(
                    a["BASE"],
                    a["SHOULDER"],
                    a["ELBOW"],
                    a["WRIST"],
                    a["GRIPPER"],
                    wrist_roll=a["WRIST_ROLL"],
                    wrist_yaw=a["WRIST_YAW"],
                    dof_mode=self.dof_mode,
                )
            except Exception:
                pass

    def sync_all_joint_views(self):
        for axis_key, val in self.joint_angles.items():
            if axis_key in self.sliders:
                self.sliders[axis_key][0].set(val)
                self.sliders[axis_key][1].configure(text=f"{val}°")
            self.update_telemetry_card(axis_key, val)
        self.update_kinematic_previews()

    def apply_preset(self, preset_name):
        if preset_name not in config.JOINT_PRESETS:
            return
        b, s, e, w, wr, wy, g = config.JOINT_PRESETS[preset_name]
        self.joint_angles.update({
            "BASE": b,
            "SHOULDER": s,
            "ELBOW": e,
            "WRIST": w,
            "WRIST_ROLL": wr,
            "WRIST_YAW": wy,
            "GRIPPER": g,
        })
        self.sync_all_joint_views()
        cmd = self.build_joint_command()
        self.log_message(f"[SYS] Applied preset '{preset_name}' ({self.dof_mode}): {cmd}")
        if self.is_connected:
            self.send_command(cmd)

    def emergency_stop(self):
        self.log_message("[ERR] EMERGENCY STOP triggered!")
        self.send_command(config.CMD_RESET)

    # --- Manual Joint Callbacks ---
    def move_single_axis(self, axis, value):
        """Move a single motor - sends all active values"""
        self.joint_angles[axis] = int(round(float(value)))
        self.send_command(self.build_joint_command())

    def move_all_joints(self):
        """Move all motors according to slider values"""
        try:
            cmd = self.build_joint_command()
            self.send_command(cmd)
            self.log_message(f"[SYS] Command sent: {cmd}")
        except Exception as e:
            self.log_message(f"[ERR] Move All: {e}")

    def move_to_zero(self):
        """Move all motors to home position"""
        self.log_message("[SYS] Moving to home position...")
        self.apply_preset("Home")

    # ========================================================================
    #                       CONNECTION & CAMERA LOGIC
    # ========================================================================
    def refresh_ports(self):
        ports = [port.device for port in serial.tools.list_ports.comports()]
        if not ports:
            ports = ["No Ports Found"]
        self.port_option_menu.configure(values=ports)
        self.port_option_menu.set(ports[0])

    def scan_cameras(self):
        if not self.brain.cv2:
            import cv2
            self.cv2 = cv2
        else:
            self.cv2 = self.brain.cv2

        available_cams = []
        for i in range(6):
            cap = self.cv2.VideoCapture(i)
            if cap.isOpened():
                available_cams.append(f"Camera {i}")
                cap.release()

        if not available_cams:
            available_cams = ["No Cameras"]
            self.hdr_cam_dot.configure(text_color=config.COLOR_TEXT_DIM)
            self.hdr_cam_lbl.configure(text="NO CAM")
        else:
            self.hdr_cam_dot.configure(text_color=config.COLOR_SUCCESS)
            self.hdr_cam_lbl.configure(text=available_cams[0].upper())

        self.cam_option_menu.configure(values=available_cams)
        self.cam_option_menu.set(available_cams[0])

    def on_cam_selection_change(self, choice):
        self.log_message(f"[VIS] Switching to {choice}...")
        try:
            idx = int(choice.split(" ")[1])
            self.vision_thread.set_camera(idx)
            self.hdr_cam_dot.configure(text_color=config.COLOR_SUCCESS)
            self.hdr_cam_lbl.configure(text=choice.upper())
        except Exception:
            pass

    def on_mode_change(self, mode):
        self.connection_mode = mode
        if mode == "SERIAL":
            self.wifi_frame.pack_forget()
            self.serial_frame.pack(fill="x", padx=12, pady=(0, 6), before=self.connect_btn)
        else:
            self.serial_frame.pack_forget()
            self.wifi_frame.pack(fill="x", padx=12, pady=(0, 6), before=self.connect_btn)

    def toggle_connection(self):
        if not self.is_connected:
            if self.connection_mode == "SERIAL":
                port = self.port_option_menu.get()
                baud = self.baud_option_menu.get()
                if port == "No Ports Found":
                    self.log_message("[ERR] No port selected.")
                    return
                self.stop_event.clear()
                self.serial_thread = SerialThread(port, int(baud), self.command_queue, self.response_queue, self.stop_event)
                self.serial_thread.start()
                self.is_connected = True
                self.log_message(f"[SYS] Serial connected: {port}")
                self.hdr_conn_dot.configure(text_color=config.COLOR_SUCCESS)
                self.hdr_conn_lbl.configure(text="SERIAL OK")
            else:
                try:
                    ip = self.ip_entry.get()
                    port = int(self.port_entry.get())
                    self.wifi_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.wifi_socket.settimeout(5)
                    self.wifi_socket.connect((ip, port))
                    self.wifi_socket.settimeout(None)
                    self.is_connected = True
                    self.log_message(f"[SYS] WiFi connected: {ip}:{port}")
                    self.hdr_conn_dot.configure(text_color=config.COLOR_SUCCESS)
                    self.hdr_conn_lbl.configure(text=f"WIFI {ip}")
                    threading.Thread(target=self.wifi_receive_loop, daemon=True).start()
                except Exception as e:
                    self.log_message(f"[ERR] WiFi connection error: {e}")
                    return

            self.connect_btn.configure(text="DISCONNECT", fg_color=config.COLOR_DANGER, hover_color=config.COLOR_DANGER_HOVER)
            self.mode_selector.configure(state="disabled")
        else:
            if self.connection_mode == "SERIAL":
                self.stop_event.set()
                if self.serial_thread:
                    self.serial_thread.join(timeout=1.0)
            else:
                if self.wifi_socket:
                    try:
                        self.wifi_socket.close()
                    except Exception:
                        pass
                    self.wifi_socket = None

            self.is_connected = False
            self.connect_btn.configure(text="CONNECT CONTROLLER", fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER)
            self.mode_selector.configure(state="normal")
            self.hdr_conn_dot.configure(text_color=config.COLOR_TEXT_DIM)
            self.hdr_conn_lbl.configure(text="OFFLINE")
            self.log_message("[SYS] Disconnected.")

    def wifi_receive_loop(self):
        while self.is_connected and self.wifi_socket:
            try:
                data = self.wifi_socket.recv(1024)
                if data:
                    msg = data.decode("utf-8").strip()
                    if msg:
                        self.response_queue.put(f"[RX] {msg}\n")
            except Exception:
                break

    def send_command(self, cmd):
        if not self.is_connected:
            self.log_message("[ERR] Not connected.")
            return

        if self.connection_mode == "SERIAL":
            self.command_queue.put(cmd)
        else:
            try:
                if self.wifi_socket:
                    if not cmd.endswith("\n"):
                        cmd += "\n"
                    self.wifi_socket.send(cmd.encode("utf-8"))
                    self.log_message(f"[TX] {cmd.strip()}")
            except Exception as e:
                self.log_message(f"[ERR] WiFi send error: {e}")

    # ========================================================================
    #                           TERMINAL LOGGING
    # ========================================================================
    def _classify_tag(self, message):
        if message.startswith("[TX]"):
            return "tx"
        if message.startswith("[RX]"):
            return "rx"
        if message.startswith("[ERR]"):
            return "err"
        if message.startswith("[AI]") or message.startswith("[GEMINI]") or message.startswith("[LAVOOK]"):
            return "ai"
        if message.startswith("[VIS]"):
            return "vis"
        if message.startswith("[NAV]"):
            return "nav"
        return "sys"

    def _matches_filter(self, tag, flt):
        if flt == "ALL":
            return True
        if flt == "TX/RX":
            return tag in ("tx", "rx")
        if flt == "AI":
            return tag == "ai"
        if flt == "ERR":
            return tag == "err"
        return True

    def log_message(self, message):
        ts = datetime.now().strftime("%H:%M:%S")
        tag = self._classify_tag(message)
        self.log_entries.append((ts, message, tag))
        if len(self.log_entries) > 500:
            self.log_entries = self.log_entries[-500:]

        if self._matches_filter(tag, self.active_log_filter):
            self.log_textbox.configure(state="normal")
            self.log_textbox._textbox.insert("end", f"[{ts}] ", "time")
            self.log_textbox._textbox.insert("end", message + "\n", tag)
            self.log_textbox.see("end")
            self.log_textbox.configure(state="disabled")

    def set_log_filter(self, flt):
        self.active_log_filter = flt
        for name, btn in self.filter_buttons.items():
            active = name == flt
            btn.configure(
                fg_color=config.COLOR_ACCENT_MUTED if active else config.COLOR_INPUT,
                border_color=config.COLOR_ACCENT if active else config.COLOR_BORDER,
                text_color=config.COLOR_TEXT if active else config.COLOR_TEXT_SUB,
            )

        self.log_textbox.configure(state="normal")
        self.log_textbox.delete("1.0", "end")
        for ts, msg, tag in self.log_entries:
            if self._matches_filter(tag, flt):
                self.log_textbox._textbox.insert("end", f"[{ts}] ", "time")
                self.log_textbox._textbox.insert("end", msg + "\n", tag)
        self.log_textbox.see("end")
        self.log_textbox.configure(state="disabled")

    def clear_terminal(self):
        self.log_entries.clear()
        self.log_textbox.configure(state="normal")
        self.log_textbox.delete("1.0", "end")
        self.log_textbox.configure(state="disabled")

    def check_response_queue(self):
        try:
            while True:
                msg = self.response_queue.get_nowait()
                self.log_message(msg.strip())
        except queue.Empty:
            pass
        self.after(100, self.check_response_queue)

    # ========================================================================
    #                             VISION LOGIC
    # ========================================================================
    def _update_vision_hud(self):
        res_txt = self.res_option_menu.get().split(" ")[0].replace("x", "×")
        bbox_txt = "ON" if self.show_bboxes else "OFF"
        self.vis_hud_info.configure(text=f"RES: {res_txt}   |   CONF: {self.conf_threshold:.2f}   |   BBOX: {bbox_txt}")

    def toggle_bboxes(self):
        self.show_bboxes = bool(self.bbox_switch.get())
        if self.vision_thread:
            self.vision_thread.set_bboxes(self.show_bboxes)
        self._update_vision_hud()

    def update_conf_threshold(self, value):
        self.conf_threshold = float(value)
        self.conf_label.configure(text=f"Confidence: {self.conf_threshold:.2f}")
        if self.vision_thread:
            self.vision_thread.set_conf(self.conf_threshold)
        self._update_vision_hud()

    def update_resolution(self, choice):
        try:
            res_val = choice.split(" ")[0]
            w = int(res_val.split("x")[0])
            h = int(res_val.split("x")[1])
            if self.vision_thread:
                self.vision_thread.set_resolution(w, h)
            self._update_vision_hud()
        except Exception:
            pass

    def update_vision_feed(self):
        if self.tab_view.get() == "VISION FEED":
            try:
                if not self.vision_queue.empty():
                    img = self.vision_queue.get_nowait()
                    while not self.vision_queue.empty():
                        img = self.vision_queue.get_nowait()

                    avail_h = max(self.video_label.winfo_height() - 16, 420)
                    avail_w = max(self.video_label.winfo_width() - 16, 560)
                    aspect = img.width / max(img.height, 1)

                    target_h = avail_h
                    target_w = int(target_h * aspect)
                    if target_w > avail_w:
                        target_w = avail_w
                        target_h = int(target_w / aspect)

                    img_resized = img.resize((max(1, target_w), max(1, target_h)), Image.Resampling.LANCZOS)
                    ctk_img = ctk.CTkImage(light_image=img_resized, dark_image=img_resized, size=(target_w, target_h))
                    self.video_label.configure(image=ctk_img, text="")
            except queue.Empty:
                pass

        self.after(30, self.update_vision_feed)

    # ========================================================================
    #                              AI & ROUTINES
    # ========================================================================
    def start_ai_thread(self):
        if self.is_running_ai:
            self.log_message("[AI] Sequence already active.")
            return
        threading.Thread(target=self.run_autonomous_cycle, daemon=True).start()

    def run_quick_command(self, text):
        if self.is_running_ai:
            self.log_message("[AI] System busy.")
            return
        threading.Thread(target=self.run_text_cycle, args=(text,), daemon=True).start()

    def process_text_command(self):
        text = self.command_entry.get()
        if not text.strip():
            return
        self.command_entry.delete(0, "end")
        if self.is_running_ai:
            self.log_message("[AI] System busy.")
            return
        threading.Thread(target=self.run_text_cycle, args=(text,), daemon=True).start()

    def run_text_cycle(self, text):
        self.is_running_ai = True
        self.update_ai_status("PROCESSING...", config.COLOR_INFO)
        self.last_cmd_label.configure(text=f"Last command: \"{text}\"")
        self.log_message(f"[USER] {text}")

        special_cmd = self.brain.parse_special_command(text)
        if special_cmd:
            if special_cmd == "dance":
                self.log_message("[SYS] Dance routine started.")
                self.perform_dance()
            elif special_cmd == "wave":
                self.log_message("[SYS] Wave routine started.")
                self.perform_wave()
            elif special_cmd == "home":
                self.log_message("[SYS] Home routine started.")
                self.go_home()
            self.reset_ai_ui()
            return

        joint_cmd = self.brain.parse_joint_command(text)
        if joint_cmd:
            joint_name, angle = joint_cmd
            self.log_message(f"[SYS] Joint command detected: {joint_name} -> {angle}°")
            self.move_joint_to_angle(joint_name, angle)
            self.reset_ai_ui()
            return

        tasks = self.brain.process_with_gemini(text)
        self.execute_tasks(tasks)

    def move_joint_to_angle(self, joint_name, angle):
        try:
            if joint_name in self.joint_angles:
                self.joint_angles[joint_name] = int(angle)
                self.after(0, self.sync_all_joint_views)

            cmd = self.build_joint_command()
            self.send_command(cmd)
            self.log_message(f"[TX] {cmd}")

            try:
                os.system(f'say "{joint_name} {angle} degrees" &')
            except Exception:
                pass
        except Exception as e:
            self.log_message(f"[ERR] Joint movement: {e}")

    def perform_dance(self):
        self.log_message("[SYS] Dance starting...")
        a = dict(self.joint_angles)
        start_time = time.time()
        move_direction = 1

        try:
            while time.time() - start_time < 5:
                offset = 30 * move_direction
                temp = dict(a)
                temp["BASE"] = max(0, min(180, a["BASE"] + offset))
                temp["SHOULDER"] = max(0, min(180, a["SHOULDER"] + offset))
                temp["ELBOW"] = max(0, min(180, a["ELBOW"] + offset))
                temp["WRIST"] = max(0, min(180, a["WRIST"] + offset))
                temp["WRIST_ROLL"] = max(0, min(180, a["WRIST_ROLL"] + offset))

                cmd = self.build_joint_command(temp)
                self.send_command(cmd)
                self.log_message(f"[TX] {cmd}")
                move_direction *= -1
                time.sleep(0.5)

            cmd = self.build_joint_command(a)
            self.send_command(cmd)
            self.log_message("[SYS] Dance finished.")
            try:
                os.system('say "Dance finished!" &')
            except Exception:
                pass
        except Exception as e:
            self.log_message(f"[ERR] Dance error: {e}")

    def perform_wave(self):
        self.log_message("[SYS] Waving...")
        a = dict(self.joint_angles)
        try:
            for _ in range(3):
                up = dict(a)
                up["WRIST"] = min(180, a["WRIST"] + 40)
                self.send_command(self.build_joint_command(up))
                time.sleep(0.3)

                down = dict(a)
                down["WRIST"] = max(0, a["WRIST"] - 40)
                self.send_command(self.build_joint_command(down))
                time.sleep(0.3)

            self.send_command(self.build_joint_command(a))
            self.log_message("[SYS] Wave complete.")
            try:
                os.system('say "Hello!" &')
            except Exception:
                pass
        except Exception as e:
            self.log_message(f"[ERR] Wave error: {e}")

    def go_home(self):
        self.log_message("[SYS] Going home...")
        try:
            self.joint_angles.update({
                "BASE": 90,
                "SHOULDER": 90,
                "ELBOW": 90,
                "WRIST": 90,
                "WRIST_ROLL": 90,
                "WRIST_YAW": 90,
                "GRIPPER": 90,
            })
            self.after(0, self.sync_all_joint_views)
            cmd = self.build_joint_command()
            self.send_command(cmd)
            self.log_message(f"[TX] {cmd}")
            self.log_message("[SYS] Home reached.")
            try:
                os.system('say "Home position" &')
            except Exception:
                pass
        except Exception as e:
            self.log_message(f"[ERR] Home error: {e}")

    def update_ai_status(self, text, color):
        self.ai_status_label.configure(text=text, text_color=color)
        self.ai_status_dot.configure(text_color=color)
        short = text.replace("SYSTEM ", "").replace("...", "")
        self.hdr_ai_lbl.configure(text=short, text_color=color)
        self.hdr_ai_dot.configure(text_color=color)

    def run_autonomous_cycle(self):
        self.is_running_ai = True
        self.update_ai_status("LISTENING...", config.COLOR_ACCENT)

        text = self.brain.listen_for_command()
        if not text:
            self.log_message("[AI] Audio input unclear.")
            self.reset_ai_ui()
            return

        self.last_cmd_label.configure(text=f"Last command: \"{text}\"")
        self.log_message(f"[USER] {text}")
        self.update_ai_status("PROCESSING...", config.COLOR_INFO)

        joint_cmd = self.brain.parse_joint_command(text)
        if joint_cmd:
            joint_name, angle = joint_cmd
            self.log_message(f"[SYS] Joint command detected: {joint_name} -> {angle}°")
            self.move_joint_to_angle(joint_name, angle)
            self.reset_ai_ui()
            return

        tasks = self.brain.process_with_gemini(text)
        self.execute_tasks(tasks)

    def reset_ai_ui(self):
        self.update_ai_status("SYSTEM IDLE", config.COLOR_TEXT_SUB)
        self.is_running_ai = False
        self.start_ai_btn.configure(
            text="LISTEN  (VOICE)",
            fg_color=config.COLOR_ACCENT_MUTED,
            hover_color=config.COLOR_ACCENT,
        )

    def execute_tasks(self, tasks):
        self.update_ai_status("EXECUTING...", config.COLOR_WARNING)

        for task in tasks:
            task_type = task.get("task")

            if task_type == "chat":
                message = task.get("message", "")
                self.log_message(f"[LAVOOK]: {message}")
                try:
                    clean_msg = message.replace('"', "").replace("'", "")
                    os.system(f'say -v Yelda "{clean_msg}" &')
                except Exception:
                    pass

            elif task_type == "find_object":
                obj_name = task.get("param")
                self.log_message(f"[VIS] Scanning for {obj_name}...")
                center, msg = self.brain.find_object_center(obj_name)
                self.log_message(f"[VIS] {msg}")

                if center:
                    x_mm, y_mm = self.brain.pixel_to_mm(center[0], center[1])
                    self.log_message(f"[NAV] Target: X{x_mm:.1f} Y{y_mm:.1f}")
                    self.brain.calculate_joint_angles(x_mm, y_mm, 100)
                    gcode = f"G1 X{x_mm:.1f} Y{y_mm:.1f} Z100 F1000"
                    self.send_command(gcode)

            elif task_type == "pick_up":
                self.send_command("M3 S1000")
                time.sleep(1)

            elif task_type == "drop_off":
                self.send_command("M5")
                time.sleep(1)

            elif task_type == "home":
                self.send_command("$H")

            time.sleep(1)

        self.reset_ai_ui()

    def on_closing(self):
        if self.is_connected:
            self.stop_event.set()
            if self.serial_thread:
                self.serial_thread.join(timeout=1.0)
        if self.brain.cap:
            self.brain.cap.release()
        self.destroy()
        sys.exit()
