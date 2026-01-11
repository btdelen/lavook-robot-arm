import customtkinter as ctk
import serial.tools.list_ports
import threading
import queue
import sys
import os
import time
import socket
from PIL import Image

import config
from brain import LAVOOKBrain
from comms import SerialThread
from vision import VisionThread

class RobotControllerApp(ctk.CTk):
    def __init__(self):
        self.cv2 = None # Lazy load cv2
        super().__init__()

        self.title(config.APP_TITLE)
        self.geometry(config.APP_GEOMETRY)
        self.configure(fg_color=config.COLOR_BG)
        
        self.brain = LAVOOKBrain(config.GEMINI_API_KEY)
        
        self.serial_thread = None
        self.stop_event = threading.Event()
        self.command_queue = queue.Queue()
        self.response_queue = queue.Queue()
        self.vision_queue = queue.Queue() # New Queue for Vision
        
        # Initialize Vision Thread
        self.vision_thread = VisionThread(self.brain, self.vision_queue)
        self.vision_thread.start()
        self.brain.vision_thread = self.vision_thread # Link back for find_object_center
        
        self.is_connected = False
        self.is_running_ai = False
        self.cancel_listening = False 
        self.show_bboxes = True
        self.conf_threshold = 0.60
        
        # WiFi Connection
        self.connection_mode = "SERIAL"  # "SERIAL" or "WIFI"
        self.wifi_socket = None
        self.wifi_ip = "192.168.1.100"  # Default IP
        self.wifi_port = 8080
        
        # Grid Layout
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=1)

        self.create_sidebar()
        self.create_main_tabs()
        self.create_bottom_panel()
        
        self.check_response_queue()
        self.update_vision_feed()
        
        # Start Background Loading
        self.after(100, self.start_background_loading)
        
        # Initial Layout
        self.on_tab_change()

    def start_background_loading(self):
        threading.Thread(target=self.brain.load_models, args=(self.log_message,), daemon=True).start()

    def create_sidebar(self):
        self.sidebar_frame = ctk.CTkFrame(self, width=250, corner_radius=0, fg_color="#222222", border_width=0)
        self.sidebar_frame.grid(row=0, column=0, rowspan=2, sticky="nsew")
        self.sidebar_frame.grid_rowconfigure(7, weight=1)

        # Header
        self.logo_label = ctk.CTkLabel(self.sidebar_frame, text="L.A.V.O.O.K.", font=("Orbitron", 28, "bold"), text_color=config.COLOR_ACCENT)
        self.logo_label.grid(row=0, column=0, padx=20, pady=(30, 5))
        
        self.subtitle_label = ctk.CTkLabel(self.sidebar_frame, text="L.A.V.O.O.K. CONTROL", font=("Roboto", 10), text_color=config.COLOR_TEXT_SUB)
        self.subtitle_label.grid(row=1, column=0, padx=20, pady=(0, 30))

        # Connection Section
        self.conn_frame = ctk.CTkFrame(self.sidebar_frame, fg_color="#333333", corner_radius=10)
        self.conn_frame.grid(row=2, column=0, padx=15, pady=10, sticky="ew")

        # Connection Mode Selector (Serial / WiFi)
        self.mode_label = ctk.CTkLabel(self.conn_frame, text="CONNECTION MODE", font=("Roboto", 12, "bold"), text_color="white")
        self.mode_label.pack(pady=(15, 5), padx=10, anchor="w")
        
        self.mode_selector = ctk.CTkSegmentedButton(self.conn_frame, values=["SERIAL", "WIFI"], command=self.on_mode_change)
        self.mode_selector.set("SERIAL")
        self.mode_selector.pack(pady=5, padx=10, fill="x")

        # Serial Connection Frame
        self.serial_frame = ctk.CTkFrame(self.conn_frame, fg_color="transparent")
        self.serial_frame.pack(pady=5, padx=10, fill="x")
        
        self.port_label = ctk.CTkLabel(self.serial_frame, text="SERIAL PORT", font=("Roboto", 10, "bold"), text_color="white")
        self.port_label.pack(pady=(5, 2), anchor="w")

        self.port_option_menu = ctk.CTkComboBox(self.serial_frame, values=["Scanning..."], fg_color="#444444", button_color="#555555", text_color="white", border_color="#444444")
        self.port_option_menu.pack(pady=2, fill="x")

        self.baud_label = ctk.CTkLabel(self.serial_frame, text="BAUD RATE", font=("Roboto", 10, "bold"), text_color="white")
        self.baud_label.pack(pady=(5, 2), anchor="w")

        self.baud_option_menu = ctk.CTkComboBox(self.serial_frame, values=["9600", "115200", "250000"], fg_color="#444444", button_color="#555555", text_color="white", border_color="#444444")
        self.baud_option_menu.pack(pady=2, fill="x")
        self.baud_option_menu.set("115200")

        # WiFi Connection Frame (Hidden by default)
        self.wifi_frame = ctk.CTkFrame(self.conn_frame, fg_color="transparent")
        # Don't pack initially - hidden
        
        self.ip_label = ctk.CTkLabel(self.wifi_frame, text="ESP32 IP ADDRESS", font=("Roboto", 10, "bold"), text_color="white")
        self.ip_label.pack(pady=(5, 2), anchor="w")
        
        self.ip_entry = ctk.CTkEntry(self.wifi_frame, placeholder_text="192.168.1.100", fg_color="#444444", text_color="white", border_color="#444444")
        self.ip_entry.pack(pady=2, fill="x")
        self.ip_entry.insert(0, "192.168.1.100")
        
        self.port_num_label = ctk.CTkLabel(self.wifi_frame, text="PORT", font=("Roboto", 10, "bold"), text_color="white")
        self.port_num_label.pack(pady=(5, 2), anchor="w")
        
        self.port_entry = ctk.CTkEntry(self.wifi_frame, placeholder_text="8080", fg_color="#444444", text_color="white", border_color="#444444")
        self.port_entry.pack(pady=2, fill="x")
        self.port_entry.insert(0, "8080")

        # Camera Selection Section
        # Camera Selection Section
        self.cam_label = ctk.CTkLabel(self.conn_frame, text="CAMERA INPUT", font=("Roboto", 12, "bold"), text_color="white")
        self.cam_label.pack(pady=(15, 5), padx=10, anchor="w")

        self.cam_frame = ctk.CTkFrame(self.conn_frame, fg_color="transparent")
        self.cam_frame.pack(pady=5, padx=10, fill="x")

        self.cam_option_menu = ctk.CTkComboBox(self.cam_frame, values=["Scanning..."], fg_color="#444444", button_color="#555555", text_color="white", border_color="#444444", width=150, command=self.on_cam_selection_change)
        self.cam_option_menu.pack(side="left", fill="x", expand=True)
        
        self.refresh_cam_btn = ctk.CTkButton(self.cam_frame, text="↻", width=30, fg_color="#444444", hover_color="#555555", command=self.scan_cameras)
        self.refresh_cam_btn.pack(side="right", padx=(5, 0))

        self.connect_btn = ctk.CTkButton(self.conn_frame, text="CONNECT", height=40, fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER, font=("Roboto", 12, "bold"), text_color="black", command=self.toggle_connection)
        self.connect_btn.pack(pady=(20, 15), padx=10, fill="x")
        
        # Initial Scan
        self.after(500, self.scan_cameras)

        # --- SIDEBAR CONTROLS (Moved from Control Tab) ---
        
        # Listen Button
        self.start_ai_btn = ctk.CTkButton(self.conn_frame, text="LISTEN (VOICE COMMAND)", height=50, fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER, font=("Orbitron", 14, "bold"), text_color="black", command=self.start_ai_thread)
        self.start_ai_btn.pack(pady=(10, 10), padx=10, fill="x")

        # Text Input
        self.input_frame = ctk.CTkFrame(self.conn_frame, fg_color="transparent")
        self.input_frame.pack(pady=(0, 10), padx=10, fill="x")
        
        self.command_entry = ctk.CTkEntry(self.input_frame, placeholder_text="Type command...", height=35, font=("Roboto", 12))
        self.command_entry.pack(side="left", fill="x", expand=True, padx=(0, 5))
        self.command_entry.bind("<Return>", lambda event: self.process_text_command())

        self.send_btn = ctk.CTkButton(self.input_frame, text=">", height=35, width=40, fg_color="#333333", hover_color="#444444", border_width=1, border_color=config.COLOR_ACCENT, text_color=config.COLOR_ACCENT, command=self.process_text_command)
        self.send_btn.pack(side="right")

        self.refresh_ports()

    def create_main_tabs(self):
        self.tab_view = ctk.CTkTabview(self, fg_color="#222222", corner_radius=10, border_width=2, border_color=config.COLOR_BORDER, command=self.on_tab_change)
        self.tab_view.grid(row=0, column=1, sticky="nsew", padx=15, pady=15)
        
        self.tab_ctrl = self.tab_view.add("CONTROL CENTER")
        self.tab_vis = self.tab_view.add("VISION FEED")
        self.tab_manual = self.tab_view.add("MANUAL JOINTS")
        self.setup_control_tab()
        self.setup_vision_tab()
        self.setup_manual_tab()

    def setup_control_tab(self):
        self.tab_ctrl.grid_columnconfigure((0, 1, 2), weight=1)
        
        # Status Badge
        self.status_frame = ctk.CTkFrame(self.tab_ctrl, height=40, corner_radius=20, fg_color="#333333")
        self.status_frame.grid(row=0, column=0, columnspan=3, pady=(40, 40))
        
        self.ai_status_dot = ctk.CTkLabel(self.status_frame, text="●", font=("Arial", 20), text_color="gray")
        self.ai_status_dot.pack(side="left", padx=(20, 10))
        
        self.ai_status_label = ctk.CTkLabel(self.status_frame, text="SYSTEM IDLE", font=("Roboto Mono", 14, "bold"), text_color="gray")
        self.ai_status_label.pack(side="left", padx=(0, 20))

        # Manual Controls
        self.control_label = ctk.CTkLabel(self.tab_ctrl, text="MANUAL OVERRIDE", font=config.FONT_SUBHEADER, text_color=config.COLOR_TEXT_SUB)
        self.control_label.grid(row=1, column=0, columnspan=3, pady=(40, 20))

        self.pause_btn = ctk.CTkButton(self.tab_ctrl, text="PAUSE", height=50, fg_color="#333333", hover_color="#444444", border_width=1, border_color=config.COLOR_WARNING, text_color=config.COLOR_WARNING, command=lambda: self.send_command(config.CMD_HOLD))
        self.pause_btn.grid(row=2, column=0, sticky="ew", padx=(60, 10), pady=10)

        self.resume_btn = ctk.CTkButton(self.tab_ctrl, text="RESUME", height=50, fg_color="#333333", hover_color="#444444", border_width=1, border_color=config.COLOR_SUCCESS, text_color=config.COLOR_SUCCESS, command=lambda: self.send_command(config.CMD_RESUME))
        self.resume_btn.grid(row=2, column=1, sticky="ew", padx=10, pady=10)

        self.home_btn = ctk.CTkButton(self.tab_ctrl, text="HOME ($H)", height=50, fg_color="#333333", hover_color="#444444", border_width=1, border_color=config.COLOR_ACCENT, text_color=config.COLOR_ACCENT, command=lambda: self.send_command(config.CMD_HOME))
        self.home_btn.grid(row=2, column=2, sticky="ew", padx=(10, 60), pady=10)

        self.stop_btn = ctk.CTkButton(self.tab_ctrl, text="EMERGENCY STOP", height=60, fg_color=config.COLOR_DANGER, hover_color="#D50000", font=("Roboto", 16, "bold"), text_color="white", command=lambda: self.send_command(config.CMD_RESET))
        self.stop_btn.grid(row=3, column=0, columnspan=3, sticky="ew", padx=60, pady=40)

    def setup_vision_tab(self):
        self.tab_vis.grid_columnconfigure(0, weight=1)
        self.tab_vis.grid_rowconfigure(0, weight=1) # Camera Feed (Maximized)
        self.tab_vis.grid_rowconfigure(1, weight=0) # Controls

        # Camera Feed
        self.video_label = ctk.CTkLabel(self.tab_vis, text="Initializing Camera...", fg_color="black", corner_radius=10)
        self.video_label.grid(row=0, column=0, sticky="nsew", padx=10, pady=10)

        # Controls Frame
        self.vis_controls = ctk.CTkFrame(self.tab_vis, fg_color="transparent")
        self.vis_controls.grid(row=1, column=0, pady=10, sticky="ew")

        self.bbox_switch = ctk.CTkSwitch(self.vis_controls, text="Show Bounding Boxes", command=self.toggle_bboxes, onvalue=True, offvalue=False, progress_color=config.COLOR_ACCENT)
        self.bbox_switch.select()
        self.bbox_switch.pack(side="left", padx=20)

        self.conf_label = ctk.CTkLabel(self.vis_controls, text="Confidence: 0.60")
        self.conf_label.pack(side="left", padx=(20, 5))
        
        self.conf_slider = ctk.CTkSlider(self.vis_controls, from_=0.1, to=1.0, number_of_steps=90, command=self.update_conf_threshold)
        self.conf_slider.set(0.60)
        self.conf_slider.pack(side="left", padx=5)

        self.res_label = ctk.CTkLabel(self.vis_controls, text="Resolution:")
        self.res_label.pack(side="left", padx=(20, 5))

        self.res_option_menu = ctk.CTkComboBox(self.vis_controls, values=["640x480 (Fast)", "800x600 (Balanced)", "1280x720 (HD/Slow)"], width=150, command=self.update_resolution)
        self.res_option_menu.set("640x480 (Fast)")
        self.res_option_menu.pack(side="left", padx=5)

    def setup_manual_tab(self):
        self.tab_manual.grid_columnconfigure(0, weight=1)
        self.tab_manual.grid_rowconfigure(0, weight=1)
        self.tab_manual.grid_rowconfigure(1, weight=0)
        
        # Scrollable frame for sliders
        self.manual_frame = ctk.CTkScrollableFrame(self.tab_manual, fg_color="transparent")
        self.manual_frame.grid(row=0, column=0, sticky="nsew", padx=10, pady=10)
        
        self.sliders = {} # Store slider references

        # Helper to create slider rows
        def create_slider_row(parent, label_text, axis_key, from_=0, to=180, default=90):
            frame = ctk.CTkFrame(parent, fg_color="#333333")
            frame.pack(fill="x", pady=5, padx=5)
            
            lbl = ctk.CTkLabel(frame, text=f"{label_text}: {default}°", width=120, anchor="w", font=("Roboto", 12, "bold"))
            lbl.pack(side="left", padx=10, pady=10)
            
            # Slider only updates label
            slider = ctk.CTkSlider(frame, from_=from_, to=to, number_of_steps=to-from_, command=lambda v: lbl.configure(text=f"{label_text}: {int(v)}°"))
            slider.set(default)
            slider.pack(side="left", fill="x", expand=True, padx=10, pady=10)
            
            # GO Button
            btn = ctk.CTkButton(frame, text="GO", width=60, fg_color=config.COLOR_ACCENT, text_color="black", hover_color=config.COLOR_ACCENT_HOVER, command=lambda: self.move_single_axis(axis_key, slider.get()))
            btn.pack(side="right", padx=10)

            self.sliders[axis_key] = (slider, lbl, label_text)
            return slider

        # 4-Axis KUKA Robot + Gripper (5 Motors Total)
        create_slider_row(self.manual_frame, "Base", "BASE", 0, 180, 90)
        create_slider_row(self.manual_frame, "Shoulder", "SHOULDER", 0, 180, 90)
        create_slider_row(self.manual_frame, "Elbow", "ELBOW", 0, 180, 90)
        create_slider_row(self.manual_frame, "Wrist", "WRIST", 0, 180, 90)
        
        # Gripper (0-180 degrees)
        frame_g = ctk.CTkFrame(self.manual_frame, fg_color="#333333", border_color=config.COLOR_ACCENT, border_width=1)
        frame_g.pack(fill="x", pady=15, padx=5)
        
        lbl_g = ctk.CTkLabel(frame_g, text="Gripper: 0°", width=120, anchor="w", font=("Roboto", 12, "bold"), text_color=config.COLOR_ACCENT)
        lbl_g.pack(side="left", padx=10, pady=10)
        
        slider_g = ctk.CTkSlider(frame_g, from_=0, to=180, number_of_steps=180, progress_color=config.COLOR_ACCENT, command=lambda v: lbl_g.configure(text=f"Gripper: {int(v)}°"))
        slider_g.set(0)
        slider_g.pack(side="left", fill="x", expand=True, padx=10, pady=10)
        
        btn_g = ctk.CTkButton(frame_g, text="GO", width=60, fg_color=config.COLOR_ACCENT, text_color="black", hover_color=config.COLOR_ACCENT_HOVER, command=lambda: self.move_single_axis("GRIPPER", slider_g.get()))
        btn_g.pack(side="right", padx=10)
        
        self.sliders["GRIPPER"] = (slider_g, lbl_g, "Gripper")

        # --- Bottom Buttons ---
        btn_frame = ctk.CTkFrame(self.tab_manual, fg_color="transparent")
        btn_frame.grid(row=1, column=0, sticky="ew", padx=10, pady=10)

        self.zero_btn = ctk.CTkButton(btn_frame, text="HOME POSITION", height=40, fg_color=config.COLOR_WARNING, hover_color="#FDD835", text_color="black", font=("Roboto", 12, "bold"), command=self.move_to_zero)
        self.zero_btn.pack(side="left", expand=True, fill="x", padx=(0, 5))

        self.move_all_btn = ctk.CTkButton(btn_frame, text="MOVE ALL MOTORS", height=40, fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER, text_color="black", font=("Roboto", 14, "bold"), command=self.move_all_joints)
        self.move_all_btn.pack(side="right", expand=True, fill="x", padx=(5, 0))

    # --- Manual Joint Callbacks ---
    def move_single_axis(self, axis, value):
        """Move a single motor - sends all values"""
        # Get slider values
        base = int(self.sliders["BASE"][0].get())
        shoulder = int(self.sliders["SHOULDER"][0].get())
        elbow = int(self.sliders["ELBOW"][0].get())
        wrist = int(self.sliders["WRIST"][0].get())
        gripper = int(self.sliders["GRIPPER"][0].get())
        
        # Build and send command
        cmd = f"{base},{shoulder},{elbow},{wrist},{gripper}"
        self.send_command(cmd)

    def move_all_joints(self):
        """Move all motors according to slider values"""
        try:
            base = int(self.sliders["BASE"][0].get())
            shoulder = int(self.sliders["SHOULDER"][0].get())
            elbow = int(self.sliders["ELBOW"][0].get())
            wrist = int(self.sliders["WRIST"][0].get())
            gripper = int(self.sliders["GRIPPER"][0].get())
            
            # Format: "Base,Shoulder,Elbow,Wrist,Gripper"
            cmd = f"{base},{shoulder},{elbow},{wrist},{gripper}"
            self.send_command(cmd)
            self.log_message(f"[SYS] Command sent: {cmd}")
            
        except Exception as e:
            self.log_message(f"[ERR] Move All: {e}")

    def move_to_zero(self):
        """Move all motors to home position"""
        self.log_message("[SYS] Moving to home position...")
        
        # Home position values
        home_base = 90
        home_shoulder = 150
        home_elbow = 120
        home_wrist = 60
        home_gripper = 0
        
        # Send command
        self.send_command(f"{home_base},{home_shoulder},{home_elbow},{home_wrist},{home_gripper}")
        
        # Update sliders
        self.sliders["BASE"][0].set(home_base)
        self.sliders["BASE"][1].configure(text=f"Base: {home_base}°")
        
        self.sliders["SHOULDER"][0].set(home_shoulder)
        self.sliders["SHOULDER"][1].configure(text=f"Shoulder: {home_shoulder}°")
        
        self.sliders["ELBOW"][0].set(home_elbow)
        self.sliders["ELBOW"][1].configure(text=f"Elbow: {home_elbow}°")
        
        self.sliders["WRIST"][0].set(home_wrist)
        self.sliders["WRIST"][1].configure(text=f"Wrist: {home_wrist}°")
        
        self.sliders["GRIPPER"][0].set(home_gripper)
        self.sliders["GRIPPER"][1].configure(text=f"Gripper: {home_gripper}°")

    def create_bottom_panel(self):
        self.log_frame = ctk.CTkFrame(self, height=220, corner_radius=0, fg_color="black", border_width=2, border_color=config.COLOR_BORDER)
        self.log_frame.grid(row=1, column=1, sticky="nsew", padx=15, pady=(0, 15))
        self.log_frame.grid_columnconfigure(0, weight=1)
        self.log_frame.grid_rowconfigure(1, weight=1)

        self.log_header = ctk.CTkLabel(self.log_frame, text="DATA STREAM // TERMINAL", font=("Consolas", 12, "bold"), text_color=config.COLOR_ACCENT, anchor="w")
        self.log_header.grid(row=0, column=0, sticky="w", padx=10, pady=(5, 0))

        # Using underlying Tk Text widget for colors
        self.log_textbox = ctk.CTkTextbox(self.log_frame, font=config.FONT_MONO, fg_color="black", text_color="white", corner_radius=0)
        self.log_textbox.grid(row=1, column=0, sticky="nsew", padx=5, pady=5)
        self.log_textbox.configure(state="disabled")
        
        # Configure Tags for Colors
        self.log_textbox._textbox.tag_config("tx", foreground=config.TERM_COLORS["[TX]"])
        self.log_textbox._textbox.tag_config("rx", foreground=config.TERM_COLORS["[RX]"])
        self.log_textbox._textbox.tag_config("err", foreground=config.TERM_COLORS["[ERR]"])
        self.log_textbox._textbox.tag_config("ai", foreground=config.TERM_COLORS["[AI]"])
        self.log_textbox._textbox.tag_config("vis", foreground=config.TERM_COLORS["[VIS]"])
        self.log_textbox._textbox.tag_config("nav", foreground=config.TERM_COLORS["[NAV]"])
        self.log_textbox._textbox.tag_config("sys", foreground=config.TERM_COLORS["[SYS]"])

        # Footer
        self.footer_frame = ctk.CTkFrame(self.log_frame, fg_color="transparent", height=20)
        self.footer_frame.grid(row=2, column=0, sticky="ew", padx=10, pady=2)
        
        self.credits_label = ctk.CTkLabel(
            self.footer_frame, 
            text="@btdelen", 
            font=("Consolas", 10), 
            text_color="#444444",
            justify="right"
        )
        self.credits_label.pack(side="right")

    def on_tab_change(self):
        # Adaptive Layout Logic
        if self.tab_view.get() == "VISION FEED":
            # Focus Mode: Sidebar Top Left, Logs Bottom Left, Vision Right (Full Height)
            self.sidebar_frame.grid(row=0, column=0, rowspan=1, sticky="nsew")
            self.log_frame.grid(row=1, column=0, sticky="nsew", padx=15, pady=(0, 15))
            self.tab_view.grid(row=0, column=1, rowspan=2, sticky="nsew", padx=15, pady=15)
        else:
            # Normal Mode: Sidebar Left (Full Height), Tabs Top Right, Logs Bottom Right
            self.sidebar_frame.grid(row=0, column=0, rowspan=2, sticky="nsew")
            self.tab_view.grid(row=0, column=1, rowspan=1, sticky="nsew", padx=15, pady=15)
            self.log_frame.grid(row=1, column=1, sticky="nsew", padx=15, pady=(0, 15))

    # --- Logic ---
    def refresh_ports(self):
        ports = [port.device for port in serial.tools.list_ports.comports()]
        if not ports:
            ports = ["No Ports Found"]
        self.port_option_menu.configure(values=ports)
        self.port_option_menu.set(ports[0])

    def scan_cameras(self):
        # Lazy load cv2 here if needed, or assume brain has it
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
            
        self.cam_option_menu.configure(values=available_cams)
        self.cam_option_menu.set(available_cams[0])

    def toggle_camera(self):
        # Deprecated: Camera is always active
        pass

    def on_cam_selection_change(self, choice):
        # Restart with new camera
        self.log_message(f"[VIS] Switching to {choice}...")
        try:
            idx = int(choice.split(" ")[1])
            self.vision_thread.set_camera(idx)
        except:
            pass

    def on_mode_change(self, mode):
        """Serial/WiFi mode change"""
        self.connection_mode = mode
        if mode == "SERIAL":
            self.wifi_frame.pack_forget()
            self.serial_frame.pack(pady=5, padx=10, fill="x")
        else:
            self.serial_frame.pack_forget()
            self.wifi_frame.pack(pady=5, padx=10, fill="x")

    def toggle_connection(self):
        if not self.is_connected:
            if self.connection_mode == "SERIAL":
                # Serial connection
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
            else:
                # WiFi connection
                try:
                    ip = self.ip_entry.get()
                    port = int(self.port_entry.get())
                    self.wifi_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.wifi_socket.settimeout(5)
                    self.wifi_socket.connect((ip, port))
                    self.wifi_socket.settimeout(None)
                    self.is_connected = True
                    self.log_message(f"[SYS] WiFi connected: {ip}:{port}")
                    
                    # Start WiFi receive thread
                    threading.Thread(target=self.wifi_receive_loop, daemon=True).start()
                except Exception as e:
                    self.log_message(f"[ERR] WiFi connection error: {e}")
                    return

            self.connect_btn.configure(text="DISCONNECT", fg_color=config.COLOR_DANGER, hover_color="#D50000")
            self.mode_selector.configure(state="disabled")
        else:
            # Disconnect
            if self.connection_mode == "SERIAL":
                self.stop_event.set()
                if self.serial_thread:
                    self.serial_thread.join(timeout=1.0)
            else:
                if self.wifi_socket:
                    try:
                        self.wifi_socket.close()
                    except:
                        pass
                    self.wifi_socket = None
            
            self.is_connected = False
            self.connect_btn.configure(text="CONNECT", fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER)
            self.mode_selector.configure(state="normal")
            self.log_message("[SYS] Disconnected.")

    def wifi_receive_loop(self):
        """Listen for WiFi responses"""
        while self.is_connected and self.wifi_socket:
            try:
                data = self.wifi_socket.recv(1024)
                if data:
                    msg = data.decode('utf-8').strip()
                    if msg:
                        self.response_queue.put(f"[RX] {msg}\n")
            except:
                break

    def send_command(self, cmd):
        if not self.is_connected:
            self.log_message("[ERR] Not connected.")
            return
            
        if self.connection_mode == "SERIAL":
            self.command_queue.put(cmd)
        else:
            # Send over WiFi
            try:
                if self.wifi_socket:
                    if not cmd.endswith('\n'):
                        cmd += '\n'
                    self.wifi_socket.send(cmd.encode('utf-8'))
                    self.log_message(f"[TX] {cmd.strip()}")
            except Exception as e:
                self.log_message(f"[ERR] WiFi send error: {e}")

    def log_message(self, message):
        self.log_textbox.configure(state="normal")
        
        # Determine Tag
        tag = "sys"
        if message.startswith("[TX]"): tag = "tx"
        elif message.startswith("[RX]"): tag = "rx"
        elif message.startswith("[ERR]"): tag = "err"
        elif message.startswith("[AI]"): tag = "ai"
        elif message.startswith("[VIS]"): tag = "vis"
        elif message.startswith("[NAV]"): tag = "nav"
        elif message.startswith("[GEMINI]"): tag = "ai"
        elif message.startswith("[USER]"): tag = "sys"

        self.log_textbox._textbox.insert("end", message + "\n", tag)
        self.log_textbox.see("end")

        self.log_textbox.configure(state="disabled")

    def check_response_queue(self):
        try:
            while True:
                msg = self.response_queue.get_nowait()
                self.log_message(msg.strip())
        except queue.Empty:
            pass
        self.after(100, self.check_response_queue)

    def toggle_bboxes(self):
        self.show_bboxes = bool(self.bbox_switch.get())
        if self.vision_thread:
            self.vision_thread.set_bboxes(self.show_bboxes)

    def update_conf_threshold(self, value):
        self.conf_threshold = float(value)
        self.conf_label.configure(text=f"Confidence: {self.conf_threshold:.2f}")
        if self.vision_thread:
            self.vision_thread.set_conf(self.conf_threshold)

    def update_resolution(self, choice):
        # "640x480 (Fast)" -> 640, 480
        try:
            res_val = choice.split(" ")[0]
            w = int(res_val.split("x")[0])
            h = int(res_val.split("x")[1])
            if self.vision_thread:
                self.vision_thread.set_resolution(w, h)
        except:
            pass

    def update_vision_feed(self):
        if self.tab_view.get() == "VISION FEED":
            # Read from Queue (Non-blocking)
            try:
                if not self.vision_queue.empty():
                    # Get the latest frame (drain queue if multiple)
                    img = self.vision_queue.get_nowait()
                    while not self.vision_queue.empty():
                        img = self.vision_queue.get_nowait()
                        
                    # Resize for display (Maximized)
                    target_h = 720 
                    aspect = img.width / img.height
                    target_w = int(target_h * aspect)
                    
                    img_resized = img.resize((target_w, target_h), Image.Resampling.LANCZOS)
                    ctk_img = ctk.CTkImage(light_image=img_resized, dark_image=img_resized, size=(target_w, target_h))
                    
                    self.video_label.configure(image=ctk_img, text="")
                else:
                    # Queue empty
                    # print("[GUI] Vision Queue Empty")
                    pass
            except queue.Empty:
                pass
        
        self.after(30, self.update_vision_feed)

    # --- AI Logic ---
    def start_ai_thread(self):
        if self.is_running_ai:
            self.log_message("[AI] Sequence already active.")
            return
        threading.Thread(target=self.run_autonomous_cycle, daemon=True).start()

    def process_text_command(self):
        text = self.command_entry.get()
        if not text.strip():
            return
        self.command_entry.delete(0, "end")
        if self.is_running_ai:
            self.log_message("[AI] System busy.")
            return
        
        # Reuse the AI processing logic but skip the listening part
        threading.Thread(target=self.run_text_cycle, args=(text,), daemon=True).start()

    def run_text_cycle(self, text):
        self.is_running_ai = True
        self.update_ai_status("PROCESSING...", "#9B59B6")
        self.log_message(f"[USER] {text}")
        
        # Check for special commands first (dance, wave, etc.)
        special_cmd = self.brain.parse_special_command(text)
        if special_cmd:
            if special_cmd == "dance":
                self.log_message("[SYS] Dance command detected! 🎵")
                self.perform_dance()
            elif special_cmd == "wave":
                self.log_message("[SYS] Wave command detected! 👋")
                self.perform_wave()
            elif special_cmd == "home":
                self.log_message("[SYS] Home command detected! 🏠")
                self.go_home()
            self.reset_ai_ui()
            return
        
        # Then check for joint commands (e.g., "base 60", "shoulder 120")
        joint_cmd = self.brain.parse_joint_command(text)
        if joint_cmd:
            joint_name, angle = joint_cmd
            self.log_message(f"[SYS] Joint command detected: {joint_name} -> {angle}°")
            self.move_joint_to_angle(joint_name, angle)
            self.reset_ai_ui()
            return
        
        # Otherwise send to Gemini AI
        tasks = self.brain.process_with_gemini(text)
        self.execute_tasks(tasks)

    def move_joint_to_angle(self, joint_name, angle):
        """Move a specific joint to the given angle"""
        try:
            # Update slider
            if joint_name in self.sliders:
                self.sliders[joint_name][0].set(angle)
                label_text = self.sliders[joint_name][2]
                self.sliders[joint_name][1].configure(text=f"{label_text}: {angle}°")
            
            # Read all joint values and send
            base = int(self.sliders["BASE"][0].get())
            shoulder = int(self.sliders["SHOULDER"][0].get())
            elbow = int(self.sliders["ELBOW"][0].get())
            wrist = int(self.sliders["WRIST"][0].get())
            gripper = int(self.sliders["GRIPPER"][0].get())
            
            cmd = f"{base},{shoulder},{elbow},{wrist},{gripper}"
            self.send_command(cmd)
            self.log_message(f"[TX] {cmd}")
            
            # Voice feedback (macOS)
            try:
                os.system(f'say "{joint_name} {angle} degrees" &')
            except:
                pass
                
        except Exception as e:
            self.log_message(f"[ERR] Joint movement: {e}")

    def perform_dance(self):
        """Robot dances - moves ±30 degrees for 5 seconds"""
        import time
        
        self.log_message("[SYS] Dance starting! 💃")
        
        # Get current positions
        base = int(self.sliders["BASE"][0].get())
        shoulder = int(self.sliders["SHOULDER"][0].get())
        elbow = int(self.sliders["ELBOW"][0].get())
        wrist = int(self.sliders["WRIST"][0].get())
        gripper = int(self.sliders["GRIPPER"][0].get())
        
        # Dance duration and movement
        start_time = time.time()
        move_direction = 1  # 1: up, -1: down
        
        try:
            while time.time() - start_time < 5:  # 5 seconds
                # Movement offset
                offset = 30 * move_direction
                
                # New positions (except gripper)
                new_base = max(0, min(180, base + offset))
                new_shoulder = max(0, min(180, shoulder + offset))
                new_elbow = max(0, min(180, elbow + offset))
                new_wrist = max(0, min(180, wrist + offset))
                
                cmd = f"{new_base},{new_shoulder},{new_elbow},{new_wrist},{gripper}"
                self.send_command(cmd)
                self.log_message(f"[TX] {cmd}")
                
                # Change direction
                move_direction *= -1
                
                # Wait for movement
                time.sleep(0.5)
            
            # Return to original position
            cmd = f"{base},{shoulder},{elbow},{wrist},{gripper}"
            self.send_command(cmd)
            self.log_message("[SYS] Dance finished! 🎉")
            
            try:
                os.system('say "Dance finished!" &')
            except:
                pass
                
        except Exception as e:
            self.log_message(f"[ERR] Dance error: {e}")

    def perform_wave(self):
        """Robot waves - moves wrist up and down"""
        import time
        
        self.log_message("[SYS] Waving! 👋")
        
        wrist = int(self.sliders["WRIST"][0].get())
        base = int(self.sliders["BASE"][0].get())
        shoulder = int(self.sliders["SHOULDER"][0].get())
        elbow = int(self.sliders["ELBOW"][0].get())
        gripper = int(self.sliders["GRIPPER"][0].get())
        
        try:
            # Wave 3 times
            for _ in range(3):
                # Up
                new_wrist = min(180, wrist + 40)
                cmd = f"{base},{shoulder},{elbow},{new_wrist},{gripper}"
                self.send_command(cmd)
                time.sleep(0.3)
                
                # Down
                new_wrist = max(0, wrist - 40)
                cmd = f"{base},{shoulder},{elbow},{new_wrist},{gripper}"
                self.send_command(cmd)
                time.sleep(0.3)
            
            # Return to original position
            cmd = f"{base},{shoulder},{elbow},{wrist},{gripper}"
            self.send_command(cmd)
            self.log_message("[SYS] Hello! 👋")
            
            try:
                os.system('say "Hello!" &')
            except:
                pass
                
        except Exception as e:
            self.log_message(f"[ERR] Wave error: {e}")

    def go_home(self):
        """Robot returns to home position - all motors to 90 degrees"""
        self.log_message("[SYS] Going home... 🏠")
        
        # Home position values
        home_base = 90
        home_shoulder = 90
        home_elbow = 90
        home_wrist = 90
        home_gripper = 90
        
        try:
            # Update sliders
            self.sliders["BASE"][0].set(home_base)
            self.sliders["SHOULDER"][0].set(home_shoulder)
            self.sliders["ELBOW"][0].set(home_elbow)
            self.sliders["WRIST"][0].set(home_wrist)
            self.sliders["GRIPPER"][0].set(home_gripper)
            
            # Update labels
            self.sliders["BASE"][1].configure(text=f"BASE: {home_base}°")
            self.sliders["SHOULDER"][1].configure(text=f"SHOULDER: {home_shoulder}°")
            self.sliders["ELBOW"][1].configure(text=f"ELBOW: {home_elbow}°")
            self.sliders["WRIST"][1].configure(text=f"WRIST: {home_wrist}°")
            self.sliders["GRIPPER"][1].configure(text=f"GRIPPER: {home_gripper}°")
            
            # Send to Arduino
            cmd = f"{home_base},{home_shoulder},{home_elbow},{home_wrist},{home_gripper}"
            self.send_command(cmd)
            self.log_message(f"[TX] {cmd}")
            self.log_message("[SYS] Home reached! 🏠")
            
            try:
                os.system('say "Home position" &')
            except:
                pass
                
        except Exception as e:
            self.log_message(f"[ERR] Home error: {e}")

    def update_ai_status(self, text, color):
        self.ai_status_label.configure(text=text, text_color=color)
        self.ai_status_dot.configure(text_color=color)

    def run_autonomous_cycle(self):
        self.is_running_ai = True
        self.update_ai_status("LISTENING...", config.COLOR_ACCENT)
        
        # Listen (Blocking)
        text = self.brain.listen_for_command()
        
        if not text:
            self.log_message("[AI] Audio input unclear.")
            self.reset_ai_ui()
            return
        
        self.log_message(f"[USER] {text}")
        
        self.update_ai_status("PROCESSING...", "#9B59B6")
        
        # Check for joint command first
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
        self.update_ai_status("SYSTEM IDLE", "gray")
        self.is_running_ai = False
        self.start_ai_btn.configure(text="LISTEN (VOICE COMMAND)", fg_color=config.COLOR_ACCENT, hover_color=config.COLOR_ACCENT_HOVER)

    def execute_tasks(self, tasks):
        # self.log_message(f"[GEMINI] Plan: {tasks}")

        self.update_ai_status("EXECUTING...", config.COLOR_WARNING)
        
        for task in tasks:
            task_type = task.get("task")
            
            if task_type == "chat":
                message = task.get("message", "")
                self.log_message(f"[LAVOOK]: {message}")
                # Optional: TTS on macOS
                try:
                    clean_msg = message.replace('"', '').replace("'", "")
                    os.system(f'say -v Yelda "{clean_msg}" &')
                except:
                    pass

            elif task_type == "find_object":
                obj_name = task.get("param")
                self.log_message(f"[VIS] Scanning for {obj_name}...")
                center, msg = self.brain.find_object_center(obj_name)
                self.log_message(f"[VIS] {msg}")
                
                if center:
                    x_mm, y_mm = self.brain.pixel_to_mm(center[0], center[1])
                    self.log_message(f"[NAV] Target: X{x_mm:.1f} Y{y_mm:.1f}")
                    
                    angles = self.brain.calculate_joint_angles(x_mm, y_mm, 100)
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
                self.serial_thread.join()
        if self.brain.cap:
            self.brain.cap.release()
        self.destroy()
        sys.exit()
