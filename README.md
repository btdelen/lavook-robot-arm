<div align="center">

# L.A.V.O.O.K.

### **L**anguage-**A**ssisted **V**ision & **O**bject **O**riented **K**inematics

An AI-powered robotic arm control suite combining natural language understanding (**Google Gemini**), real-time computer vision (**YOLOv8**), and an industrial night-mode telemetry interface — operating on **4-DOF** hardware today and architected for seamless **6-DOF** expansion.

[![Python](https://img.shields.io/badge/Python-3.11+-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Arduino](https://img.shields.io/badge/Arduino-Mega%202560-00979D?style=flat-square&logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![Kinematics](https://img.shields.io/badge/Kinematics-4--DOF%20%7C%206--DOF%20Ready-F26522?style=flat-square)](#kinematics--6-dof-upgrade-readiness)
[![AI](https://img.shields.io/badge/AI-Gemini%20%2B%20YOLOv8-5B8EC9?style=flat-square)](#system-architecture)
[![License](https://img.shields.io/badge/License-MIT-3E9E66?style=flat-square)](LICENSE)

</div>

---

## Interface Preview

### 4-DOF Mode (Active Hardware Profile)

| Control Center (4-DOF) | Manual Joints (4-DOF) |
| :---: | :---: |
| ![Control Center 4-DOF](docs/screenshots/control_center.png) | ![Manual Joints 4-DOF](docs/screenshots/manual_joints.png) |

### 6-DOF Mode (Upgrade-Ready Profile) & Vision HUD

| Control Center (6-DOF) | Manual Joints (6-DOF) | Vision Feed (YOLOv8) |
| :---: | :---: | :---: |
| ![Control Center 6-DOF](docs/screenshots/control_center_6dof.png) | ![Manual Joints 6-DOF](docs/screenshots/manual_joints_6dof.png) | ![Vision Feed](docs/screenshots/vision_feed.png) |

---

## Overview

**L.A.V.O.O.K.** bridges conversational AI, real-time object detection, and low-level servo actuation inside a unified desktop control suite. Designed with a matte night-mode industrial interface inspired by KUKA robotics, it provides live 2D kinematic visualization, multi-axis telemetry, dual **USB Serial / ESP-01 WiFi** transport, and one-click switching between **4-DOF** and **6-DOF** kinematic profiles.

> **Development Status:** Voice control, Gemini natural-language routing, manual joint actuation, WiFi/Serial transport, and live YOLOv8 detection are fully operational. Autonomous vision-guided pick-and-place and 6-DOF hardware integration are actively in development.

### Core Capabilities

| Capability | Description | Status |
| :--- | :--- | :---: |
| **Voice & Natural Language Control** | Speech recognition routed through Google Gemini for chat or structured task execution | Ready |
| **Real-Time Kinematic Telemetry** | Live 2D side-profile arm rendering, base yaw radar, wrist-roll dial (6-DOF), and per-axis gauges | Ready |
| **4-DOF / 6-DOF Profile Switching** | Instant UI and serial protocol switching between 4-DOF (active) and 6-DOF (upgrade-ready) | Ready |
| **Dual Transport Layer** | Seamless toggle between USB Serial (`115200` baud) and TCP WiFi via ESP-01 | Ready |
| **Live Vision & Detection HUD** | Real-time YOLOv8 bounding boxes, dynamic confidence threshold, and resolution switching | Ready |
| **Motion Override & Safety** | Global `E-STOP` header button, `PAUSE` / `RESUME` / `HOME`, presets, and filtered terminal logs | Ready |
| **Autonomous Vision Pick & Place** | Closed-loop pixel-to-world targeting with inverse kinematics | In Progress |
| **6-DOF Hardware Expansion** | Mechanical and firmware upgrade adding Wrist Roll (`J5`) and Wrist Yaw (`J6`) actuators | Planned |

---

## Kinematics & 6-DOF Upgrade Readiness

L.A.V.O.O.K. currently drives a **4-DOF + Gripper** KUKA-inspired cobot arm and is built from the ground up to scale to **6-DOF + Gripper** without redesigning the control software.

Switching the **`4-DOF | 6-DOF`** selector in the top header dynamically updates the kinematic canvas, telemetry cards, actuator sliders, presets, and outgoing command frame:

| Mode | Active Axes | Serial / TCP Command Frame | Target Hardware |
| :--- | :--- | :--- | :--- |
| **`4-DOF`** *(Default)* | `J1 Base`, `J2 Shoulder`, `J3 Elbow`, `J4 Wrist Pitch`, `Gripper` | `J1,J2,J3,J4,Gripper` *(5 values)* | Current Arduino Mega 4-DOF build |
| **`6-DOF`** *(Upgrade)* | `J1 Base`, `J2 Shoulder`, `J3 Elbow`, `J4 Wrist Pitch`, `J5 Wrist Roll`, `J6 Wrist Yaw`, `Gripper` | `J1,J2,J3,J4,J5,J6,Gripper` *(7 values)* | Planned 6-DOF articulated arm upgrade |

---

## System Architecture

```text
lavook-robot-arm/
├── main.py                         # Application entry point & appearance bootstrap
├── gui.py                          # Industrial CustomTkinter UI + 2D KinematicArmCanvas
├── brain.py                        # Gemini LLM task planner, speech recognition & YOLO wrapper
├── vision.py                       # Dedicated threaded OpenCV + YOLOv8 capture pipeline
├── comms.py                        # Non-blocking PySerial communication thread
├── config.py                       # Theme palette, presets, AI instructions & DOF settings
├── requirements.txt                # Python dependencies
├── docs/screenshots/               # Application UI captures
└── arduino/
    └── kuka_controller/
        └── kuka_controller.ino     # Arduino Mega 2560 servo + ESP-01 AT WiFi firmware
```

---

## Hardware Specification

### Bill of Materials (Current 4-DOF Build)

| Component | Qty | Notes |
| :--- | :---: | :--- |
| **Arduino Mega 2560** | 1 | Primary microcontroller (`Serial` USB + `Serial1` ESP-01) |
| **MG90S Servo** *(chrome shaft)* | 4 | Base (`J1`), Shoulder (`J2`), Elbow (`J3`), Wrist (`J4`) — `1.8 kg·cm` |
| **SG90 Servo** | 1 | Gripper end-effector — `1.2 kg·cm` |
| **ESP-01 + Adapter** | 1 | Optional — wireless TCP control via factory AT firmware |
| **USB Webcam & Microphone** | 1 | YOLOv8 vision feed and voice command input |
| **5V Power Supply (≥ 2A)** | 1 | Dedicated regulated power rail for servos |

> **Hardware Note:** Use the **chrome/silver shaft** variant of the MG90S servo; dark-gray shaft variants have different horn/case tolerances.

### Wiring Map

| Signal / Servo | Arduino Mega Pin |
| :--- | :---: |
| `J1` Base Servo | `D3` |
| `J2` Shoulder Servo | `D5` |
| `J3` Elbow Servo | `D6` |
| `J4` Wrist Pitch Servo | `D9` |
| Gripper Servo | `D10` |
| ESP-01 `TX` → `RX1` | `D19` |
| ESP-01 `RX` → `TX1` | `D18` |
| ESP-01 `VCC` / `GND` | `5V` / `GND` |

---

## Quick Start

### 1. Clone & Create Virtual Environment

```bash
git clone https://github.com/btdelen/lavook-robot-arm.git
cd lavook-robot-arm
python3 -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate
```

### 2. Install Dependencies

```bash
pip install -r requirements.txt
```

### 3. Configure Gemini API Key

Obtain an API key from [Google AI Studio](https://aistudio.google.com/) and set it in `config.py`:

```python
GEMINI_API_KEY = "your-api-key-here"
```

### 4. Flash Arduino Firmware

1. Open `arduino/kuka_controller/kuka_controller.ino` in the Arduino IDE.
2. *(Optional)* Configure `WIFI_SSID` and `WIFI_PASS` for wireless TCP mode.
3. Select **Arduino Mega 2560** and upload.

### 5. Launch the Control Suite

```bash
python main.py
```

---

## Command Reference

### Direct Voice & Text Commands

| Command | Action |
| :--- | :--- |
| `"base 90"` / `"shoulder 120"` / `"gripper 0"` | Move an individual axis to the target angle |
| `"wave"` / `"hello"` | Execute the 3-cycle wrist wave routine |
| `"dance"` | Run a 5-second synchronized multi-axis routine |
| `"home"` / `"reset"` | Return all axes to safe home position |

### Natural Language AI Commands (Gemini)

* *"Pick up the bottle"* → `find_object("bottle")` → `pick_up`
* *"Put the apple in the box"* → `find_object("apple")` → `pick_up` → `find_object("box")` → `drop_off`
* General conversational queries are answered naturally in Chat Mode.

---

## Roadmap

- [x] Voice & text command pipeline with Google Gemini
- [x] Real-time YOLOv8 object detection HUD
- [x] Dual USB Serial & ESP-01 WiFi transport
- [x] Industrial night-mode UI with live 2D kinematic preview & telemetry
- [x] Software-level `4-DOF | 6-DOF` profile and protocol architecture
- [ ] **6-DOF mechanical & Arduino firmware upgrade** (`J5` Wrist Roll + `J6` Wrist Yaw)
- [ ] Closed-loop 6-DOF inverse kinematics & autonomous pick-and-place
- [ ] ROS 2 bridge integration

---

## Attribution & License

* **3D Printed Mechanical Structure:** Designed by **[andrem4c](https://cults3d.com/en/users/andrem4c)** — [4DOF Robotic Arm (Cobot KUKA based)](https://cults3d.com/en/3d-model/gadget/4dof-robotic-arm-cobot-kuka-based).
* **Software & Firmware:** Original work by **[@btdelen](https://github.com/btdelen)**, licensed under the [MIT License](LICENSE).
