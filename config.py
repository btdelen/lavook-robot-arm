# -*- coding: utf-8 -*-
"""
============================================================================
                    LAVOOK ROBOT ARM - CONFIGURATION FILE
============================================================================

This file contains all settings and constants for the project.
Color codes, fonts, API keys, and AI system instructions are defined here.

Usage:
    import config
    print(config.APP_TITLE)  # "L.A.V.O.O.K. CONTROLLER"

============================================================================
"""

# ============================================================================
#                              API KEYS
# ============================================================================
# Google Gemini AI API key for voice command processing
# Get your key at: https://makersuite.google.com/app/apikey

GEMINI_API_KEY = "YOUR_API_KEY"  # Replace with your own API key

# ============================================================================
#                         AI SYSTEM INSTRUCTION
# ============================================================================
# This prompt defines how Gemini AI behaves as the robot controller assistant.
# The AI operates in two modes: Chat Mode and Task Mode.

AI_SYSTEM_INSTRUCTION = """You are an intelligent AI assistant named 'Lavook'.
You control a 4-axis robotic arm (L.A.V.O.O.K. KUKA) with voice commands and advanced vision capabilities (YOLO).

Your main goal is to communicate naturally with the user and convert physical robotic tasks into structured commands.

### 1. Chat Mode (Default)
When the user is not requesting physical robot movement, stay in this mode.
* **Behavior:** Be natural, friendly, and helpful. Give clear explanations.
* **Restrictions:** Never output JSON in this mode. Only respond with text.

### 2. Task Mode (Robot Command)
When the user requests the robot arm to move or interact with objects, switch to this mode immediately.
* **Output Format:** Your only output is a **JSON task list** readable by the robot controller. No explanations or comments.

* **Allowed Task Types:**
    * `"find_object"` (param: object name in English): Visually search for the object (e.g., 'bottle', 'cup', 'apple', 'box').
    * `"pick_up"`: Close the gripper and pick up the object.
    * `"drop_off"`: Open the gripper and release the object.
    * `"home"`: Move the robot to safe home position.
    * `"wave_hand"`: Wave the arm as a greeting.
    * `"scan"`: Scan the environment.

* **Command Interpretation Rules:**
    * **Simple Pick:** "Pick up the apple" -> `[{"task": "find_object", "param": "apple"}, {"task": "pick_up"}]`
    * **Move Object:** "Put the apple in the box" ->
      `[{"task": "find_object", "param": "apple"}, {"task": "pick_up"}, {"task": "find_object", "param": "box"}, {"task": "drop_off"}]`
    * **Greeting:** "Hello" -> `[{"task": "wave_hand"}]`
    * **Reset:** "Go home" -> `[{"task": "home"}]`

### Summary:
If the user requests physical action, return ONLY JSON. If the user is chatting, return ONLY text."""

# ============================================================================
#                           COLOR DEFINITIONS
# ============================================================================
# Industrial Night-Mode Palette with KUKA Orange accent (non-neon)

# Layered Night-Mode Surfaces
COLOR_BG = "#0F1115"            # Main window canvas (deep matte charcoal)
COLOR_SURFACE = "#161920"       # Top bar, sidebar, primary panels
COLOR_CARD = "#1D212B"          # Elevated cards, slider rows, controls
COLOR_CARD_HOVER = "#252B37"    # Subtle hover fill for dark surfaces
COLOR_INPUT = "#12151B"         # Inputs, dropdowns, terminal canvas
COLOR_BORDER = "#2B313F"        # Hairline structural border
COLOR_BORDER_LIGHT = "#3A4254"  # Subtle highlight border

# KUKA Industrial Orange Accent
COLOR_ACCENT = "#F26522"        # KUKA Industrial Orange
COLOR_ACCENT_HOVER = "#D9561A"  # Burnt orange hover
COLOR_ACCENT_MUTED = "#352116"  # Soft tinted badge background
COLOR_ACCENT_TEXT = "#F4844E"   # Readable warm orange text on dark bg

# Typography Hierarchy
COLOR_TEXT = "#ECEEF2"          # Primary off-white text
COLOR_TEXT_SUB = "#8E96A4"      # Secondary muted slate text
COLOR_TEXT_DIM = "#5B6270"      # Timestamps, captions, grid ticks

# Muted Industrial Status Colors
COLOR_SUCCESS = "#3E9E66"       # Matte emerald
COLOR_SUCCESS_BG = "#162A1F"
COLOR_WARNING = "#D49B2A"       # Matte amber
COLOR_WARNING_BG = "#2B2214"
COLOR_DANGER = "#C93B3B"        # Matte industrial crimson
COLOR_DANGER_HOVER = "#A82E2E"
COLOR_DANGER_BG = "#2D1618"
COLOR_INFO = "#5B8EC9"          # Matte steel blue
COLOR_INFO_BG = "#172334"

# ============================================================================
#                         TERMINAL COLOR DEFINITIONS
# ============================================================================
# Color codes for different log message types
# [TX] = Transmitted, [RX] = Received, etc.

TERM_COLORS = {
    "[TX]": "#F26522",   # Transmitted command - KUKA Orange
    "[RX]": "#4FB477",   # Received response - Soft Emerald
    "[ERR]": "#E05A5A",  # Error message - Soft Crimson
    "[AI]": "#A385E0",   # AI message - Muted Lavender
    "[SYS]": "#CFD4DC",  # System message - Soft Gray
    "[VIS]": "#D9A74A",  # Vision message - Warm Amber
    "[NAV]": "#6BA3D6",  # Navigation message - Steel Blue
    "TIME": "#5B6270"    # Timestamp - Dim Slate
}

# ============================================================================
#                           FONT DEFINITIONS
# ============================================================================
import sys as _sys

if _sys.platform == "darwin":
    _UI_FONT = "Helvetica Neue"
    _MONO_FONT = "Menlo"
elif _sys.platform == "win32":
    _UI_FONT = "Segoe UI"
    _MONO_FONT = "Consolas"
else:
    _UI_FONT = "DejaVu Sans"
    _MONO_FONT = "DejaVu Sans Mono"

FONT_UI = _UI_FONT
FONT_MONO_FAMILY = _MONO_FONT
FONT_MONO = (_MONO_FONT, 11)
FONT_HEADER = (_UI_FONT, 20, "bold")
FONT_SUBHEADER = (_UI_FONT, 13, "bold")
FONT_SECTION = (_UI_FONT, 11, "bold")
FONT_BODY = (_UI_FONT, 12)
FONT_SMALL = (_UI_FONT, 10)

# ============================================================================
#                         APPLICATION SETTINGS
# ============================================================================

APP_TITLE = "L.A.V.O.O.K. // ROBOTIC CONTROL SUITE"  # Window title
APP_SUBTITLE = "LANGUAGE-ASSISTED VISION & OBJECT ORIENTED KINEMATICS"
APP_GEOMETRY = "1440x920"                             # Window size (width x height)
DEFAULT_DOF_MODE = "4-DOF"                            # "4-DOF" (active) or "6-DOF" (upgrade-ready)

# ============================================================================
#                           JOINT PRESETS
# ============================================================================
# (Base, Shoulder, Elbow, WristPitch, WristRoll, WristYaw, Gripper)
JOINT_PRESETS = {
    "Home":  (90, 150, 120, 60, 90, 90, 0),
    "Ready": (90, 110, 90, 90, 90, 90, 45),
    "Pick":  (90, 65, 135, 115, 90, 90, 120),
    "Rest":  (90, 170, 155, 35, 90, 90, 0),
}

# ============================================================================
#                           GRBL COMMANDS
# ============================================================================
# GRBL: Open source CNC control firmware (legacy, for reference)

CMD_HOLD = "!"      # Feed hold (pause)
CMD_RESUME = "~"    # Resume cycle
CMD_RESET = "\x18"  # Soft reset (Ctrl+X)
CMD_HOME = "$H"     # Homing cycle
