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
# UI color codes in HEX format (#RRGGBB)

# Primary Colors
COLOR_BG = "#1a1a1a"            # Background color (dark gray/black)
COLOR_ACCENT = "#00E5FF"        # Accent color (neon cyan)
COLOR_ACCENT_HOVER = "#00B8D4"  # Hover accent color (slightly darker)
COLOR_TEXT = "#FFFFFF"          # Primary text color (white)
COLOR_TEXT_SUB = "#A0A0A0"      # Secondary text color (gray)
COLOR_BORDER = "#333333"        # Border color (dark gray)

# Status Colors
COLOR_SUCCESS = "#00E676"       # Success (green)
COLOR_WARNING = "#FFEA00"       # Warning (yellow)
COLOR_DANGER = "#FF1744"        # Danger/Error (red)

# ============================================================================
#                         TERMINAL COLOR DEFINITIONS
# ============================================================================
# Color codes for different log message types
# [TX] = Transmitted, [RX] = Received, etc.

TERM_COLORS = {
    "[TX]": "#00E5FF",   # Transmitted command - Cyan
    "[RX]": "#00E676",   # Received response - Green
    "[ERR]": "#FF1744",  # Error message - Red
    "[AI]": "#D500F9",   # AI message - Purple
    "[SYS]": "#FFFFFF",  # System message - White
    "[VIS]": "#FFEA00",  # Vision message - Yellow
    "[NAV]": "#FF9100"   # Navigation message - Orange
}

# ============================================================================
#                           FONT DEFINITIONS
# ============================================================================
# Tuple format: (font_name, size, style)
# style is optional: "bold", "italic"

FONT_MONO = ("Consolas", 11)              # Monospace font for terminal
FONT_HEADER = ("Roboto", 20, "bold")      # Header font
FONT_SUBHEADER = ("Roboto", 14, "bold")   # Subheader font

# ============================================================================
#                         APPLICATION SETTINGS
# ============================================================================

APP_TITLE = "L.A.V.O.O.K. CONTROLLER"  # Window title
APP_GEOMETRY = "1400x900"               # Window size (width x height)

# ============================================================================
#                           GRBL COMMANDS
# ============================================================================
# GRBL: Open source CNC control firmware (legacy, for reference)

CMD_HOLD = "!"      # Feed hold (pause)
CMD_RESUME = "~"    # Resume cycle
CMD_RESET = "\x18"  # Soft reset (Ctrl+X)
CMD_HOME = "$H"     # Homing cycle
