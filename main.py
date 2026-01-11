# -*- coding: utf-8 -*-
"""
============================================================================
                    LAVOOK ROBOT ARM - MAIN ENTRY POINT
============================================================================

This is the entry point of the application. Run this file to start the GUI.

Usage:
    python main.py

Project Structure:
    lavook-robot-arm/
    ├── main.py          <- This file (entry point)
    ├── gui.py           <- Main GUI application
    ├── brain.py         <- AI processing (Gemini, Speech, YOLO)
    ├── comms.py         <- Serial communication
    ├── config.py        <- Configuration settings
    ├── vision.py        <- Camera and vision processing
    └── arduino/
        └── kuka_controller/
            └── kuka_controller.ino  <- Arduino firmware

============================================================================
"""

import customtkinter as ctk
import config
from gui import RobotControllerApp


if __name__ == "__main__":
    # Set appearance mode (Dark/Light/System)
    ctk.set_appearance_mode("Dark")
    
    # Set color theme
    ctk.set_default_color_theme("dark-blue")
    
    # Create and run application
    app = RobotControllerApp()
    
    # Handle window close event
    app.protocol("WM_DELETE_WINDOW", app.on_closing)
    
    # Start main event loop
    app.mainloop()
