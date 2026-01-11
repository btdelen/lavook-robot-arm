# -*- coding: utf-8 -*-
"""
============================================================================
                    LAVOOK ROBOT ARM - VISION MODULE
============================================================================

This module handles camera input and real-time object detection using YOLO.
It runs as a separate thread to prevent UI blocking.

Features:
- Camera capture and frame processing
- YOLO object detection with configurable confidence
- Resolution and camera switching support
- Thread-safe frame queue for GUI display

============================================================================
"""

import threading
import time
from PIL import Image


class VisionThread(threading.Thread):
    """
    Background thread for camera capture and YOLO object detection.
    
    This thread continuously:
    1. Captures frames from camera
    2. Runs YOLO object detection
    3. Puts processed frames in queue for GUI display
    
    Parameters:
    -----------
    brain : LAVOOKBrain
        Reference to brain module (contains YOLO model and cv2)
    queue : queue.Queue
        Queue for processed frames
    """
    
    def __init__(self, brain, queue):
        super().__init__()
        self.brain = brain
        self.queue = queue
        self.running = True
        self.active = True  # Auto-start camera
        self.camera_index = 0
        self.width = 640
        self.height = 480
        self.show_boxes = True
        self.conf_threshold = 0.60
        self.latest_results = None
        self.daemon = True

    def run(self):
        """Main thread loop - captures and processes frames."""
        cap = None
        current_idx = -1
        
        print("[VIS] Thread Started")
        
        while self.running:
            # Check if dependencies are loaded
            if not self.brain.cv2:
                time.sleep(0.1)
                continue
                
            # If not active, release camera
            if not self.active:
                if cap is not None:
                    print("[VIS] Stopping... Releasing Camera")
                    cap.release()
                    cap = None
                    current_idx = -1 
                time.sleep(0.1)
                continue

            # Initialize or switch camera
            if cap is None or current_idx != self.camera_index:
                if cap is not None:
                    cap.release()
                
                print(f"[VIS] Opening Camera {self.camera_index}...")
                try:
                    cap = self.brain.cv2.VideoCapture(self.camera_index)
                    if not cap.isOpened():
                        print(f"[VIS] Failed to open Camera {self.camera_index}")
                        cap.release()
                        cap = None
                        time.sleep(1) 
                        continue
                        
                    current_idx = self.camera_index
                    print(f"[VIS] Camera {current_idx} opened successfully.")
                    time.sleep(0.5)  # Warmup
                except Exception as e:
                    print(f"[VIS] Exception opening camera: {e}")
                    cap = None
                    time.sleep(1)
                    continue
            
            # Read and process frame
            if cap and cap.isOpened():
                ret, frame = cap.read()
                if ret:
                    try:
                        # Mirror image (selfie view)
                        frame = self.brain.cv2.flip(frame, 1)
                        
                        # Resize frame
                        frame = self.brain.cv2.resize(frame, (self.width, self.height))
                        frame_rgb = self.brain.cv2.cvtColor(frame, self.brain.cv2.COLOR_BGR2RGB)
                        
                        # Run YOLO detection
                        if self.show_boxes and self.brain.yolo_model:
                            results = self.brain.yolo_model(
                                frame_rgb, 
                                conf=self.conf_threshold, 
                                verbose=False, 
                                device=self.brain.device
                            )
                            self.latest_results = results 
                            for result in results:
                                frame_rgb = result.plot()
                        else:
                            self.latest_results = None
                            
                        # Put frame in queue (replace old frame if exists)
                        img = Image.fromarray(frame_rgb)
                        if not self.queue.empty():
                            try: 
                                self.queue.get_nowait()
                            except: 
                                pass
                        self.queue.put(img)
                        
                    except Exception as e:
                        print(f"[VIS] Processing Error: {e}")
                else:
                    print("[VIS] Read failed (ret=False).")
                    cap.release()
                    cap = None
                    time.sleep(0.5)
            else:
                print("[VIS] Cap exists but not opened?")
                cap = None
                time.sleep(0.1)
            
            time.sleep(0.01) 
            
        if cap: 
            cap.release()
        print("[VIS] Thread Stopped")

    def set_resolution(self, w, h):
        """Set camera resolution."""
        self.width = w
        self.height = h
        
    def set_camera(self, idx):
        """Switch to different camera index."""
        self.camera_index = idx
        
    def set_conf(self, conf):
        """Set YOLO confidence threshold."""
        self.conf_threshold = conf
        
    def set_bboxes(self, show):
        """Toggle bounding box display."""
        self.show_boxes = show 

    def start_feed(self):
        """Start camera feed."""
        print("[VIS] Start Feed Requested")
        self.active = True

    def stop_feed(self):
        """Stop camera feed."""
        print("[VIS] Stop Feed Requested")
        self.active = False
