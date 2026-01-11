# -*- coding: utf-8 -*-
"""
============================================================================
                    LAVOOK ROBOT ARM - AI BRAIN MODULE
============================================================================

This module handles all AI-related operations:
- Speech recognition (microphone to text)
- Gemini AI processing (natural language understanding)
- YOLO object detection (camera-based object recognition)
- Voice command parsing

Workflow:
1. User speaks into microphone
2. SpeechRecognition converts speech to text
3. Gemini AI analyzes text and determines action
4. Robot commands are generated and sent to Arduino

============================================================================
"""

import json
import re
import config


class LAVOOKBrain:
    """
    AI Brain class for LAVOOK Robot Arm.
    
    Capabilities:
    - Listen to microphone and convert speech to text
    - Process text with Gemini AI
    - Detect objects with YOLO
    - Parse voice commands into robot actions
    """
    
    def __init__(self, api_key):
        """
        Initialize the brain with API key.
        
        Parameters:
        -----------
        api_key : str
            Google Gemini API key
        """
        self.api_key = api_key
        
        # AI Models (loaded later)
        self.model = None           # Gemini AI model
        self.yolo_model = None      # YOLO object detection model
        
        # Camera
        self.cap = None
        self.current_camera_index = -1
        
        # Speech Recognition
        self.recognizer = None
        
        # Processing device (CPU or GPU)
        self.device = 'cpu'
        
        # Library references (lazy loading)
        self.sr = None       # speech_recognition
        self.genai = None    # google.generativeai
        self.cv2 = None      # OpenCV
        self.YOLO = None     # Ultralytics YOLO
        

    def load_models(self, status_callback=None):
        """
        Load heavy AI libraries in background.
        
        Parameters:
        -----------
        status_callback : function
            Callback for status messages
        
        Returns:
        --------
        bool : True if successful, False otherwise
        """
        try:
            if status_callback: 
                status_callback("[SYS] Loading AI models...")
            
            # Import libraries
            import speech_recognition as sr
            import google.generativeai as genai
            import cv2
            import torch
            from ultralytics import YOLO

            self.sr = sr
            self.genai = genai
            self.cv2 = cv2
            self.YOLO = YOLO
            
            # Check for GPU (MPS for Apple Silicon)
            if torch.backends.mps.is_available():
                self.device = 'mps'
                if status_callback: 
                    status_callback("[SYS] MPS (Mac GPU) acceleration enabled.")
            else:
                self.device = 'cpu'

            # Configure Gemini AI
            if self.api_key != "YOUR_API_KEY":
                self.genai.configure(api_key=self.api_key)
                self.model = self.genai.GenerativeModel(
                    'gemini-2.5-flash',
                    system_instruction=config.AI_SYSTEM_INSTRUCTION
                )
            
            # Initialize speech recognizer
            self.recognizer = self.sr.Recognizer()

            # Load YOLO model
            self.yolo_model = self.YOLO("yolov8m.pt")

            if status_callback: 
                status_callback("[SYS] AI Core ready.")
            return True
            
        except Exception as e:
            if status_callback: 
                status_callback(f"[ERR] AI Load Error: {e}")
            return False


    def listen_for_command(self):
        """
        Listen to microphone and convert speech to text.
        
        Returns:
        --------
        str : Recognized text or None if not understood
        """
        if not self.recognizer or not self.sr:
            return "System initializing..."

        with self.sr.Microphone() as source:
            print("[MIC] Adjusting for ambient noise...")
            self.recognizer.adjust_for_ambient_noise(source)
            print("[MIC] Listening...")
            
            try:
                audio = self.recognizer.listen(
                    source, 
                    timeout=5, 
                    phrase_time_limit=5
                )
                # Using Turkish language - change to "en-US" for English
                text = self.recognizer.recognize_google(audio, language="tr-TR")
                return text
                
            except self.sr.WaitTimeoutError:
                return None
            except self.sr.UnknownValueError:
                return None
            except Exception as e:
                return f"Error: {e}"


    def parse_special_command(self, text):
        """
        Parse special commands (dance, wave, home, etc.)
        
        Returns:
        --------
        str : Command name ("dance", "wave", "home") or None
        """
        if not text:
            return None
            
        text_lower = text.lower().strip()
        
        # Dance command (Turkish: dans, oyna)
        if "dans" in text_lower or "oyna" in text_lower or "dance" in text_lower:
            return "dance"
        
        # Wave command (Turkish: selam, merhaba)
        if "selam" in text_lower or "merhaba" in text_lower or "hello" in text_lower or "wave" in text_lower:
            return "wave"
        
        # Home command (Turkish: eve dön, sıfırla)
        if "eve dön" in text_lower or "eve git" in text_lower or "home" in text_lower or "sıfırla" in text_lower or "reset" in text_lower:
            return "home"
        
        return None


    def parse_joint_command(self, text):
        """
        Parse joint angle commands from text.
        
        Examples:
        - "base 60" -> Move base to 60 degrees
        - "shoulder 120" -> Move shoulder to 120 degrees
        - "gripper 90" -> Move gripper to 90 degrees
        
        Parameters:
        -----------
        text : str
            User's voice/text input
        
        Returns:
        --------
        tuple : (joint_name, angle) or None if not a joint command
        """
        if not text:
            return None
            
        text_lower = text.lower().strip()
        
        # Joint name aliases (English and Turkish)
        joint_aliases = {
            "BASE": ["base", "taban", "tabanı", "baz", "bazi"],
            "SHOULDER": ["shoulder", "omuz", "omuzu", "omzu", "şolder"],
            "ELBOW": ["elbow", "dirsek", "dirseği", "dirsege"],
            "WRIST": ["wrist", "bilek", "bileği", "bilegi", "bileğe", "bilege"],
            "GRIPPER": ["gripper", "tutucu", "tutucuyu", "pens", "pensi", "kıskaç", "grip", "claw"]
        }
        
        # Find numbers in text
        numbers = re.findall(r'\d+', text_lower)
        
        if not numbers:
            return None
            
        angle = int(numbers[0])
        
        # Validate angle (0-180 degrees)
        if angle < 0 or angle > 180:
            return None
        
        # Find which joint
        for joint_key, aliases in joint_aliases.items():
            for alias in aliases:
                if alias in text_lower:
                    return (joint_key, angle)
        
        return None


    def process_with_gemini(self, text):
        """
        Send text to Gemini AI and get response.
        
        Parameters:
        -----------
        text : str
            User's input text
        
        Returns:
        --------
        list : Task list in JSON format
               e.g., [{"task": "find_object", "param": "apple"}, {"task": "pick_up"}]
        """
        if not self.model:
            return [{"task": "error", "message": "No API Key"}]
        
        try:
            response = self.model.generate_content(text)
            
            # Check for JSON array in response
            json_match = re.search(r'\[.*\]', response.text, re.DOTALL)
            
            if json_match:
                clean_json = json_match.group(0)
                return json.loads(clean_json)
            else:
                return [{"task": "chat", "message": response.text}]
                
        except Exception as e:
            return [{"task": "error", "message": str(e)}]


    def find_object_center(self, object_name):
        """
        Find object in camera feed using YOLO.
        
        Parameters:
        -----------
        object_name : str
            English name of object (e.g., "bottle", "apple")
        
        Returns:
        --------
        tuple : ((cx, cy), message) or (None, error_message)
        """
        if hasattr(self, 'vision_thread') and self.vision_thread.latest_results:
            results = self.vision_thread.latest_results
            
            for result in results:
                boxes = result.boxes
                
                for box in boxes:
                    cls_id = int(box.cls[0])
                    label = self.yolo_model.names[cls_id]
                    
                    if label.lower() == object_name.lower():
                        x1, y1, x2, y2 = box.xyxy[0].tolist()
                        cx = (x1 + x2) / 2
                        cy = (y1 + y2) / 2
                        return (cx, cy), f"Found {label} at ({cx:.1f}, {cy:.1f})"
            
            return None, f"{object_name} not found"
        
        return None, "Vision system not ready"


    def pixel_to_mm(self, u, v):
        """
        Convert pixel coordinates to millimeters.
        
        Parameters:
        -----------
        u : float
            Horizontal pixel coordinate
        v : float
            Vertical pixel coordinate
        
        Returns:
        --------
        tuple : (x_mm, y_mm) in millimeters
        """
        # Calibration values (adjust based on your camera setup)
        SCALE_X = 0.5
        SCALE_Y = 0.5
        OFFSET_X = -100
        OFFSET_Y = 100
        
        x_mm = (u * SCALE_X) + OFFSET_X
        y_mm = (v * SCALE_Y) + OFFSET_Y
        
        return x_mm, y_mm


    def calculate_joint_angles(self, x, y, z):
        """
        Inverse Kinematics calculation.
        
        Note: This is a placeholder. Implement actual IK formulas for your robot.
        
        Parameters:
        -----------
        x, y, z : float
            Target coordinates in mm
        
        Returns:
        --------
        list : Joint angles [j1, j2, j3, j4, j5, j6] in radians
        """
        # TODO: Implement actual IK formulas
        return [0, 0.5, -0.5, 0, 0, 0]
