# -*- coding: utf-8 -*-
"""
============================================================================
                    LAVOOK ROBOT ARM - SERIAL COMMUNICATION
============================================================================

This module handles serial port communication between the computer and 
Arduino Mega. It runs as a separate thread to prevent UI blocking.

Classes:
    SerialThread - Background thread for serial communication

============================================================================
"""

import threading
import serial
import time
import queue


class SerialThread(threading.Thread):
    """
    Background thread for Arduino serial communication.
    
    This thread continuously:
    1. Sends commands from command_queue to Arduino
    2. Receives responses and puts them in response_queue
    
    Parameters:
    -----------
    port : str
        Serial port name (e.g., '/dev/cu.usbmodem14101' or 'COM3')
    baudrate : int
        Communication speed (e.g., 115200)
    command_queue : queue.Queue
        Queue for outgoing commands
    response_queue : queue.Queue
        Queue for incoming responses
    stop_event : threading.Event
        Signal to stop the thread
    """
    
    def __init__(self, port, baudrate, command_queue, response_queue, stop_event):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.command_queue = command_queue
        self.response_queue = response_queue
        self.stop_event = stop_event
        self.serial_connection = None

    def run(self):
        """Main thread loop - handles sending and receiving data."""
        try:
            # Open serial connection
            self.serial_connection = serial.Serial(
                self.port,
                self.baudrate,
                timeout=1
            )
            self.response_queue.put(f"[SYS] Connected to {self.port}\n")
            
            # Wake up Arduino (some boards need this)
            self.serial_connection.write(b"\r\n\r\n")
            time.sleep(2)
            self.serial_connection.flushInput()

            # Main loop
            while not self.stop_event.is_set():
                # Send commands from queue
                try:
                    if not self.command_queue.empty():
                        cmd = self.command_queue.get_nowait()
                        if cmd:
                            if not cmd.endswith('\n'):
                                cmd += '\n'
                            self.serial_connection.write(cmd.encode('utf-8'))
                            self.response_queue.put(f"[TX] {cmd.strip()}\n")
                except queue.Empty:
                    pass
                
                # Receive responses
                try:
                    if self.serial_connection.in_waiting > 0:
                        line = self.serial_connection.readline().decode('utf-8').strip()
                        if line:
                            self.response_queue.put(f"[RX] {line}\n")
                except Exception:
                    pass
                
                time.sleep(0.01)

        except Exception as e:
            self.response_queue.put(f"[ERR] Serial Error: {e}\n")
        finally:
            if self.serial_connection and self.serial_connection.is_open:
                self.serial_connection.close()
            self.response_queue.put("[SYS] Connection closed.\n")
