#!/usr/bin/env python3
"""
Raspberry Pi — Basic Prototype Test
Tests:
  - Camera capture
  - Frame display
  - Basic motion detection
  - Arduino serial communication
"""

import cv2
import serial
import time
from picamera2 import Picamera2

# -----------------------------------------
# 1. Initialize Camera
# -----------------------------------------

print("[INFO] Starting camera...")
picam = Picamera2()
picam.configure(picam.create_preview_configuration(main={"size": (640, 480)}))
picam.start()
time.sleep(1)

# -----------------------------------------
# 2. Connect to Arduino over USB
# -----------------------------------------
print("[INFO] Connecting to Arduino...")
try:
    arduino = serial.Serial('/dev/ttyACM0', 9600, timeout=1)
    time.sleep(2)
    print("[INFO] Arduino connected.")
except Exception as e:
    print("[WARN] Could not connect to Arduino:", e)
    arduino = None

# -----------------------------------------
# 3. Motion Detection Setup
# -----------------------------------------
last_frame = None
motion_threshold = 9000
cooldown_time = 2
last_motion_time = 0

print("[INFO] Running test. Press 'q' to quit.")

# -----------------------------------------
# 4. Main Loop
# -----------------------------------------
while True:
    frame = picam.capture_array()

    # Convert to grayscale → blur → simpler diff
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (21, 21), 0)

    if last_frame is None:
        last_frame = gray
        continue

    # Frame difference
    delta = cv2.absdiff(last_frame, gray)
    thresh = cv2.threshold(delta, 35, 255, cv2.THRESH_BINARY)[1]
    thresh = cv2.dilate(thresh, None, iterations=2)

    # Find contours
    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    motion_detected = False

    for cnt in contours:
        if cv2.contourArea(cnt) > motion_threshold:
            motion_detected = True

    # -----------------------------------------
    # 5. If motion → send to Arduino
    # -----------------------------------------
    if motion_detected and time.time() - last_motion_time > cooldown_time:
        print("[EVENT] Motion detected!")
        last_motion_time = time.time()

        if arduino:
            try:
                arduino.write(b"MOTION\n")
                print("[SERIAL] -> Arduino: MOTION")
            except:
                print("[ERROR] Could not write to Arduino.")

    # -----------------------------------------
    # 6. Draw Display
    # -----------------------------------------
    display_text = "MOTION!" if motion_detected else "No Motion"
    cv2.putText(frame, display_text, (10, 20), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 0, 255) if motion_detected else (0, 255, 0), 2)

    cv2.imshow("Pi Prototype Test", frame)

    # Quit on keypress
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

    last_frame = gray.copy()

# -----------------------------------------
# Cleanup
# -----------------------------------------
print("[INFO] Shutting down...")
picam.stop()
cv2.destroyAllWindows()

if arduino:
    arduino.close()
