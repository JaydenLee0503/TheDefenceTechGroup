#!/usr/bin/env python3
"""
ESP32-CAM prototype test.
Tests:
  - ESP32 MJPEG stream capture
  - Frame display
  - Basic motion detection
  - MediaPipe pose detection
  - Optional serial communication
"""

import argparse
import os
import time

import cv2
import serial

try:
    import mediapipe as mp
except ImportError:
    mp = None


DEFAULT_STREAM_URL = os.getenv("ESP32_STREAM_URL", "http://192.168.1.50/stream")
DEFAULT_SERIAL_PORT = os.getenv("ARDUINO_PORT")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Read an ESP32-CAM stream and run motion + MediaPipe pose detection."
    )
    parser.add_argument(
        "--stream-url",
        default=DEFAULT_STREAM_URL,
        help="ESP32 MJPEG stream URL, for example http://192.168.1.50/stream",
    )
    parser.add_argument(
        "--serial-port",
        default=DEFAULT_SERIAL_PORT,
        help="Optional serial port for event output, for example COM4 or /dev/ttyACM0",
    )
    parser.add_argument(
        "--baud-rate",
        type=int,
        default=9600,
        help="Serial baud rate when --serial-port is provided",
    )
    return parser.parse_args()


def open_serial(serial_port, baud_rate):
    if not serial_port:
        print("[INFO] No serial port configured. Skipping serial output.")
        return None

    print(f"[INFO] Connecting to serial device on {serial_port}...")
    try:
        device = serial.Serial(serial_port, baud_rate, timeout=1)
        time.sleep(2)
        print("[INFO] Serial device connected.")
        return device
    except Exception as exc:
        print("[WARN] Could not connect to serial device:", exc)
        return None


def open_pose_detector():
    if mp is None:
        print("[WARN] MediaPipe is not installed. Run: pip install mediapipe")
        return None, None

    print("[INFO] Starting MediaPipe pose detection...")
    pose = mp.solutions.pose.Pose(
        static_image_mode=False,
        model_complexity=0,
        enable_segmentation=False,
        min_detection_confidence=0.5,
        min_tracking_confidence=0.5,
    )
    return pose, mp.solutions.drawing_utils


def main():
    args = parse_args()

    print(f"[INFO] Opening ESP32 stream: {args.stream_url}")
    cap = cv2.VideoCapture(args.stream_url)
    if not cap.isOpened():
        raise RuntimeError(
            f"Could not open ESP32 stream at {args.stream_url}. "
            "Confirm the ESP32 is online and the /stream URL is correct."
        )

    pose, pose_draw = open_pose_detector()
    serial_device = open_serial(args.serial_port, args.baud_rate)

    last_frame = None
    motion_threshold = 9000
    cooldown_time = 2
    last_motion_time = 0
    last_person_time = 0

    print("[INFO] Running test. Press 'q' to quit.")

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                print("[WARN] Failed to read frame from ESP32 stream.")
                time.sleep(0.1)
                continue

            person_detected = False

            if pose is not None:
                rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                pose_results = pose.process(rgb_frame)

                if pose_results.pose_landmarks:
                    person_detected = True
                    pose_draw.draw_landmarks(
                        frame,
                        pose_results.pose_landmarks,
                        mp.solutions.pose.POSE_CONNECTIONS,
                    )

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            gray = cv2.GaussianBlur(gray, (21, 21), 0)

            if last_frame is None:
                last_frame = gray
                continue

            delta = cv2.absdiff(last_frame, gray)
            thresh = cv2.threshold(delta, 35, 255, cv2.THRESH_BINARY)[1]
            thresh = cv2.dilate(thresh, None, iterations=2)
            contours, _ = cv2.findContours(
                thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            motion_detected = False
            for contour in contours:
                if cv2.contourArea(contour) > motion_threshold:
                    motion_detected = True
                    break

            if motion_detected and time.time() - last_motion_time > cooldown_time:
                print("[EVENT] Motion detected!")
                last_motion_time = time.time()

                if serial_device:
                    try:
                        serial_device.write(b"MOTION\n")
                        print("[SERIAL] -> Device: MOTION")
                    except Exception:
                        print("[ERROR] Could not write to serial device.")

            if person_detected and time.time() - last_person_time > cooldown_time:
                print("[EVENT] Person detected by MediaPipe!")
                last_person_time = time.time()

            motion_text = "MOTION!" if motion_detected else "No Motion"
            person_text = "Person Detected" if person_detected else "No Person"

            cv2.putText(
                frame,
                motion_text,
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 0, 255) if motion_detected else (0, 255, 0),
                2,
            )
            cv2.putText(
                frame,
                person_text,
                (10, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 128, 0) if person_detected else (200, 200, 200),
                2,
            )

            cv2.imshow("ESP32 Prototype Test", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

            last_frame = gray.copy()
    finally:
        print("[INFO] Shutting down...")
        cap.release()
        cv2.destroyAllWindows()

        if pose:
            pose.close()

        if serial_device:
            serial_device.close()


if __name__ == "__main__":
    main()
