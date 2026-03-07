# ESP32 Security Camera

This repository now includes a complete ESP32 security camera sketch in `esp32_security_camera.ino` plus a `platformio.ini` for PlatformIO users.

It also includes:
- `first_project.py` for reading the ESP32 MJPEG stream with OpenCV and optional MediaPipe pose detection
- `web_app.py` for viewing the same camera stream in a browser

## Architecture

- The ESP32 camera is initialized with board-specific pin maps.
- An onboard HTTP server publishes a live MJPEG stream at `/stream`.
- Two potentiometers are sampled on a fixed `millis()` schedule with averaging and exponential smoothing.
- The smoothed ADC values are mapped into safe pan/tilt servo angles and clamped before writing.
- Serial Monitor shows Wi-Fi state, device IP, stream URL, raw ADC values, and live servo angles.

## Hardware Caveats

- SG90 servos should use an external 5 V power source. Tie the servo ground to ESP32 ground.
- The default sketch profile targets an ESP32 WROVER/dev-board style setup because it leaves ADC1 pins free for reliable potentiometer reads while Wi-Fi is active.
- AI-Thinker ESP32-CAM can stream video well, but direct dual potentiometer input is not ideal because its practical free analog pins are ADC2-based and ADC2 conflicts with Wi-Fi. Use an external ADC if you need that board specifically.

## Wiring

### Recommended profile: ESP32 WROVER/dev board + OV2640

| Function | Pin |
|---|---|
| Potentiometer 1 wiper (pan) | GPIO32 |
| Potentiometer 2 wiper (tilt) | GPIO33 |
| Pan servo signal | GPIO12 |
| Tilt servo signal | GPIO13 |
| Camera XCLK | GPIO21 |
| Camera SIOD | GPIO26 |
| Camera SIOC | GPIO27 |
| Camera Y9 | GPIO35 |
| Camera Y8 | GPIO34 |
| Camera Y7 | GPIO39 |
| Camera Y6 | GPIO36 |
| Camera Y5 | GPIO19 |
| Camera Y4 | GPIO18 |
| Camera Y3 | GPIO5 |
| Camera Y2 | GPIO4 |
| Camera VSYNC | GPIO25 |
| Camera HREF | GPIO23 |
| Camera PCLK | GPIO22 |

Potentiometers:
- One outside leg to `3.3V`
- The other outside leg to `GND`
- Center wiper to the configured GPIO

Servos:
- Servo signal wire to the configured GPIO
- Servo power to external regulated `5V`
- Servo ground to external supply ground and ESP32 `GND`

### AI-Thinker ESP32-CAM profile

The sketch includes the official AI-Thinker camera pin map. For direct potentiometer wiring, however, this board is not the best choice while Wi-Fi streaming is active. If you must use AI-Thinker, keep the camera profile and move the potentiometers to an external ADC.

## Required Libraries

Arduino IDE / PlatformIO:
- `ESP32 Arduino Core` by Espressif
- `ESP32Servo` by Kevin Harrington / John K. Bennett / RoboticsBrno

Included with the ESP32 core:
- `WiFi.h`
- `esp_camera.h`
- `esp_http_server.h`

Python side:
- `flask`
- `mediapipe`
- `opencv-python`
- `pyserial`

## Upload Steps

### Arduino IDE

1. Install the ESP32 board package from Espressif in Boards Manager.
2. Install the `ESP32Servo` library from Library Manager.
3. Open `esp32_security_camera.ino`.
4. Enter your Wi-Fi SSID and password near the top of the file.
5. For the default full-feature setup, select an ESP32 WROVER/dev-board target.
6. Upload the sketch and open Serial Monitor at `115200`.
7. After Wi-Fi connects, open the printed stream URL in a browser.

### PlatformIO

1. Open the folder in PlatformIO.
2. Update Wi-Fi credentials in `esp32_security_camera.ino`.
3. Build the default recommended environment:
   - `pio run -e esp32_wrover`
4. Upload it:
   - `pio run -e esp32_wrover -t upload`
5. Monitor serial output:
   - `pio device monitor -b 115200`
6. For AI-Thinker hardware, use `esp32cam_ai_thinker`.

## Python Camera Client

After the ESP32 prints its IP address and stream URL, install the Python dependencies:

```bash
python -m pip install -r requirements.txt
```

Run the OpenCV + MediaPipe client against the ESP32 stream:

```bash
python first_project.py --stream-url http://192.168.1.50/stream
```

Optional serial output:

```bash
python first_project.py --stream-url http://192.168.1.50/stream --serial-port COM4
```

Notes:
- Replace `192.168.1.50` with the actual IP shown by the ESP32 on Serial Monitor.
- On Linux, the serial port will usually look like `/dev/ttyACM0` or `/dev/ttyUSB0`.
- If `mediapipe` is not installed, the script still runs motion detection and skips pose detection.

## Web App Viewer

Start the browser viewer:

```bash
python web_app.py
```

Then open:

```text
http://localhost:5000
```

The page lets you enter the ESP32 stream URL and displays the live feed directly from `/stream`.

## Troubleshooting

- If the board boots but servos twitch or the ESP32 resets, the servo power supply is inadequate or the grounds are not common.
- If the stream fails to load, confirm the ESP32 printed an IP address and that your phone or computer is on the same network.
- If `first_project.py` cannot open the stream, paste the exact `/stream` URL into a browser first and confirm it loads there.
- If the web app page loads but the camera area stays blank, verify the browser can reach the ESP32 stream URL directly.
- If potentiometer values jump or stick on AI-Thinker ESP32-CAM, that is expected from ADC2 while Wi-Fi is active; switch boards or use an external ADC.
- If the camera init fails, re-check the selected board profile and camera wiring.
- If flashing fails on AI-Thinker with peripherals attached, disconnect anything on strapping-sensitive GPIOs during upload.
