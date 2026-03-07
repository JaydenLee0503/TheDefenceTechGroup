/*
  ESP32 Security Camera with Pan/Tilt Control

  Features:
  - MJPEG live stream over HTTP
  - Two potentiometers for manual pan/tilt control
  - Two SG90-style servos for camera movement
  - Non-blocking control loop using millis()
  - Serial debug output for Wi-Fi, stream URL, ADC values, and servo angles

  Hardware note:
  - Use a separate 5 V supply for servos. Do not power SG90 servos directly from
    the ESP32 3.3 V rail. Always connect grounds together.
  - The default board profile is a WROVER/dev-board style ESP32 with an OV2640
    camera wiring similar to the official WROVER-KIT profile.
  - AI-Thinker ESP32-CAM is also included, but direct analog potentiometers are
    not ideal there because its practical free analog pins are on ADC2, which
    conflicts with Wi-Fi. For full streaming + analog controls, prefer the
    default profile or add an external ADC.
*/

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include <ESP32Servo.h>

// ---------------------------------------------------------------------------
// Board profile selection
// ---------------------------------------------------------------------------
#define BOARD_PROFILE_WROVER_KIT 1
#define BOARD_PROFILE_AI_THINKER 2

#ifndef BOARD_PROFILE
#define BOARD_PROFILE BOARD_PROFILE_WROVER_KIT
#endif

// ---------------------------------------------------------------------------
// Wi-Fi configuration
// ---------------------------------------------------------------------------
const char *WIFI_SSID = "YOUR_WIFI_SSID";
const char *WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// ---------------------------------------------------------------------------
// Global tuning constants
// ---------------------------------------------------------------------------
constexpr uint32_t POT_UPDATE_INTERVAL_MS = 30;
constexpr uint32_t DEBUG_INTERVAL_MS = 1000;
constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 10000;
constexpr uint16_t ADC_MAX_VALUE = 4095;
constexpr uint8_t ADC_SAMPLES_PER_READ = 8;
constexpr float POT_SMOOTHING_ALPHA = 0.20f;
constexpr uint16_t POT_RAW_DEADZONE = 12;
constexpr uint8_t SERVO_DEADZONE_DEGREES = 2;
constexpr int SERVO_PULSE_MIN_US = 500;
constexpr int SERVO_PULSE_MAX_US = 2400;

// ---------------------------------------------------------------------------
// Optional axis inversion
// ---------------------------------------------------------------------------
constexpr bool INVERT_PAN_AXIS = false;
constexpr bool INVERT_TILT_AXIS = true;

// ---------------------------------------------------------------------------
// Board-specific pin configuration
// ---------------------------------------------------------------------------
#if BOARD_PROFILE == BOARD_PROFILE_WROVER_KIT
const char *BOARD_PROFILE_NAME = "ESP32 WROVER / dev board with OV2640";

// Potentiometers on ADC1 pins: recommended for Wi-Fi + streaming.
constexpr int POTENTIOMETER_PAN_PIN = 32;
constexpr int POTENTIOMETER_TILT_PIN = 33;

// Servo output pins.
constexpr int SERVO_PAN_PIN = 12;
constexpr int SERVO_TILT_PIN = 13;

// Servo travel limits.
constexpr int PAN_MIN_ANGLE = 15;
constexpr int PAN_MAX_ANGLE = 165;
constexpr int TILT_MIN_ANGLE = 25;
constexpr int TILT_MAX_ANGLE = 155;

// OV2640 camera wiring similar to the official ESP32 WROVER-KIT example.
constexpr int CAM_PIN_PWDN = -1;
constexpr int CAM_PIN_RESET = -1;
constexpr int CAM_PIN_XCLK = 21;
constexpr int CAM_PIN_SIOD = 26;
constexpr int CAM_PIN_SIOC = 27;

constexpr int CAM_PIN_Y9 = 35;
constexpr int CAM_PIN_Y8 = 34;
constexpr int CAM_PIN_Y7 = 39;
constexpr int CAM_PIN_Y6 = 36;
constexpr int CAM_PIN_Y5 = 19;
constexpr int CAM_PIN_Y4 = 18;
constexpr int CAM_PIN_Y3 = 5;
constexpr int CAM_PIN_Y2 = 4;
constexpr int CAM_PIN_VSYNC = 25;
constexpr int CAM_PIN_HREF = 23;
constexpr int CAM_PIN_PCLK = 22;

#elif BOARD_PROFILE == BOARD_PROFILE_AI_THINKER
const char *BOARD_PROFILE_NAME = "AI-Thinker ESP32-CAM";

// AI-Thinker warning:
// These are ADC2 pins, so direct analog reads are unreliable while Wi-Fi is
// active. The rest of the sketch still works, but for full analog pan/tilt
// control while streaming you should use an external ADC or a different ESP32
// board with free ADC1 pins.
constexpr int POTENTIOMETER_PAN_PIN = 12;
constexpr int POTENTIOMETER_TILT_PIN = 13;

// Free GPIO options are limited on AI-Thinker; verify your wiring carefully.
// GPIO15 is a strapping pin, so disconnect servo signal wires if you hit boot
// problems during flashing.
constexpr int SERVO_PAN_PIN = 14;
constexpr int SERVO_TILT_PIN = 15;

constexpr int PAN_MIN_ANGLE = 15;
constexpr int PAN_MAX_ANGLE = 165;
constexpr int TILT_MIN_ANGLE = 25;
constexpr int TILT_MAX_ANGLE = 155;

constexpr int CAM_PIN_PWDN = 32;
constexpr int CAM_PIN_RESET = -1;
constexpr int CAM_PIN_XCLK = 0;
constexpr int CAM_PIN_SIOD = 26;
constexpr int CAM_PIN_SIOC = 27;

constexpr int CAM_PIN_Y9 = 35;
constexpr int CAM_PIN_Y8 = 34;
constexpr int CAM_PIN_Y7 = 39;
constexpr int CAM_PIN_Y6 = 36;
constexpr int CAM_PIN_Y5 = 21;
constexpr int CAM_PIN_Y4 = 19;
constexpr int CAM_PIN_Y3 = 18;
constexpr int CAM_PIN_Y2 = 5;
constexpr int CAM_PIN_VSYNC = 25;
constexpr int CAM_PIN_HREF = 23;
constexpr int CAM_PIN_PCLK = 22;

#else
#error Unsupported BOARD_PROFILE value.
#endif

// ---------------------------------------------------------------------------
// Axis state
// ---------------------------------------------------------------------------
struct AxisState {
  const char *name;
  int potPin;
  int servoPin;
  int minAngle;
  int maxAngle;
  bool inverted;
  uint16_t rawValue;
  float smoothedValue;
  int targetAngle;
  int writtenAngle;
  bool initialized;
  Servo servo;
};

AxisState panAxis = {
    "Pan",
    POTENTIOMETER_PAN_PIN,
    SERVO_PAN_PIN,
    PAN_MIN_ANGLE,
    PAN_MAX_ANGLE,
    INVERT_PAN_AXIS,
    0,
    0.0f,
    (PAN_MIN_ANGLE + PAN_MAX_ANGLE) / 2,
    (PAN_MIN_ANGLE + PAN_MAX_ANGLE) / 2,
    false,
    Servo()};

AxisState tiltAxis = {
    "Tilt",
    POTENTIOMETER_TILT_PIN,
    SERVO_TILT_PIN,
    TILT_MIN_ANGLE,
    TILT_MAX_ANGLE,
    INVERT_TILT_AXIS,
    0,
    0.0f,
    (TILT_MIN_ANGLE + TILT_MAX_ANGLE) / 2,
    (TILT_MIN_ANGLE + TILT_MAX_ANGLE) / 2,
    false,
    Servo()};

// ---------------------------------------------------------------------------
// Runtime state
// ---------------------------------------------------------------------------
httpd_handle_t cameraHttpServer = nullptr;
bool cameraReady = false;
bool streamServerStarted = false;
bool wifiConnected = false;
bool aiThinkerPotWarningPrinted = false;

uint32_t lastPotUpdateMs = 0;
uint32_t lastDebugMs = 0;
uint32_t lastWifiRetryMs = 0;

// ---------------------------------------------------------------------------
// HTTP stream assets
// ---------------------------------------------------------------------------
static const char *INDEX_HTML PROGMEM = R"rawliteral(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>ESP32 Security Camera</title>
  <style>
    body { font-family: Arial, sans-serif; margin: 0; background: #111; color: #f2f2f2; }
    main { padding: 1rem; max-width: 960px; margin: 0 auto; }
    h1 { margin-top: 0; }
    img { width: 100%; max-width: 900px; border: 2px solid #333; border-radius: 8px; }
    .meta { color: #bcbcbc; }
  </style>
</head>
<body>
  <main>
    <h1>ESP32 Security Camera</h1>
    <p class="meta">Live MJPEG stream from <code>/stream</code></p>
    <img src="/stream" alt="ESP32 live stream">
  </main>
</body>
</html>
)rawliteral";

static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
static const char *STREAM_BOUNDARY = "\r\n--frame\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// ---------------------------------------------------------------------------
// Forward declarations
// ---------------------------------------------------------------------------
void setupWiFi();
void handleWiFi();
bool setupCamera();
void startCameraServer();
void setupServos();
void readPotentiometers();
void updatePanTilt();
void printDebugInfo();
uint16_t readAveragedAnalog(int pin);
int mapAnalogToAngle(float smoothedValue, int minAngle, int maxAngle, bool invertAxis);
int clampAngle(int angle, int minAngle, int maxAngle);
const char *wifiStatusToText(wl_status_t status);
void logStreamUrl();

// ---------------------------------------------------------------------------
// Utility helpers
// ---------------------------------------------------------------------------
int clampAngle(int angle, int minAngle, int maxAngle) {
  return constrain(angle, minAngle, maxAngle);
}

uint16_t readAveragedAnalog(int pin) {
  uint32_t total = 0;
  for (uint8_t sample = 0; sample < ADC_SAMPLES_PER_READ; ++sample) {
    total += analogRead(pin);
  }
  return static_cast<uint16_t>(total / ADC_SAMPLES_PER_READ);
}

int mapAnalogToAngle(float smoothedValue, int minAngle, int maxAngle, bool invertAxis) {
  float normalized = smoothedValue / static_cast<float>(ADC_MAX_VALUE);
  normalized = constrain(normalized, 0.0f, 1.0f);

  if (invertAxis) {
    normalized = 1.0f - normalized;
  }

  const float angleRange = static_cast<float>(maxAngle - minAngle);
  const int mappedAngle = static_cast<int>(roundf(minAngle + normalized * angleRange));
  return clampAngle(mappedAngle, minAngle, maxAngle);
}

const char *wifiStatusToText(wl_status_t status) {
  switch (status) {
    case WL_CONNECTED:
      return "CONNECTED";
    case WL_NO_SSID_AVAIL:
      return "SSID_NOT_FOUND";
    case WL_CONNECT_FAILED:
      return "CONNECT_FAILED";
    case WL_CONNECTION_LOST:
      return "CONNECTION_LOST";
    case WL_DISCONNECTED:
      return "DISCONNECTED";
    case WL_IDLE_STATUS:
      return "IDLE";
    default:
      return "UNKNOWN";
  }
}

void logStreamUrl() {
  Serial.printf("[Stream] URL: http://%s/stream\n", WiFi.localIP().toString().c_str());
}

// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------
static esp_err_t indexHandler(httpd_req_t *request) {
  httpd_resp_set_type(request, "text/html");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");
  return httpd_resp_send(request, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t streamHandler(httpd_req_t *request) {
  esp_err_t result = httpd_resp_set_type(request, STREAM_CONTENT_TYPE);
  if (result != ESP_OK) {
    return result;
  }

  httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(request, "Cache-Control", "no-store");

  while (true) {
    camera_fb_t *frameBuffer = esp_camera_fb_get();
    if (frameBuffer == nullptr) {
      Serial.println("[Camera] Frame capture failed.");
      return ESP_FAIL;
    }

    char headerBuffer[64];
    const size_t headerLength = snprintf(
        headerBuffer, sizeof(headerBuffer), STREAM_PART, frameBuffer->len);

    result = httpd_resp_send_chunk(request, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(request, headerBuffer, headerLength);
    }
    if (result == ESP_OK) {
      result = httpd_resp_send_chunk(
          request,
          reinterpret_cast<const char *>(frameBuffer->buf),
          frameBuffer->len);
    }

    esp_camera_fb_return(frameBuffer);

    if (result != ESP_OK) {
      break;
    }

    vTaskDelay(1);
  }

  return result;
}

void startCameraServer() {
  if (streamServerStarted) {
    return;
  }

  httpd_config_t httpConfig = HTTPD_DEFAULT_CONFIG();
  httpConfig.server_port = 80;
  httpConfig.ctrl_port = 32768;
  httpConfig.max_uri_handlers = 8;
  httpConfig.recv_wait_timeout = 10;
  httpConfig.send_wait_timeout = 10;

  if (httpd_start(&cameraHttpServer, &httpConfig) != ESP_OK) {
    Serial.println("[HTTP] Failed to start camera HTTP server.");
    return;
  }

  httpd_uri_t indexUri = {};
  indexUri.uri = "/";
  indexUri.method = HTTP_GET;
  indexUri.handler = indexHandler;
  indexUri.user_ctx = nullptr;

  httpd_uri_t streamUri = {};
  streamUri.uri = "/stream";
  streamUri.method = HTTP_GET;
  streamUri.handler = streamHandler;
  streamUri.user_ctx = nullptr;

  httpd_register_uri_handler(cameraHttpServer, &indexUri);
  httpd_register_uri_handler(cameraHttpServer, &streamUri);

  streamServerStarted = true;
  Serial.println("[HTTP] Camera stream server started.");
}

// ---------------------------------------------------------------------------
// Setup routines
// ---------------------------------------------------------------------------
void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  lastWifiRetryMs = millis();

  Serial.printf("[WiFi] Connecting to SSID \"%s\"...\n", WIFI_SSID);
}

bool setupCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_Y2;
  config.pin_d1 = CAM_PIN_Y3;
  config.pin_d2 = CAM_PIN_Y4;
  config.pin_d3 = CAM_PIN_Y5;
  config.pin_d4 = CAM_PIN_Y6;
  config.pin_d5 = CAM_PIN_Y7;
  config.pin_d6 = CAM_PIN_Y8;
  config.pin_d7 = CAM_PIN_Y9;
  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;
  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;
  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = psramFound() ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
  config.jpeg_quality = psramFound() ? 12 : 16;
  config.fb_count = psramFound() ? 2 : 1;
#ifdef CAMERA_FB_IN_PSRAM
  config.fb_location = CAMERA_FB_IN_PSRAM;
#endif
#ifdef CAMERA_GRAB_LATEST
  config.grab_mode = CAMERA_GRAB_LATEST;
#endif

  const esp_err_t cameraError = esp_camera_init(&config);
  if (cameraError != ESP_OK) {
    Serial.printf("[Camera] Initialization failed. Error: 0x%X\n", cameraError);
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor != nullptr) {
#if BOARD_PROFILE == BOARD_PROFILE_AI_THINKER
    sensor->set_vflip(sensor, 1);
    sensor->set_hmirror(sensor, 1);
#endif
    sensor->set_framesize(sensor, psramFound() ? FRAMESIZE_VGA : FRAMESIZE_QVGA);
  }

  Serial.println("[Camera] Camera initialized successfully.");
  return true;
}

void setupServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  panAxis.servo.setPeriodHertz(50);
  tiltAxis.servo.setPeriodHertz(50);

  panAxis.servo.attach(panAxis.servoPin, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
  tiltAxis.servo.attach(tiltAxis.servoPin, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);

  if (!panAxis.servo.attached() || !tiltAxis.servo.attached()) {
    Serial.println("[Servo] Warning: one or more servo channels failed to attach.");
  }

  panAxis.writtenAngle = clampAngle(panAxis.targetAngle, panAxis.minAngle, panAxis.maxAngle);
  tiltAxis.writtenAngle = clampAngle(tiltAxis.targetAngle, tiltAxis.minAngle, tiltAxis.maxAngle);

  panAxis.servo.write(panAxis.writtenAngle);
  tiltAxis.servo.write(tiltAxis.writtenAngle);

  Serial.printf("[Servo] Pan on GPIO%d, Tilt on GPIO%d\n", panAxis.servoPin, tiltAxis.servoPin);
}

// ---------------------------------------------------------------------------
// Loop routines
// ---------------------------------------------------------------------------
void handleWiFi() {
  const wl_status_t currentStatus = WiFi.status();
  const bool connectedNow = (currentStatus == WL_CONNECTED);

  if (connectedNow && !wifiConnected) {
    wifiConnected = true;
    Serial.printf("[WiFi] Connected. IP address: %s\n", WiFi.localIP().toString().c_str());

    if (cameraReady && !streamServerStarted) {
      startCameraServer();
    }

    if (streamServerStarted) {
      logStreamUrl();
    }
  } else if (!connectedNow && wifiConnected) {
    wifiConnected = false;
    Serial.printf("[WiFi] Disconnected. Status: %s\n", wifiStatusToText(currentStatus));
  }

  if (!connectedNow && millis() - lastWifiRetryMs >= WIFI_RETRY_INTERVAL_MS) {
    Serial.printf("[WiFi] Retrying connection to \"%s\"...\n", WIFI_SSID);
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    lastWifiRetryMs = millis();
  }
}

void readPotentiometers() {
#if BOARD_PROFILE == BOARD_PROFILE_AI_THINKER
  if (!aiThinkerPotWarningPrinted && WiFi.status() == WL_CONNECTED) {
    Serial.println(
        "[ADC] AI-Thinker note: direct potentiometer reads use ADC2 pins and are not "
        "reliable while Wi-Fi is active. Use an external ADC for production use.");
    aiThinkerPotWarningPrinted = true;
  }
#endif

  AxisState *axes[2] = {&panAxis, &tiltAxis};

  for (AxisState *axis : axes) {
    const uint16_t rawReading = readAveragedAnalog(axis->potPin);
    axis->rawValue = rawReading;

    if (!axis->initialized) {
      axis->smoothedValue = static_cast<float>(rawReading);
      axis->initialized = true;
      continue;
    }

    const float difference = fabsf(static_cast<float>(rawReading) - axis->smoothedValue);
    if (difference < static_cast<float>(POT_RAW_DEADZONE)) {
      continue;
    }

    axis->smoothedValue += POT_SMOOTHING_ALPHA * (static_cast<float>(rawReading) - axis->smoothedValue);
  }
}

void updatePanTilt() {
  AxisState *axes[2] = {&panAxis, &tiltAxis};

  for (AxisState *axis : axes) {
    axis->targetAngle = mapAnalogToAngle(
        axis->smoothedValue, axis->minAngle, axis->maxAngle, axis->inverted);

    if (abs(axis->targetAngle - axis->writtenAngle) >= SERVO_DEADZONE_DEGREES) {
      axis->writtenAngle = clampAngle(axis->targetAngle, axis->minAngle, axis->maxAngle);
      axis->servo.write(axis->writtenAngle);
    }
  }
}

void printDebugInfo() {
  const wl_status_t wifiStatus = WiFi.status();

  Serial.printf(
      "[Debug] WiFi=%s | Pan raw=%u smooth=%.1f angle=%d | Tilt raw=%u smooth=%.1f angle=%d\n",
      wifiStatusToText(wifiStatus),
      panAxis.rawValue,
      panAxis.smoothedValue,
      panAxis.writtenAngle,
      tiltAxis.rawValue,
      tiltAxis.smoothedValue,
      tiltAxis.writtenAngle);

  if (wifiStatus == WL_CONNECTED && streamServerStarted) {
    logStreamUrl();
  }
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("==================================================");
  Serial.println("ESP32 Security Camera Boot");
  Serial.printf("Board profile: %s\n", BOARD_PROFILE_NAME);
  Serial.println("==================================================");

  analogReadResolution(12);
  analogSetPinAttenuation(POTENTIOMETER_PAN_PIN, ADC_11db);
  analogSetPinAttenuation(POTENTIOMETER_TILT_PIN, ADC_11db);
  pinMode(POTENTIOMETER_PAN_PIN, INPUT);
  pinMode(POTENTIOMETER_TILT_PIN, INPUT);

  setupServos();
  cameraReady = setupCamera();
  setupWiFi();

  lastPotUpdateMs = millis();
  lastDebugMs = millis();
}

void loop() {
  handleWiFi();

  const uint32_t now = millis();

  if (now - lastPotUpdateMs >= POT_UPDATE_INTERVAL_MS) {
    lastPotUpdateMs = now;
    readPotentiometers();
    updatePanTilt();
  }

  if (now - lastDebugMs >= DEBUG_INTERVAL_MS) {
    lastDebugMs = now;
    printDebugInfo();
  }
}
