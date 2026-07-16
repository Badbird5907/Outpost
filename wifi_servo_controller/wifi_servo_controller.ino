#include <Arduino.h>
#include <ESP32Servo.h>
#include <Network.h>
#include <WiFi.h>

#include <ctype.h>
#include <errno.h>
#include <stdlib.h>

#include "secrets.h"

#if !defined(ARDUINO_ARCH_ESP32)
#error "This sketch requires an ESP32 board. Select an ESP32-S3 board in Arduino IDE or arduino-cli."
#endif

static const uint8_t SERVO_PIN = 5;
static const uint32_t SERVO_PWM_HZ = 50;

// Calibrate these values for the specific continuous-rotation servo. With the
// current mechanism, the minimum pulse rotates clockwise. Toggle
// SERVO_REVERSE_DIRECTION if clockwise and counterclockwise are reversed.
static const uint16_t SERVO_MIN_PULSE_US = 1000;
static const uint16_t SERVO_STOP_PULSE_US = 1500;
static const uint16_t SERVO_MAX_PULSE_US = 2000;
static const bool SERVO_REVERSE_DIRECTION = false;
static const int16_t SERVO_MAX_SPEED_PERCENT = 100;
static const int32_t SERVO_SPEED_SCALE = 1000;
static const uint16_t SERVO_SLEW_RATE_PERCENT_PER_SECOND = 200;

static const uint16_t SERVER_PORT = 4242;
static const uint32_t WIFI_RETRY_INTERVAL_MS = 5000;
static const size_t MAX_COMMAND_BYTES = 64;
static const size_t MAX_BYTES_PER_LOOP = 256;

NetworkServer server(SERVER_PORT);
NetworkClient active_client;
Servo servo;

static bool server_started = false;
static bool wifi_was_connected = false;
static bool has_active_client = false;
static int32_t target_speed_milli_percent = 0;
static int32_t applied_speed_milli_percent = 0;
static uint32_t last_slew_update_ms = 0;
static uint32_t last_wifi_attempt_ms = 0;

static char command_buffer[MAX_COMMAND_BYTES + 1];
static size_t command_length = 0;
static bool discarding_oversized_command = false;

static uint16_t pulseFromSpeed(int32_t speed_milli_percent) {
  const int32_t max_speed_milli_percent =
      SERVO_MAX_SPEED_PERCENT * SERVO_SPEED_SCALE;

  if (SERVO_REVERSE_DIRECTION) {
    speed_milli_percent = -speed_milli_percent;
  }

  if (speed_milli_percent < 0) {
    const uint32_t magnitude = (uint32_t)(-speed_milli_percent);
    const uint32_t pulse_span = SERVO_STOP_PULSE_US - SERVO_MIN_PULSE_US;
    return SERVO_STOP_PULSE_US -
           (uint16_t)((pulse_span * magnitude) / max_speed_milli_percent);
  }

  const uint32_t magnitude = (uint32_t)speed_milli_percent;
  const uint32_t pulse_span = SERVO_MAX_PULSE_US - SERVO_STOP_PULSE_US;
  return SERVO_STOP_PULSE_US +
         (uint16_t)((pulse_span * magnitude) / max_speed_milli_percent);
}

static bool ensureServoAttached() {
  if (servo.attached()) {
    return true;
  }

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  servo.setPeriodHertz(SERVO_PWM_HZ);
  servo.attach(SERVO_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  if (!servo.attached()) {
    Serial.println("Failed to attach ESP32Servo output.");
    return false;
  }

  applied_speed_milli_percent = 0;
  servo.writeMicroseconds(SERVO_STOP_PULSE_US);
  last_slew_update_ms = millis();
  Serial.println("Servo PWM attached at stop pulse.");
  return true;
}

static bool setTargetSpeed(int16_t signed_speed_percent) {
  if (signed_speed_percent != 0 && !ensureServoAttached()) {
    return false;
  }

  target_speed_milli_percent =
      (int32_t)signed_speed_percent * SERVO_SPEED_SCALE;
  last_slew_update_ms = millis();

  Serial.print("Servo target: ");
  if (signed_speed_percent < 0) {
    Serial.print("CW ");
    Serial.print(-signed_speed_percent);
    Serial.println("%");
  } else if (signed_speed_percent > 0) {
    Serial.print("CCW ");
    Serial.print(signed_speed_percent);
    Serial.println("%");
  } else {
    Serial.println("STOP");
  }

  return true;
}

static void serviceServoSlew() {
  if (!servo.attached() ||
      applied_speed_milli_percent == target_speed_milli_percent) {
    return;
  }

  const uint32_t now_ms = millis();
  const uint32_t elapsed_ms = now_ms - last_slew_update_ms;
  if (elapsed_ms == 0) {
    return;
  }
  last_slew_update_ms = now_ms;

  const int32_t difference =
      target_speed_milli_percent - applied_speed_milli_percent;
  const uint64_t max_change =
      (uint64_t)SERVO_SLEW_RATE_PERCENT_PER_SECOND * elapsed_ms;
  const uint32_t magnitude =
      difference < 0 ? (uint32_t)(-difference) : (uint32_t)difference;

  if ((uint64_t)magnitude <= max_change) {
    applied_speed_milli_percent = target_speed_milli_percent;
  } else if (difference < 0) {
    applied_speed_milli_percent -= (int32_t)max_change;
  } else {
    applied_speed_milli_percent += (int32_t)max_change;
  }

  servo.writeMicroseconds(pulseFromSpeed(applied_speed_milli_percent));
}

static void forceServoStop() {
  target_speed_milli_percent = 0;
  applied_speed_milli_percent = 0;
  if (servo.attached()) {
    servo.writeMicroseconds(SERVO_STOP_PULSE_US);
  }
}

static void resetCommandBuffer() {
  command_length = 0;
  discarding_oversized_command = false;
}

static void sendLine(NetworkClient &client, const char *line) {
  client.print(line);
  client.write('\n');
}

static void sendError(const char *code) {
  active_client.print("ERR ");
  active_client.print(code);
  active_client.write('\n');
}

static bool tokenEquals(const char *actual, const char *expected) {
  while (*actual != '\0' && *expected != '\0') {
    if (toupper((unsigned char)*actual) != toupper((unsigned char)*expected)) {
      return false;
    }
    ++actual;
    ++expected;
  }

  return *actual == '\0' && *expected == '\0';
}

static bool parseInteger(const char *token, long &value) {
  if (token == nullptr || *token == '\0') {
    return false;
  }

  errno = 0;
  char *end = nullptr;
  const long parsed = strtol(token, &end, 10);
  if (errno == ERANGE || end == token || *end != '\0') {
    return false;
  }

  value = parsed;
  return true;
}

static void sendServoTargetState() {
  const int16_t speed_percent =
      (int16_t)(target_speed_milli_percent / SERVO_SPEED_SCALE);

  if (speed_percent == 0) {
    sendLine(active_client, "OK SERVO STOP");
    return;
  }

  active_client.print("OK SERVO ");
  if (speed_percent < 0) {
    active_client.print("CW ");
    active_client.print(-speed_percent);
  } else {
    active_client.print("CCW ");
    active_client.print(speed_percent);
  }
  active_client.write('\n');
}

static void handleServoCommand(char *action, char *argument1,
                               char *argument2, char *extra) {
  if (action == nullptr) {
    sendError("BAD_ARGUMENT");
    return;
  }

  if (tokenEquals(action, "STOP")) {
    if (argument1 != nullptr || argument2 != nullptr || extra != nullptr) {
      sendError("BAD_ARGUMENT");
      return;
    }

    setTargetSpeed(0);
    sendServoTargetState();
    return;
  }

  if (!tokenEquals(action, "MOVE")) {
    sendError("BAD_COMMAND");
    return;
  }

  long requested_speed = 0;
  if (argument1 == nullptr || !parseInteger(argument2, requested_speed) ||
      extra != nullptr) {
    sendError("BAD_ARGUMENT");
    return;
  }

  if (requested_speed < 0 || requested_speed > SERVO_MAX_SPEED_PERCENT) {
    sendError("RANGE");
    return;
  }

  int16_t signed_speed = (int16_t)requested_speed;
  // The current mechanism rotates clockwise at the minimum pulse.
  if (tokenEquals(argument1, "CW")) {
    signed_speed = -signed_speed;
  } else if (!tokenEquals(argument1, "CCW")) {
    sendError("BAD_ARGUMENT");
    return;
  }

  if (!setTargetSpeed(signed_speed)) {
    sendError("HARDWARE");
    return;
  }

  sendServoTargetState();
}

static void handleCommand(char *line) {
  char *save = nullptr;
  char *command = strtok_r(line, " \t", &save);
  if (command == nullptr) {
    return;
  }

  char *arg1 = strtok_r(nullptr, " \t", &save);
  char *arg2 = strtok_r(nullptr, " \t", &save);
  char *arg3 = strtok_r(nullptr, " \t", &save);
  char *arg4 = strtok_r(nullptr, " \t", &save);

  if (tokenEquals(command, "PING")) {
    if (arg1 != nullptr || arg2 != nullptr || arg3 != nullptr ||
        arg4 != nullptr) {
      sendError("BAD_ARGUMENT");
    } else {
      sendLine(active_client, "OK PONG");
    }
    return;
  }

  if (tokenEquals(command, "SERVO")) {
    handleServoCommand(arg1, arg2, arg3, arg4);
    return;
  }

  sendError("BAD_COMMAND");
}

static void handleIncomingByte(char value) {
  if (value == '\r') {
    return;
  }

  if (value == '\n') {
    if (discarding_oversized_command) {
      sendError("LINE_TOO_LONG");
    } else if (command_length > 0) {
      command_buffer[command_length] = '\0';
      handleCommand(command_buffer);
    }

    resetCommandBuffer();
    return;
  }

  if (discarding_oversized_command) {
    return;
  }

  if (command_length >= MAX_COMMAND_BYTES) {
    discarding_oversized_command = true;
    return;
  }

  command_buffer[command_length++] = value;
}

static void releaseActiveClient(const char *reason) {
  if (has_active_client) {
    active_client.stop();
    has_active_client = false;
    Serial.print("TCP client disconnected: ");
    Serial.println(reason);
  }

  resetCommandBuffer();
  forceServoStop();
  Serial.println("Servo stopped immediately after connection loss.");
}

static void serviceActiveClient() {
  if (!has_active_client) {
    return;
  }

  size_t processed = 0;
  while (active_client.available() > 0 && processed < MAX_BYTES_PER_LOOP) {
    handleIncomingByte((char)active_client.read());
    ++processed;
  }

  if (!active_client.connected() && active_client.available() == 0) {
    releaseActiveClient("peer closed connection");
  }
}

static void acceptClient() {
  if (!server_started) {
    return;
  }

  NetworkClient incoming = server.accept();
  if (!incoming) {
    return;
  }

  incoming.setNoDelay(true);
  if (has_active_client) {
    sendLine(incoming, "ERR BUSY");
    incoming.stop();
    Serial.println("Rejected additional TCP client.");
    return;
  }

  active_client = incoming;
  has_active_client = true;
  resetCommandBuffer();
  sendLine(active_client, "OK READY 2");
  Serial.print("TCP client connected from ");
  Serial.println(active_client.remoteIP());
}

static void handleWiFiConnected() {
  Serial.println();
  Serial.println("Wi-Fi connected.");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  Serial.print("TCP port: ");
  Serial.println(SERVER_PORT);

  server.begin();
  server_started = true;
  Serial.println("TCP command server listening.");
}

static void handleWiFiDisconnected() {
  Serial.println("Wi-Fi disconnected.");
  releaseActiveClient("Wi-Fi disconnected");

  if (server_started) {
    server.end();
    server_started = false;
  }
}

static void startWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  Serial.print("Connecting to Wi-Fi SSID: ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  last_wifi_attempt_ms = millis();
}

void setup() {
  // Keep the signal inactive until the first non-zero move command. An
  // external pull-down is still needed while the ESP32 itself is in reset.
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  Serial.begin(115200);
  delay(250);

  Serial.println();
  Serial.println("ESP32-S3 Wi-Fi continuous-servo controller");
  Serial.print("Servo signal pin: GPIO");
  Serial.println(SERVO_PIN);
  Serial.print("Servo slew rate: ");
  Serial.print(SERVO_SLEW_RATE_PERCENT_PER_SECOND);
  Serial.println(" percent/second");
  Serial.println("Servo PWM remains inactive until the first move command.");

  startWiFi();
}

void loop() {
  serviceServoSlew();

  const bool wifi_connected = WiFi.status() == WL_CONNECTED;

  if (wifi_connected && !wifi_was_connected) {
    handleWiFiConnected();
  } else if (!wifi_connected && wifi_was_connected) {
    handleWiFiDisconnected();
  }
  wifi_was_connected = wifi_connected;

  if (!wifi_connected) {
    const uint32_t now_ms = millis();
    if (now_ms - last_wifi_attempt_ms >= WIFI_RETRY_INTERVAL_MS) {
      Serial.println("Retrying Wi-Fi connection...");
      WiFi.reconnect();
      last_wifi_attempt_ms = now_ms;
    }
    delay(10);
    return;
  }

  serviceActiveClient();
  acceptClient();
  delay(2);
}
