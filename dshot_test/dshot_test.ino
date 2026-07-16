#include <Arduino.h>
#include <DShotRMT.h>

#if !defined(ARDUINO_ARCH_ESP32)
#error "This sketch requires an ESP32 board. Select an ESP32-S3 board in Arduino IDE or arduino-cli."
#endif

// GPIO20 is fine when you are using an external UART serial line.
// Avoid GPIO19/GPIO20 only when using ESP32-S3 native USB.
static const gpio_num_t MOTOR_PIN = GPIO_NUM_20;
static const dshot_mode_t DSHOT_MODE = DSHOT600;
static const bool BIDIRECTIONAL_DSHOT = false;
static const uint32_t COMMAND_PERIOD_US = 500;  // 2 kHz
static const float ARM_HIGH_PERCENT = 15.0f;
static const float ARM_LOW_PERCENT = 14.0f;
static const float RUN_PERCENT = 15.0f;
static const uint32_t ARM_STEP_MS = 2000;

DShotRMT motor(MOTOR_PIN, DSHOT_MODE, BIDIRECTIONAL_DSHOT);

static uint16_t throttle = 0;

static uint16_t throttleFromPercent(float percent) {
  if (percent <= 0.0f) {
    return 0;
  }

  if (percent > 100.0f) {
    percent = 100.0f;
  }

  return DSHOT_THROTTLE_MIN +
         (uint16_t)(((DSHOT_THROTTLE_MAX - DSHOT_THROTTLE_MIN) * percent) / 100.0f);
}

static void sendCurrentThrottle() {
  motor.sendThrottle(throttle);
}

static void setThrottlePercent(float percent) {
  throttle = throttleFromPercent(percent);
  Serial.print("Throttle set to ");
  Serial.print(percent);
  Serial.print("% raw=");
  Serial.println(throttle);
}

static void setRawThrottle(uint16_t raw) {
  if (raw == 0) {
    throttle = 0;
  } else {
    throttle = constrain(raw, DSHOT_THROTTLE_MIN, DSHOT_THROTTLE_MAX);
  }

  Serial.print("Raw throttle set to ");
  Serial.println(throttle);
}

static void holdCurrentThrottleFor(uint32_t duration_ms) {
  const uint32_t end_ms = millis() + duration_ms;

  while ((int32_t)(millis() - end_ms) < 0) {
    sendCurrentThrottle();
    delayMicroseconds(COMMAND_PERIOD_US);
  }
}

static void armAndRun() {
  Serial.println("Arming sequence: 15% -> 14% -> 15% hold");

  setThrottlePercent(ARM_HIGH_PERCENT);
  holdCurrentThrottleFor(ARM_STEP_MS);

  setThrottlePercent(ARM_LOW_PERCENT);
  holdCurrentThrottleFor(ARM_STEP_MS);

  setThrottlePercent(RUN_PERCENT);
  Serial.println("Running at 15%");
}

static void printMenu() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  r      arm with 15 -> 14, then run at 15%");
  Serial.println("  s      stop / zero throttle");
  Serial.println("  0-100  set throttle percent");
  Serial.println("  raw N  set raw DShot throttle 48-2047");
  Serial.println("  info   print DShot info");
}

static void handleSerialInput(String input) {
  input.trim();
  input.toLowerCase();

  if (input.length() == 0) {
    return;
  }

  if (input == "r" || input == "run") {
    armAndRun();
    return;
  }

  if (input == "s" || input == "stop" || input == "0") {
    throttle = 0;
    Serial.println("Throttle: 0% / motor stop");
    return;
  }

  if (input == "info") {
    printDShotInfo(motor, Serial);
    return;
  }

  if (input.startsWith("raw ")) {
    setRawThrottle((uint16_t)input.substring(4).toInt());
    return;
  }

  const float percent = input.toFloat();
  if (percent >= 0.0f && percent <= 100.0f) {
    setThrottlePercent(percent);
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(input);
  printMenu();
}

void setup() {
  pinMode((uint8_t)MOTOR_PIN, OUTPUT);
  digitalWrite((uint8_t)MOTOR_PIN, LOW);

  Serial.begin(115200);
  Serial.setTimeout(20);

  motor.begin();
  throttle = 0;

  Serial.println("DShot600 ESC test");
  Serial.println("Board: ESP32-S3");
  Serial.print("Motor signal pin: GPIO");
  Serial.println((int)MOTOR_PIN);
  Serial.println("Mode: DSHOT600, one-way");
  Serial.println("Sending zero throttle continuously. Power the ESC now.");
  printMenu();
}

void loop() {
  sendCurrentThrottle();

  if (Serial.available() > 0) {
    handleSerialInput(Serial.readStringUntil('\n'));
  }

  delayMicroseconds(COMMAND_PERIOD_US);
}
