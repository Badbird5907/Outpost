#include <Arduino.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>

#if !defined(ARDUINO_ARCH_ESP32)
#error "This sketch requires an ESP32 board. Select an ESP32-S3 board in Arduino IDE or arduino-cli."
#endif

static const uint8_t MOTOR_PIN = 5;
static const uint32_t PWM_HZ = 50;
static const uint8_t PWM_RESOLUTION_BITS = 14;
static const uint16_t PWM_STOP_US = 1000;
static const uint16_t PWM_FULL_US = 2000;
static const uint32_t UPDATE_PERIOD_MS = 20;
static const float RUN_PERCENT = 5.0f;
static const uint8_t MAX_THROTTLE_PERCENT = 35;
static const uint16_t PWM_MAX_RUN_US =
    PWM_STOP_US +
    ((PWM_FULL_US - PWM_STOP_US) * MAX_THROTTLE_PERCENT) / 100;
// Ramp up conservatively: 1000 us of throttle range takes about 10 seconds.
// Ramp down may be faster, while the explicit stop command remains immediate.
static const uint16_t SLEW_UP_US_PER_SECOND = 100;
static const uint16_t SLEW_DOWN_US_PER_SECOND = 250;
// Discard excess elapsed time after a long task stall so the next update cannot
// make a large instantaneous throttle jump.
static const uint32_t MAX_SLEW_UPDATE_US = 50000;

static uint16_t current_pulse_us = PWM_STOP_US;
static uint16_t target_pulse_us = PWM_STOP_US;
static uint32_t last_slew_update_us = 0;
static uint32_t slew_remainder = 0;
static bool slew_clock_initialized = false;

static uint32_t dutyFromPulseUs(uint16_t pulse_us) {
  const uint32_t max_duty = (1UL << PWM_RESOLUTION_BITS) - 1;
  const uint32_t period_us = 1000000UL / PWM_HZ;
  return ((uint32_t)pulse_us * max_duty) / period_us;
}

static uint16_t pulseFromPercent(float percent) {
  if (percent <= 0.0f) {
    return PWM_STOP_US;
  }

  if (percent > MAX_THROTTLE_PERCENT) {
    percent = MAX_THROTTLE_PERCENT;
  }

  return PWM_STOP_US +
         (uint16_t)(((PWM_FULL_US - PWM_STOP_US) * percent) / 100.0f);
}

static void writeCurrentPulse() {
  if (!ledcWrite(MOTOR_PIN, dutyFromPulseUs(current_pulse_us))) {
    Serial.println("Failed to update LEDC PWM output.");
  }
}

static void setTargetPulse(uint16_t pulse_us) {
  target_pulse_us = constrain(pulse_us, PWM_STOP_US, PWM_MAX_RUN_US);
  // Dropping fractional progress can only make a newly requested ramp slower.
  slew_remainder = 0;
}

static void stopNow() {
  current_pulse_us = PWM_STOP_US;
  target_pulse_us = PWM_STOP_US;
  slew_remainder = 0;
  last_slew_update_us = micros();
  slew_clock_initialized = true;
  writeCurrentPulse();
}

static void updateSlewLimitedPulse() {
  const uint32_t now_us = micros();

  if (!slew_clock_initialized) {
    last_slew_update_us = now_us;
    slew_clock_initialized = true;
    writeCurrentPulse();
    return;
  }

  uint32_t elapsed_us = now_us - last_slew_update_us;
  last_slew_update_us = now_us;
  elapsed_us = min(elapsed_us, MAX_SLEW_UPDATE_US);

  if (current_pulse_us == target_pulse_us) {
    slew_remainder = 0;
    writeCurrentPulse();
    return;
  }

  const uint32_t slew_rate = current_pulse_us < target_pulse_us
                                 ? SLEW_UP_US_PER_SECOND
                                 : SLEW_DOWN_US_PER_SECOND;
  const uint64_t scaled_step =
      (uint64_t)slew_rate * elapsed_us + slew_remainder;
  uint32_t max_step = scaled_step / 1000000ULL;
  slew_remainder = scaled_step % 1000000ULL;

  if (max_step == 0) {
    writeCurrentPulse();
    return;
  }

  if (current_pulse_us < target_pulse_us) {
    const uint32_t distance = target_pulse_us - current_pulse_us;
    current_pulse_us += min(max_step, distance);
  } else {
    const uint32_t distance = current_pulse_us - target_pulse_us;
    current_pulse_us -= min(max_step, distance);
  }

  if (current_pulse_us == target_pulse_us) {
    slew_remainder = 0;
  }

  writeCurrentPulse();
}

static bool parseLongStrict(const char *text, long &value) {
  char *end = nullptr;
  errno = 0;
  value = strtol(text, &end, 10);
  return text != end && *end == '\0' && errno != ERANGE;
}

static bool parseFloatStrict(const char *text, float &value) {
  char *end = nullptr;
  errno = 0;
  value = strtof(text, &end);
  return text != end && *end == '\0' && errno != ERANGE && isfinite(value);
}

static void setThrottlePercent(float percent) {
  setTargetPulse(pulseFromPercent(percent));
  Serial.print("Target throttle set to ");
  Serial.print(percent);
  Serial.print("% pulse=");
  Serial.print(target_pulse_us);
  Serial.println(" us");
}

static void runWithSlewLimit() {
  Serial.print("Slewing to ");
  Serial.print(RUN_PERCENT);
  Serial.println("% and holding");
  setThrottlePercent(RUN_PERCENT);
}

static void printMenu() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  r        slew to run throttle and hold");
  Serial.println("  s        immediate stop / zero throttle");
  Serial.println("  0-35     slew to throttle percent");
  Serial.println("  us N     slew to PWM pulse width 1000-1350 us");
}

static void handleSerialInput(String input) {
  input.trim();
  input.toLowerCase();

  if (input.length() == 0) {
    return;
  }

  if (input == "r" || input == "run") {
    runWithSlewLimit();
    return;
  }

  if (input == "s" || input == "stop") {
    stopNow();
    Serial.println("Throttle: 0% / motor stop");
    return;
  }

  if (input.startsWith("us ")) {
    long pulse_us = 0;
    if (!parseLongStrict(input.c_str() + 3, pulse_us)) {
      Serial.println("Invalid PWM pulse. Enter: us 1000 through us 1350");
      return;
    }
    if (pulse_us < PWM_STOP_US || pulse_us > PWM_MAX_RUN_US) {
      Serial.println("PWM pulse out of range. Maximum throttle is 35% / 1350 us.");
      return;
    }

    setTargetPulse((uint16_t)pulse_us);
    Serial.print("PWM target pulse set to ");
    Serial.print(target_pulse_us);
    Serial.println(" us");
    return;
  }

  float percent = 0.0f;
  if (parseFloatStrict(input.c_str(), percent)) {
    if (percent < 0.0f || percent > MAX_THROTTLE_PERCENT) {
      Serial.println("Throttle percentage out of range. Enter 0 through 35.");
      return;
    }

    setThrottlePercent(percent);
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(input);
  printMenu();
}

void setup() {
  pinMode(MOTOR_PIN, OUTPUT);
  digitalWrite(MOTOR_PIN, LOW);

  Serial.begin(115200);
  Serial.setTimeout(20);

  if (!ledcAttach(MOTOR_PIN, PWM_HZ, PWM_RESOLUTION_BITS)) {
    Serial.println("Failed to attach LEDC PWM output.");
    while (true) {
      delay(1000);
    }
  }

  stopNow();

  Serial.println("PWM ESC runtime test");
  Serial.println("Board: ESP32-S3");
  Serial.print("Motor signal pin: GPIO");
  Serial.println(MOTOR_PIN);
  Serial.println("Mode: PWM, 50 Hz, 1000-2000 us");
  Serial.println("Safety limit: 35% maximum throttle / 1350 us maximum pulse");
  Serial.print("Ramp-up slew rate: ");
  Serial.print(SLEW_UP_US_PER_SECOND);
  Serial.println(" us/s (about 3.5 seconds from 0% to the 35% limit)");
  Serial.print("Ramp-down slew rate: ");
  Serial.print(SLEW_DOWN_US_PER_SECOND);
  Serial.println(" us/s");
  Serial.println("Sending zero throttle continuously. Power the ESC now.");
  printMenu();
}

void loop() {
  updateSlewLimitedPulse();

  if (Serial.available() > 0) {
    handleSerialInput(Serial.readStringUntil('\n'));
  }

  delay(UPDATE_PERIOD_MS);
}
