#include <Arduino.h>

#if !defined(ARDUINO_ARCH_ESP32)
#error "This sketch requires an ESP32 board. Select an ESP32-S3 board in Arduino IDE or arduino-cli."
#endif

// Use a regular GPIO for PWM programming. GPIO19/GPIO20 are ESP32-S3 native
// USB pins and can be reserved by the build even when logs use another UART.
static const uint8_t ESC_PIN = 4;

static const uint32_t PWM_HZ = 50;
static const uint8_t PWM_RESOLUTION_BITS = 14;
static const uint16_t LOW_US = 1000;
static const uint16_t MID_US = 1500;
static const uint16_t HIGH_US = 2000;

static uint16_t pulse_us = LOW_US;

static uint32_t dutyFromPulseUs(uint16_t pulse) {
  const uint32_t max_duty = (1UL << PWM_RESOLUTION_BITS) - 1;
  const uint32_t period_us = 1000000UL / PWM_HZ;
  return ((uint32_t)pulse * max_duty) / period_us;
}

static void writePulse(uint16_t pulse) {
  pulse_us = constrain(pulse, LOW_US, HIGH_US);
  ledcWrite(ESC_PIN, dutyFromPulseUs(pulse_us));
}

static void printState(const char *label) {
  Serial.print(label);
  Serial.print(": ");
  Serial.print(pulse_us);
  Serial.println(" us");
}

static void printMenu() {
  Serial.println();
  Serial.println("ESC PWM programmer");
  Serial.println("Commands:");
  Serial.println("  h         2000 us throttle high / enter programming");
  Serial.println("  m         1500 us below max, not zero / skip");
  Serial.println("  s         select/store: 1000 us for 1200 ms, then 1500 us");
  Serial.println("  low       1000 us throttle low");
  Serial.println("  us N      set raw pulse width, 1000-2000 us");
  Serial.println("  help      print this menu");
  Serial.println();
  Serial.println("Typical flow:");
  Serial.println("  1. Type high.");
  Serial.println("  2. Power the ESC.");
  Serial.println("  3. Wait for programming mode.");
  Serial.println("  4. Use mid to skip items, select during the target pause.");
}

static void handleInput(String input) {
  input.trim();
  input.toLowerCase();

  if (input.length() == 0) {
    return;
  }

  if (input == "low" || input == "l") {
    writePulse(LOW_US);
    printState("LOW");
    return;
  }

  if (input == "mid" || input == "m") {
    writePulse(MID_US);
    printState("MID");
    return;
  }

  if (input == "high" || input == "h") {
    writePulse(HIGH_US);
    printState("HIGH");
    return;
  }

  if (input == "s" || input == "select" || input == "sel") {
    writePulse(LOW_US);
    printState("SELECT LOW");
    delay(1200);
    writePulse(MID_US);
    printState("BACK TO MID");
    return;
  }

  if (input.startsWith("us ")) {
    writePulse((uint16_t)input.substring(3).toInt());
    printState("PULSE");
    return;
  }

  if (input == "help" || input == "?") {
    printMenu();
    return;
  }

  Serial.print("Unknown command: ");
  Serial.println(input);
  printMenu();
}

void setup() {
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);

  Serial.begin(115200);
  Serial.setTimeout(20);

  if (!ledcAttach(ESC_PIN, PWM_HZ, PWM_RESOLUTION_BITS)) {
    Serial.println("Failed to attach LEDC PWM output.");
    while (true) {
      delay(1000);
    }
  }

  writePulse(LOW_US);
  printMenu();
  printState("Current");
}

void loop() {
  writePulse(pulse_us);

  if (Serial.available() > 0) {
    handleInput(Serial.readStringUntil('\n'));
  }

  delay(20);
}
