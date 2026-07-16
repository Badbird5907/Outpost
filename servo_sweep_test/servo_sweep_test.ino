#include <Arduino.h>
#include <ESP32Servo.h>

#if !defined(ARDUINO_ARCH_ESP32)
#error "This sketch requires an ESP32 board. Select an ESP32-S3 board in Arduino IDE or arduino-cli."
#endif

static const uint8_t SERVO_PIN = 5;
static const uint16_t SERVO_FREQUENCY_HZ = 50;
static const uint16_t SERVO_MIN_PULSE_US = 1000;
static const uint16_t SERVO_MAX_PULSE_US = 2000;

// Start slightly inside the endpoints while testing a new servo. Increase
// these toward 0 and 180 only after confirming the servo does not bind or buzz.
static const int16_t SWEEP_MIN_DEGREES = 10;
static const int16_t SWEEP_MAX_DEGREES = 170;
static const int16_t SWEEP_STEP_DEGREES = 1;
static const uint32_t STEP_DELAY_MS = 20;
static const uint32_t ENDPOINT_DWELL_MS = 500;

Servo servo;

static void sweepServo(int16_t start_degrees, int16_t end_degrees,
                       int16_t step_degrees) {
  for (int16_t degrees = start_degrees;
       step_degrees > 0 ? degrees <= end_degrees : degrees >= end_degrees;
       degrees += step_degrees) {
    servo.write(degrees);
    delay(STEP_DELAY_MS);
  }
}

void setup() {
  // Keep the signal low until ESP32Servo has configured the output.
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  Serial.begin(115200);
  delay(250);

  Serial.println();
  Serial.println("ESP32Servo sweep test");
  Serial.print("Signal pin: GPIO");
  Serial.println(SERVO_PIN);
  Serial.print("Pulse range: ");
  Serial.print(SERVO_MIN_PULSE_US);
  Serial.print("-");
  Serial.print(SERVO_MAX_PULSE_US);
  Serial.println(" us");
  Serial.print("Sweep range: ");
  Serial.print(SWEEP_MIN_DEGREES);
  Serial.print("-");
  Serial.print(SWEEP_MAX_DEGREES);
  Serial.println(" degrees");

  servo.setPeriodHertz(SERVO_FREQUENCY_HZ);
  servo.attach(SERVO_PIN, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  if (!servo.attached()) {
    Serial.println("Failed to attach ESP32Servo output.");
    while (true) {
      delay(1000);
    }
  }

  Serial.println("Moving to center before starting the sweep.");
  servo.write(90);
  delay(1500);
}

void loop() {
  Serial.println("Sweeping up.");
  sweepServo(SWEEP_MIN_DEGREES, SWEEP_MAX_DEGREES, SWEEP_STEP_DEGREES);
  delay(ENDPOINT_DWELL_MS);

  Serial.println("Sweeping down.");
  sweepServo(SWEEP_MAX_DEGREES, SWEEP_MIN_DEGREES, -SWEEP_STEP_DEGREES);
  delay(ENDPOINT_DWELL_MS);
}
