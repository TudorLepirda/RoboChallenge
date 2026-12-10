// Standalone bench calibration tool for the 14 Karkinos servos.
// Upload this sketch, open Serial Monitor at 115200 baud, and send commands:
//   "n"          -> move all 14 servos to SERVO_NEUTRAL_DEG
//   "<id> <off>" -> set joint <id> (0..13) to neutral + <off> degrees (e.g. "2 -15")
//   "p"          -> print current trim table ready to paste into include/config.h

#include <Arduino.h>
#include <ESP32Servo.h>
#include "../include/config.h"

using namespace karkinos;

Servo gServos[JOINT_COUNT];
float gTrim[JOINT_COUNT] = {0};

void applyAll() {
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    float deg = constrain(SERVO_NEUTRAL_DEG[i] + gTrim[i], SERVO_MIN_DEG, SERVO_MAX_DEG);
    int us = static_cast<int>(SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
    gServos[i].writeMicroseconds(us);
  }
}

void setup() {
  Serial.begin(115200);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    gServos[i].setPeriodHertz(50);
    gServos[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    gTrim[i] = SERVO_TRIM_DEG[i];
  }
  applyAll();
  Serial.println(F("Karkinos-14 Servo Calibration Ready. Commands: 'n', '<id> <deg>', 'p'"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  if (line == "n") {
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) gTrim[i] = 0.0f;
    applyAll();
    Serial.println(F("All servos reset to neutral."));
  } else if (line == "p") {
    Serial.println(F("constexpr float SERVO_TRIM_DEG[JOINT_COUNT] = {"));
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
      Serial.printf("  %.1ff%s // joint %u (pin %u)\n",
                    gTrim[i], (i + 1 < JOINT_COUNT) ? "," : "", i, SERVO_PINS[i]);
    }
    Serial.println(F("};"));
  } else {
    int id = -1;
    float off = 0.0f;
    if (sscanf(line.c_str(), "%d %f", &id, &off) == 2 && id >= 0 && id < JOINT_COUNT) {
      gTrim[id] = off;
      applyAll();
      Serial.printf("Joint %d -> neutral(%.1f) + trim(%.1f) = %.1f deg\n",
                    id, SERVO_NEUTRAL_DEG[id], gTrim[id], SERVO_NEUTRAL_DEG[id] + gTrim[id]);
    } else {
      Serial.println(F("Invalid command. Example: '2 -10'"));
    }
  }
}
