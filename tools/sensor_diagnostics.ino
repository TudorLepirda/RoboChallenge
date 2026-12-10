// Standalone I2C diagnostic sketch for MPU6050 (IMU) + VL53L0X (ToF).
// Prints live attitude angles, fall classification, and filtered ToF range at 10 Hz.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <VL53L0X.h>
#include "../include/config.h"

using namespace karkinos;

Adafruit_MPU6050 gMpu;
VL53L0X gTof;
bool gMpuOk = false;
bool gTofOk = false;

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);

  gMpuOk = gMpu.begin(MPU6050_I2C_ADDR);
  if (gMpuOk) {
    gMpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    gMpu.setGyroRange(MPU6050_RANGE_500_DEG);
    gMpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  gTof.setAddress(VL53L0X_I2C_ADDR);
  gTof.setTimeout(50);
  gTofOk = gTof.init();
  if (gTofOk) {
    gTof.setMeasurementTimingBudget(20000);
    gTof.startContinuous(20);
  }

  Serial.printf("Diagnostics -> MPU6050: %s | VL53L0X: %s\n",
                gMpuOk ? "OK" : "FAIL", gTofOk ? "OK" : "FAIL");
}

void loop() {
  if (gMpuOk) {
    sensors_event_t a, g, t;
    gMpu.getEvent(&a, &g, &t);
    float pitch = atan2f(a.acceleration.x,
                         sqrtf(a.acceleration.y * a.acceleration.y +
                               a.acceleration.z * a.acceleration.z)) * 57.2958f;
    float roll  = atan2f(a.acceleration.y, a.acceleration.z) * 57.2958f;
    Serial.printf("IMU pitch=%6.1f roll=%6.1f gz=%5.2f rad/s | ", pitch, roll, g.gyro.z);
  } else {
    Serial.print("IMU OFFLINE | ");
  }

  if (gTofOk) {
    uint16_t mm = gTof.readRangeContinuousMillimeters();
    Serial.printf("ToF=%4u mm%s\n", mm, gTof.timeoutOccurred() ? " (TIMEOUT)" : "");
  } else {
    Serial.println("ToF OFFLINE");
  }

  delay(100);
}
