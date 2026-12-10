#pragma once

#include <stdint.h>
#include "balance_controller.h"
#include "config.h"

#ifndef UNIT_TEST_NATIVE
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#endif

namespace karkinos {

enum class FallPosture : uint8_t {
  UPRIGHT = 0,
  FALLEN_PRONE,   // Face down
  FALLEN_SUPINE,  // On its back
  FALLEN_LEFT,    // Lying on left side
  FALLEN_RIGHT    // Lying on right side
};

class ImuSensor {
 public:
  bool begin();

  // Rapid gyro zero-rate bias calibration at boot (robot should be upright/still).
  void calibrateGyroBias(uint16_t samples = IMU_CAL_SAMPLES);

  // Reads IMU, updates complementary filter + yaw integration + fall debounce.
  void update(float dtS, uint32_t nowMs);

  bool isOnline() const { return online_; }
  const AttitudeState& attitude() const { return att_; }
  FallPosture fallPosture() const { return confirmedFall_; }
  bool isFallen() const { return confirmedFall_ != FallPosture::UPRIGHT; }

  void resetYaw(float yawDeg = 0.0f) { att_.yawDeg = yawDeg; }

  // Pure helper for unit testing fall classification without hardware
  static FallPosture classifyInstantPosture(float pitchDeg, float rollDeg);

 private:
#ifndef UNIT_TEST_NATIVE
  Adafruit_MPU6050 mpu_;
#endif

  bool          online_        = false;
  AttitudeState att_{};
  float         gyroBiasX_     = 0.0f;
  float         gyroBiasY_     = 0.0f;
  float         gyroBiasZ_     = 0.0f;

  FallPosture   pendingFall_   = FallPosture::UPRIGHT;
  FallPosture   confirmedFall_ = FallPosture::UPRIGHT;
  uint32_t      fallStartMs_   = 0;
};

}  // namespace karkinos
