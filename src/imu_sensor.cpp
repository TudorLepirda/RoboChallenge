#include "imu_sensor.h"

#include <math.h>
#include "math_utils.h"

#ifndef UNIT_TEST_NATIVE
#include <Arduino.h>
#endif

namespace karkinos {

namespace {
constexpr float COMP_FILTER_ALPHA = 0.96f;  // 96% gyro, 4% accel gravity reference
constexpr float YAW_DEADBAND_DPS  = 0.65f;  // Suppress stationary yaw drift
}  // namespace

bool ImuSensor::begin() {
#ifndef UNIT_TEST_NATIVE
  if (!mpu_.begin(MPU6050_I2C_ADDR)) {
    online_ = false;
    return false;
  }
  mpu_.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu_.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu_.setFilterBandwidth(MPU6050_BAND_21_HZ);
  online_ = true;
  return true;
#else
  online_ = false;
  return false;
#endif
}

void ImuSensor::calibrateGyroBias(uint16_t samples) {
#ifndef UNIT_TEST_NATIVE
  if (!online_ || samples == 0) return;

  float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
  sensors_event_t a, g, temp;
  for (uint16_t i = 0; i < samples; ++i) {
    mpu_.getEvent(&a, &g, &temp);
    sumX += g.gyro.x;
    sumY += g.gyro.y;
    sumZ += g.gyro.z;
    delay(4);
  }
  gyroBiasX_ = sumX / static_cast<float>(samples);
  gyroBiasY_ = sumY / static_cast<float>(samples);
  gyroBiasZ_ = sumZ / static_cast<float>(samples);

  // Seed initial pitch/roll from gravity vector
  mpu_.getEvent(&a, &g, &temp);
  att_.pitchDeg = atan2f(a.acceleration.x,
                         sqrtf(a.acceleration.y * a.acceleration.y +
                               a.acceleration.z * a.acceleration.z)) * math::RAD2DEG_F;
  att_.rollDeg  = atan2f(a.acceleration.y, a.acceleration.z) * math::RAD2DEG_F;
  att_.yawDeg   = 0.0f;
#else
  (void)samples;
#endif
}

FallPosture ImuSensor::classifyInstantPosture(float pitchDeg, float rollDeg) {
  if (pitchDeg >= FALL_PITCH_DEG)  return FallPosture::FALLEN_PRONE;
  if (pitchDeg <= -FALL_PITCH_DEG) return FallPosture::FALLEN_SUPINE;
  if (rollDeg  >= FALL_ROLL_DEG)   return FallPosture::FALLEN_RIGHT;
  if (rollDeg  <= -FALL_ROLL_DEG)  return FallPosture::FALLEN_LEFT;
  return FallPosture::UPRIGHT;
}

void ImuSensor::update(float dtS, uint32_t nowMs) {
#ifndef UNIT_TEST_NATIVE
  if (!online_) return;

  sensors_event_t a, g, temp;
  mpu_.getEvent(&a, &g, &temp);

  const float gxDegS = (g.gyro.x - gyroBiasX_) * math::RAD2DEG_F;
  const float gyDegS = (g.gyro.y - gyroBiasY_) * math::RAD2DEG_F;
  const float gzDegS = (g.gyro.z - gyroBiasZ_) * math::RAD2DEG_F;

  att_.rollRateDegS  = gxDegS;
  att_.pitchRateDegS = gyDegS;
  att_.yawRateDegS   = (fabsf(gzDegS) > YAW_DEADBAND_DPS) ? gzDegS : 0.0f;

  // Gravity-derived tilt angles
  const float accPitchDeg = atan2f(
      a.acceleration.x,
      sqrtf(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z)) *
      math::RAD2DEG_F;
  const float accRollDeg = atan2f(a.acceleration.y, a.acceleration.z) * math::RAD2DEG_F;

  // Complementary filter fusion
  att_.pitchDeg = COMP_FILTER_ALPHA * (att_.pitchDeg + gyDegS * dtS) +
                  (1.0f - COMP_FILTER_ALPHA) * accPitchDeg;
  att_.rollDeg  = COMP_FILTER_ALPHA * (att_.rollDeg  + gxDegS * dtS) +
                  (1.0f - COMP_FILTER_ALPHA) * accRollDeg;
  att_.yawDeg   = math::wrap180(att_.yawDeg + att_.yawRateDegS * dtS);

  // Debounced fall posture detection
  const FallPosture instant = classifyInstantPosture(att_.pitchDeg, att_.rollDeg);
  if (instant != pendingFall_) {
    pendingFall_ = instant;
    fallStartMs_ = nowMs;
  } else if ((nowMs - fallStartMs_) >= FALL_CONFIRM_MS) {
    confirmedFall_ = pendingFall_;
  }
#else
  (void)dtS;
  (void)nowMs;
#endif
}

}  // namespace karkinos
