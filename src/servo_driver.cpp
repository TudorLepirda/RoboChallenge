#include "servo_driver.h"

#include "math_utils.h"

namespace karkinos {

bool ServoDriver::begin() {
#ifndef UNIT_TEST_NATIVE
  // Allocate all 4 hardware LEDC timers on ESP32 for up to 16 servos
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  bool allOk = true;
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    servos_[i].setPeriodHertz(50);
    int ch = servos_[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
    if (ch < 0) {
      allOk = false;
    }
  }
  attached_ = allOk;
  return allOk;
#else
  attached_ = true;
  return true;
#endif
}

void ServoDriver::snapToPose(const Pose14& pose) {
  startPose_   = pose;
  targetPose_  = pose;
  currentPose_ = pose;
  transDurMs_  = 0;
  writeHardware(currentPose_);
}

void ServoDriver::startTransition(const Pose14& targetPose, uint32_t durationMs, uint32_t nowMs) {
  startPose_    = currentPose_;
  targetPose_   = targetPose;
  transStartMs_ = nowMs;
  transDurMs_   = durationMs;
}

bool ServoDriver::isBusy(uint32_t nowMs) const {
  if (transDurMs_ == 0) return false;
  return (nowMs - transStartMs_) < transDurMs_;
}

void ServoDriver::update(uint32_t nowMs, const BalanceOutput* balanceCorr, float balanceGainScale) {
  if (transDurMs_ == 0) {
    currentPose_ = targetPose_;
  } else {
    const uint32_t elapsed = nowMs - transStartMs_;
    if (elapsed >= transDurMs_) {
      currentPose_ = targetPose_;
      transDurMs_  = 0;
    } else {
      const float u = static_cast<float>(elapsed) / static_cast<float>(transDurMs_);
      currentPose_ = interpolatePose(startPose_, targetPose_, u);
    }
  }

  Pose14 cmd = currentPose_;
  if (balanceCorr != nullptr && balanceGainScale > 0.0f) {
    BalanceController::applyToPose(cmd, *balanceCorr, balanceGainScale);
  }
  writeHardware(cmd);
}

void ServoDriver::writeHardware(const Pose14& pose) {
#ifndef UNIT_TEST_NATIVE
  if (!attached_) return;
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    const float absDeg = math::clamp(
        SERVO_NEUTRAL_DEG[i] + SERVO_TRIM_DEG[i] + pose.deg[i],
        SERVO_MIN_DEG, SERVO_MAX_DEG);
    // Map degrees to microseconds for finer sub-degree resolution
    const int us = static_cast<int>(
        SERVO_MIN_US + (absDeg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
    servos_[i].writeMicroseconds(us);
  }
#else
  (void)pose;
#endif
}

}  // namespace karkinos
