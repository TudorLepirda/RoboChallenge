#pragma once

#include <stdint.h>
#include "balance_controller.h"
#include "config.h"
#include "kinematics.h"

#ifndef UNIT_TEST_NATIVE
#include <ESP32Servo.h>
#endif

namespace karkinos {

class ServoDriver {
 public:
  bool begin();

  // Immediately sets all 14 joints to a pose (used once at power-on).
  void snapToPose(const Pose14& pose);

  // Begins a smooth minimum-jerk transition to targetPose over durationMs.
  void startTransition(const Pose14& targetPose, uint32_t durationMs, uint32_t nowMs);

  // Advances interpolation and writes PWM outputs to all 14 servos.
  // Optional balanceCorr is overlaid without corrupting the base trajectory.
  void update(uint32_t nowMs, const BalanceOutput* balanceCorr = nullptr,
              float balanceGainScale = 1.0f);

  bool isBusy(uint32_t nowMs) const;
  const Pose14& currentPose() const { return currentPose_; }

 private:
  void writeHardware(const Pose14& pose);

#ifndef UNIT_TEST_NATIVE
  Servo servos_[JOINT_COUNT];
#endif

  Pose14   startPose_   = Pose14::zero();
  Pose14   targetPose_  = Pose14::zero();
  Pose14   currentPose_ = Pose14::zero();
  uint32_t transStartMs_ = 0;
  uint32_t transDurMs_   = 0;
  bool     attached_     = false;
};

}  // namespace karkinos
