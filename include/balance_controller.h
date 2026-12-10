#pragma once

#include "kinematics.h"

namespace karkinos {

struct AttitudeState {
  float pitchDeg      = 0.0f;  // Positive = leaning forward
  float rollDeg       = 0.0f;  // Positive = leaning right
  float yawDeg        = 0.0f;  // Integrated heading (CCW positive)
  float pitchRateDegS = 0.0f;
  float rollRateDegS  = 0.0f;
  float yawRateDegS   = 0.0f;
};

struct BalanceOutput {
  float pitchCorrDeg  = 0.0f;
  float rollCorrDeg   = 0.0f;
  float stability     = 1.0f;  // 1.0 = rock solid, 0.0 = about to fall
};

class BalanceController {
 public:
  BalanceController(float kpPitch = BALANCE_KP_PITCH,
                    float kdPitch = BALANCE_KD_PITCH,
                    float kpRoll  = BALANCE_KP_ROLL,
                    float kdRoll  = BALANCE_KD_ROLL);

  void setEnabled(bool enabled) { enabled_ = enabled; }
  bool isEnabled() const { return enabled_; }

  // Computes PD stabilization offsets from current IMU attitude.
  BalanceOutput compute(const AttitudeState& att,
                        float targetPitchDeg = 0.0f,
                        float targetRollDeg  = 0.0f) const;

  // Blends balance corrections directly into leg pitch/roll joints of a pose.
  static void applyToPose(Pose14& pose, const BalanceOutput& corr, float gainScale = 1.0f);

 private:
  float kpPitch_;
  float kdPitch_;
  float kpRoll_;
  float kdRoll_;
  bool  enabled_ = true;
};

}  // namespace karkinos
