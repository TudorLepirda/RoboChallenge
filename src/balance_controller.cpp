#include "balance_controller.h"

#include <math.h>
#include "config.h"
#include "math_utils.h"

namespace karkinos {

namespace {
constexpr float DEADBAND_DEG = 1.8f;

float applyDeadband(float err, float band) {
  if (fabsf(err) <= band) return 0.0f;
  return (err > 0.0f) ? (err - band) : (err + band);
}
}  // namespace

BalanceController::BalanceController(float kpPitch, float kdPitch,
                                     float kpRoll, float kdRoll)
    : kpPitch_(kpPitch),
      kdPitch_(kdPitch),
      kpRoll_(kpRoll),
      kdRoll_(kdRoll) {}

BalanceOutput BalanceController::compute(const AttitudeState& att,
                                         float targetPitchDeg,
                                         float targetRollDeg) const {
  BalanceOutput out;

  // Normalized stability metric based on tilt magnitude vs fall limit
  const float tiltNorm = sqrtf(att.pitchDeg * att.pitchDeg + att.rollDeg * att.rollDeg);
  out.stability = math::clamp(1.0f - (tiltNorm / FALL_PITCH_DEG), 0.0f, 1.0f);

  if (!enabled_) {
    return out;
  }

  const float errPitch = applyDeadband(targetPitchDeg - att.pitchDeg, DEADBAND_DEG);
  const float errRoll  = applyDeadband(targetRollDeg  - att.rollDeg,  DEADBAND_DEG);

  const float rawPitch = kpPitch_ * errPitch - kdPitch_ * att.pitchRateDegS;
  const float rawRoll  = kpRoll_  * errRoll  - kdRoll_  * att.rollRateDegS;

  out.pitchCorrDeg = math::clamp(rawPitch, -BALANCE_MAX_CORR_DEG, BALANCE_MAX_CORR_DEG);
  out.rollCorrDeg  = math::clamp(rawRoll,  -BALANCE_MAX_CORR_DEG, BALANCE_MAX_CORR_DEG);
  return out;
}

void BalanceController::applyToPose(Pose14& pose, const BalanceOutput& corr, float gainScale) {
  const float p = corr.pitchCorrDeg * gainScale;
  const float r = corr.rollCorrDeg  * gainScale;

  // Pitch compensation distributed between hip pitch and knee pitch
  pose.deg[J_R_HIP_PITCH]  -= p * 0.65f;
  pose.deg[J_L_HIP_PITCH]  += p * 0.65f;
  pose.deg[J_R_KNEE_PITCH] += p * 0.35f;
  pose.deg[J_L_KNEE_PITCH] -= p * 0.35f;

  // Roll compensation applied as coordinated ankle + hip sway
  pose.deg[J_R_ANKLE_ROLL] += r * 0.60f;
  pose.deg[J_L_ANKLE_ROLL] += r * 0.60f;
  pose.deg[J_R_HIP_ROLL]   += r * 0.40f;
  pose.deg[J_L_HIP_ROLL]   += r * 0.40f;
}

}  // namespace karkinos
