#include "kinematics.h"

#include <math.h>
#include "math_utils.h"

namespace karkinos {

LegIKResult solveLegIK2D(float xForwardM, float zDownM, float l1, float l2) {
  LegIKResult out;

  // Keep vertical target positive and within safe mechanical reach
  const float minReach = fabsf(l1 - l2) + 0.015f;
  const float maxReach = (l1 + l2) - 0.004f;

  float r = sqrtf(xForwardM * xForwardM + zDownM * zDownM);
  if (r < minReach) {
    out.reachable = false;
    const float scale = (r > 1e-5f) ? (minReach / r) : 1.0f;
    xForwardM *= scale;
    zDownM = (r > 1e-5f) ? (zDownM * scale) : minReach;
    r = minReach;
  } else if (r > maxReach) {
    out.reachable = false;
    const float scale = maxReach / r;
    xForwardM *= scale;
    zDownM *= scale;
    r = maxReach;
  }

  // Law of cosines for knee flexion angle (0 = fully straight)
  float cosKnee = (l1 * l1 + l2 * l2 - r * r) / (2.0f * l1 * l2);
  cosKnee = math::clamp(cosKnee, -1.0f, 1.0f);
  const float kneeInternalRad = acosf(cosKnee);
  const float kneeFlexRad = math::PI_F - kneeInternalRad;

  // Hip pitch = target bearing + triangle offset
  float cosAlpha = (l1 * l1 + r * r - l2 * l2) / (2.0f * l1 * r);
  cosAlpha = math::clamp(cosAlpha, -1.0f, 1.0f);
  const float alphaRad = acosf(cosAlpha);
  const float bearingRad = atan2f(xForwardM, zDownM);

  const float hipRad = bearingRad + alphaRad;

  out.hipPitchDeg  = hipRad * math::RAD2DEG_F;
  out.kneePitchDeg = kneeFlexRad * math::RAD2DEG_F;
  return out;
}

float computeCoMLateralRollDeg(float shiftYM, float comHeightM) {
  if (comHeightM < 0.05f) comHeightM = 0.05f;
  const float ratio = math::clamp(shiftYM / comHeightM, -0.45f, 0.45f);
  return asinf(ratio) * math::RAD2DEG_F;
}

void applyLegIKToPose(Pose14& pose, bool isRightLeg,
                      float xForwardM, float zDownM,
                      float lateralRollDeg) {
  const LegIKResult ik = solveLegIK2D(xForwardM, zDownM);

  // Karkinos SS joint polarity:
  //   Right leg: hip pitch negative = forward/crouch, knee positive = flex
  //   Left leg : hip pitch positive = forward/crouch, knee negative = flex
  if (isRightLeg) {
    pose.deg[J_R_HIP_PITCH]  = -ik.hipPitchDeg;
    pose.deg[J_R_KNEE_PITCH] =  ik.kneePitchDeg;
    pose.deg[J_R_HIP_ROLL]   =  lateralRollDeg;
    pose.deg[J_R_ANKLE_ROLL] =  lateralRollDeg;
  } else {
    pose.deg[J_L_HIP_PITCH]  =  ik.hipPitchDeg;
    pose.deg[J_L_KNEE_PITCH] = -ik.kneePitchDeg;
    pose.deg[J_L_HIP_ROLL]   =  lateralRollDeg;
    pose.deg[J_L_ANKLE_ROLL] =  lateralRollDeg;
  }
}

Pose14 interpolatePose(const Pose14& from, const Pose14& to, float u) {
  const float s = math::minJerkEase(u);
  Pose14 out;
  for (uint8_t i = 0; i < JOINT_COUNT; ++i) {
    out.deg[i] = from.deg[i] + (to.deg[i] - from.deg[i]) * s;
  }
  return out;
}

}  // namespace karkinos
