#pragma once

#include <stdint.h>
#include "config.h"

namespace karkinos {

// Relative joint offsets in degrees from SERVO_NEUTRAL_DEG.
struct Pose14 {
  float deg[JOINT_COUNT];

  static Pose14 zero() {
    Pose14 p{};
    for (uint8_t i = 0; i < JOINT_COUNT; ++i) p.deg[i] = 0.0f;
    return p;
  }
};

struct LegIKResult {
  float hipPitchDeg  = 0.0f;  // Positive = leg swings forward
  float kneePitchDeg = 0.0f;  // Positive = knee bends
  bool  reachable    = true;
};

// 2-link analytical planar inverse kinematics for one leg (sagittal plane).
// xForwardM : desired foot offset forward (+) / backward (-) from hip [m]
// zDownM    : desired vertical distance from hip down to ankle (> 0) [m]
LegIKResult solveLegIK2D(float xForwardM, float zDownM,
                         float l1 = LEG_THIGH_LENGTH_M,
                         float l2 = LEG_SHIN_LENGTH_M);

// Computes parallelogram roll angle (deg) to shift CoM laterally by shiftYM [m]
// using a simplified Linear Inverted Pendulum Model (LIPM) approximation.
float computeCoMLateralRollDeg(float shiftYM, float comHeightM = COM_NOMINAL_H_M);

// Maps analytical sagittal IK + lateral sway onto the Karkinos-14 joint signs.
void applyLegIKToPose(Pose14& pose, bool isRightLeg,
                      float xForwardM, float zDownM,
                      float lateralRollDeg = 0.0f);

// Smooth minimum-jerk interpolation between two 14-DOF poses (u in [0, 1]).
Pose14 interpolatePose(const Pose14& from, const Pose14& to, float u);

}  // namespace karkinos
