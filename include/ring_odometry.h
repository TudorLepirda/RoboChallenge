#pragma once

#include <stdint.h>
#include "config.h"
#include "math_utils.h"

namespace karkinos {

enum class RingZone : uint8_t {
  SAFE = 0,         // Well inside the 1m ring
  WARNING,          // Approaching perimeter: block outward advances
  BREACH_IMMINENT   // At safety limit: must turn and return toward center
};

struct RingPose2D {
  float xM         = 0.0f;  // Meters from ring center (+X = initial forward)
  float yM         = 0.0f;  // Meters from ring center (+Y = initial left)
  float headingRad = 0.0f;  // CCW yaw in radians
};

class RingOdometry {
 public:
  explicit RingOdometry(float warnRadiusM  = RING_WARN_RADIUS_M,
                        float limitRadiusM = RING_LIMIT_RADIUS_M,
                        float safeReturnM  = RING_SAFE_RETURN_M);

  void reset(float xM = 0.0f, float yM = 0.0f, float headingRad = 0.0f);

  // Syncs yaw directly from IMU when available.
  void setHeadingFromImuDeg(float yawDeg);

  // Integrates a completed gait step in body frame into ring-frame (x, y, heading).
  // forwardM > 0 moves forward; lateralM > 0 strafes left; deltaYawRad > 0 turns CCW.
  void recordStep(float forwardM, float lateralM, float deltaYawRad, bool imuHeadingActive);

  const RingPose2D& pose() const { return pose_; }
  float radiusFromCenterM() const;
  float marginToEdgeM() const { return RING_RADIUS_M - radiusFromCenterM(); }

  RingZone zone() const;
  bool isInsideSafeReturnZone() const { return radiusFromCenterM() <= safeReturnM_; }

  // True if robot's nose is pointing away from ring center (dot(pos, heading) > 0).
  bool isFacingOutward() const;

  // Predictive safety check: returns false if a forward move of stepM would cross limitRadius.
  bool canMoveForwardSafely(float stepM) const;

  // Predictive safety check for lateral strafe (+left / -right).
  bool canStrafeSafely(float lateralM) const;

  // Shortest signed angular error (rad) to turn so the robot faces the ring center (0, 0).
  float headingErrorToCenterRad() const;

 private:
  RingPose2D pose_{};
  float warnRadiusM_;
  float limitRadiusM_;
  float safeReturnM_;
};

}  // namespace karkinos
