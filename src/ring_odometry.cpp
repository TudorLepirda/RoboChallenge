#include "ring_odometry.h"

#include <math.h>

namespace karkinos {

RingOdometry::RingOdometry(float warnRadiusM, float limitRadiusM, float safeReturnM)
    : warnRadiusM_(warnRadiusM),
      limitRadiusM_(limitRadiusM),
      safeReturnM_(safeReturnM) {}

void RingOdometry::reset(float xM, float yM, float headingRad) {
  pose_.xM         = xM;
  pose_.yM         = yM;
  pose_.headingRad = math::wrapPi(headingRad);
}

void RingOdometry::setHeadingFromImuDeg(float yawDeg) {
  pose_.headingRad = math::wrapPi(yawDeg * math::DEG2RAD_F);
}

void RingOdometry::recordStep(float forwardM, float lateralM,
                              float deltaYawRad, bool imuHeadingActive) {
  // Use midpoint heading for second-order (trapezoidal) dead-reckoning accuracy
  const float midHeading = math::wrapPi(pose_.headingRad + 0.5f * deltaYawRad);
  const float c = cosf(midHeading);
  const float s = sinf(midHeading);

  pose_.xM += forwardM * c - lateralM * s;
  pose_.yM += forwardM * s + lateralM * c;

  if (!imuHeadingActive) {
    pose_.headingRad = math::wrapPi(pose_.headingRad + deltaYawRad);
  }
}

float RingOdometry::radiusFromCenterM() const {
  return sqrtf(pose_.xM * pose_.xM + pose_.yM * pose_.yM);
}

RingZone RingOdometry::zone() const {
  const float r = radiusFromCenterM();
  if (r >= limitRadiusM_) return RingZone::BREACH_IMMINENT;
  if (r >= warnRadiusM_)  return RingZone::WARNING;
  return RingZone::SAFE;
}

bool RingOdometry::isFacingOutward() const {
  const float r = radiusFromCenterM();
  if (r < 0.04f) return false;  // Near center, any direction is safe
  const float hx = cosf(pose_.headingRad);
  const float hy = sinf(pose_.headingRad);
  return (pose_.xM * hx + pose_.yM * hy) > 0.0f;
}

bool RingOdometry::canMoveForwardSafely(float stepM) const {
  const float nextX = pose_.xM + stepM * cosf(pose_.headingRad);
  const float nextY = pose_.yM + stepM * sinf(pose_.headingRad);
  const float nextR = sqrtf(nextX * nextX + nextY * nextY);
  return nextR < limitRadiusM_;
}

bool RingOdometry::canStrafeSafely(float lateralM) const {
  const float nextX = pose_.xM - lateralM * sinf(pose_.headingRad);
  const float nextY = pose_.yM + lateralM * cosf(pose_.headingRad);
  const float nextR = sqrtf(nextX * nextX + nextY * nextY);
  return nextR < limitRadiusM_;
}

float RingOdometry::headingErrorToCenterRad() const {
  const float r = radiusFromCenterM();
  if (r < 0.02f) return 0.0f;
  const float angleToCenter = atan2f(-pose_.yM, -pose_.xM);
  return math::wrapPi(angleToCenter - pose_.headingRad);
}

}  // namespace karkinos
