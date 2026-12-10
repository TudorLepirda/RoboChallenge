#include <unity.h>
#include <math.h>

#include "math_utils.h"
#include "ring_odometry.h"

using namespace karkinos;

void test_ring_starts_safe_at_center() {
  RingOdometry ring;
  TEST_ASSERT_EQUAL(RingZone::SAFE, ring.zone());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, ring.radiusFromCenterM());
  TEST_ASSERT_TRUE(ring.canMoveForwardSafely(STEP_FORWARD_M));
}

void test_ring_detects_warning_and_breach() {
  RingOdometry ring;
  // Walk straight forward (+X) until reaching the 0.42 m safety limit
  for (int i = 0; i < 8; ++i) {
    ring.recordStep(0.055f, 0.0f, 0.0f, false);
  }
  TEST_ASSERT_EQUAL(RingZone::BREACH_IMMINENT, ring.zone());
  TEST_ASSERT_TRUE(ring.isFacingOutward());
  TEST_ASSERT_FALSE(ring.canMoveForwardSafely(STEP_FORWARD_M));

  // Heading error back to center should be ~PI (turn around 180 deg)
  TEST_ASSERT_FLOAT_WITHIN(0.05f, math::PI_F, fabsf(ring.headingErrorToCenterRad()));
}

void test_ring_allows_stepping_back_inward() {
  RingOdometry ring;
  ring.reset(0.40f, 0.0f, math::PI_F);  // Near edge, but facing back to center
  TEST_ASSERT_FALSE(ring.isFacingOutward());
  TEST_ASSERT_TRUE(ring.canMoveForwardSafely(STEP_FORWARD_M));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, ring.headingErrorToCenterRad());
}

void test_ring_strafe_geofence() {
  RingOdometry ring;
  ring.reset(0.0f, 0.40f, 0.0f);  // Near +Y (left) edge facing +X
  TEST_ASSERT_FALSE(ring.canStrafeSafely(STEP_STRAFE_M));   // Left goes out
  TEST_ASSERT_TRUE(ring.canStrafeSafely(-STEP_STRAFE_M));   // Right goes in
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_ring_starts_safe_at_center);
  RUN_TEST(test_ring_detects_warning_and_breach);
  RUN_TEST(test_ring_allows_stepping_back_inward);
  RUN_TEST(test_ring_strafe_geofence);
  return UNITY_END();
}
