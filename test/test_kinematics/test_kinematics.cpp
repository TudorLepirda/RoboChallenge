#include <unity.h>
#include <math.h>

#include "balance_controller.h"
#include "kinematics.h"
#include "math_utils.h"

using namespace karkinos;

void test_min_jerk_endpoints_and_midpoint() {
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, math::minJerkEase(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, math::minJerkEase(0.5f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, math::minJerkEase(1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, math::minJerkEase(-0.2f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, math::minJerkEase(1.4f));
}

void test_median5_rejects_tof_outliers() {
  const uint16_t noisy[5] = {180, 9999, 185, 12, 182};
  TEST_ASSERT_EQUAL_UINT16(182, math::median5(noisy));
}

void test_leg_ik_nominal_crouch() {
  // Two equal links (72 mm each): vertical reach 120 mm, x = 0 -> symmetric bend
  const LegIKResult ik = solveLegIK2D(0.0f, 0.120f, 0.072f, 0.072f);
  TEST_ASSERT_TRUE(ik.reachable);
  TEST_ASSERT_TRUE(ik.hipPitchDeg > 25.0f && ik.hipPitchDeg < 45.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, ik.hipPitchDeg * 2.0f, ik.kneePitchDeg);
}

void test_leg_ik_clamps_unreachable_target() {
  const LegIKResult ik = solveLegIK2D(0.0f, 0.30f, 0.072f, 0.072f);
  TEST_ASSERT_FALSE(ik.reachable);
  TEST_ASSERT_TRUE(ik.kneePitchDeg >= 0.0f);
}

void test_balance_pd_deadband_and_saturation() {
  BalanceController ctrl;
  AttitudeState flat{};
  flat.pitchDeg = 0.8f;  // Inside deadband
  const BalanceOutput outFlat = ctrl.compute(flat);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, outFlat.pitchCorrDeg);
  TEST_ASSERT_TRUE(outFlat.stability > 0.95f);

  AttitudeState tilted{};
  tilted.pitchDeg = 45.0f;
  tilted.pitchRateDegS = 60.0f;
  const BalanceOutput outTilted = ctrl.compute(tilted);
  TEST_ASSERT_TRUE(outTilted.pitchCorrDeg < 0.0f);
  TEST_ASSERT_TRUE(fabsf(outTilted.pitchCorrDeg) <= BALANCE_MAX_CORR_DEG + 1e-4f);
  TEST_ASSERT_TRUE(outTilted.stability < 0.35f);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_min_jerk_endpoints_and_midpoint);
  RUN_TEST(test_median5_rejects_tof_outliers);
  RUN_TEST(test_leg_ik_nominal_crouch);
  RUN_TEST(test_leg_ik_clamps_unreachable_target);
  RUN_TEST(test_balance_pd_deadband_and_saturation);
  return UNITY_END();
}
