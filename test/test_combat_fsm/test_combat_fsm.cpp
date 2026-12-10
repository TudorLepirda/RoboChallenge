#include <unity.h>

#include "combat_fsm.h"
#include "math_utils.h"

using namespace karkinos;

void test_fall_recovery_has_highest_priority() {
  CombatFSM fsm;
  DecisionInput in;
  in.fallPosture = FallPosture::FALLEN_PRONE;
  in.motionBusy  = true;  // Must abort mid-motion

  const DecisionOutput out = fsm.decide(in);
  TEST_ASSERT_EQUAL(CombatState::RECOVER, out.state);
  TEST_ASSERT_TRUE(out.abortCurrent);
  TEST_ASSERT_TRUE(out.triggerMotion);
  TEST_ASSERT_EQUAL(MotionId::RECOVER_PRONE, out.nextMotion);
}

void test_ring_breach_overrides_opponent_attack() {
  CombatFSM fsm;
  DecisionInput in;
  in.ring.reset(0.44f, 0.0f, 0.0f);  // Past 0.42 m limit, facing outward
  in.target.valid      = true;
  in.target.distanceMm = 180;
  in.target.zone       = TargetZone::STRIKE;

  const DecisionOutput out = fsm.decide(in);
  TEST_ASSERT_EQUAL(CombatState::RING_RETURN, out.state);
  TEST_ASSERT_TRUE(out.triggerMotion);
  // Must pivot toward center, NOT punch/walk forward out of the ring
  TEST_ASSERT_TRUE(out.nextMotion == MotionId::TURN_LEFT ||
                   out.nextMotion == MotionId::TURN_RIGHT);
}

void test_strike_range_triggers_punch_combo() {
  CombatFSM fsm;
  DecisionInput in;
  in.ring.reset(0.0f, 0.0f, 0.0f);
  in.target.valid      = true;
  in.target.distanceMm = 175;
  in.target.zone       = TargetZone::STRIKE;

  const DecisionOutput out = fsm.decide(in);
  TEST_ASSERT_EQUAL(CombatState::STRIKE, out.state);
  TEST_ASSERT_TRUE(out.triggerMotion);
  TEST_ASSERT_EQUAL(MotionId::COMBO_ONE_TWO, out.nextMotion);
}

void test_low_stability_triggers_crouch_guard() {
  CombatFSM fsm;
  DecisionInput in;
  in.stability = 0.30f;

  const DecisionOutput out = fsm.decide(in);
  TEST_ASSERT_EQUAL(CombatState::DEFEND, out.state);
  TEST_ASSERT_EQUAL(MotionId::CROUCH_GUARD, out.nextMotion);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_fall_recovery_has_highest_priority);
  RUN_TEST(test_ring_breach_overrides_opponent_attack);
  RUN_TEST(test_strike_range_triggers_punch_combo);
  RUN_TEST(test_low_stability_triggers_crouch_guard);
  return UNITY_END();
}
