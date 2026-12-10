#pragma once

#include <stdint.h>
#include "balance_controller.h"
#include "imu_sensor.h"
#include "motion_library.h"
#include "ring_odometry.h"
#include "tof_sensor.h"

namespace karkinos {

enum class CombatState : uint8_t {
  SEARCH = 0,
  APPROACH,
  STRIKE,
  DEFEND,
  RING_RETURN,
  RECOVER
};

struct DecisionInput {
  FallPosture   fallPosture = FallPosture::UPRIGHT;
  float         stability   = 1.0f;
  TargetReading target{};
  RingOdometry  ring{};
  bool          motionBusy  = false;
};

struct DecisionOutput {
  CombatState state         = CombatState::SEARCH;
  MotionId    nextMotion    = MotionId::BATTLE_STANCE;
  bool        triggerMotion = false;
  bool        abortCurrent  = false;
};

class CombatFSM {
 public:
  DecisionOutput decide(const DecisionInput& in);
  CombatState state() const { return state_; }
  static const char* stateName(CombatState s);

 private:
  MotionId pickAttackMotion(const DecisionInput& in);
  MotionId pickSearchMotion(const DecisionInput& in);

  CombatState state_             = CombatState::SEARCH;
  bool        returningToCenter_ = false;
  bool        searchTurnLeft_    = true;
  uint8_t     searchSteps_       = 0;
  uint8_t     attackCounter_     = 0;
};

}  // namespace karkinos
