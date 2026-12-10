#pragma once

#include <stdint.h>
#include "kinematics.h"
#include "servo_driver.h"

namespace karkinos {

enum class MotionId : uint8_t {
  BATTLE_STANCE = 0,
  WALK_FORWARD,
  WALK_BACKWARD,
  TURN_LEFT,
  TURN_RIGHT,
  STRAFE_LEFT,
  STRAFE_RIGHT,
  PUNCH_LEFT,
  PUNCH_RIGHT,
  COMBO_ONE_TWO,
  SUMO_PUSH,
  CROUCH_GUARD,
  RECOVER_PRONE,
  RECOVER_SUPINE,
  RECOVER_ROLL_SIDE,
  VICTORY_POSE,
  COUNT
};

struct Keyframe {
  Pose14   pose;
  uint16_t durationMs;
};

struct MotionSpec {
  const Keyframe* frames;
  uint8_t         frameCount;
  float           balanceGainScale;  // 0.0 during recovery, 0.45 walking, 1.0 stance
  float           deltaForwardM;     // Estimated forward displacement per cycle
  float           deltaLateralM;     // Estimated left (+) / right (-) displacement
  float           deltaYawRad;       // Estimated CCW yaw change per cycle
};

const MotionSpec& getMotionSpec(MotionId id);
const char* motionName(MotionId id);

// Non-blocking keyframe sequence player driving ServoDriver.
class MotionPlayer {
 public:
  void play(MotionId id, ServoDriver& driver, uint32_t nowMs);
  void abort();

  // Returns true on the exact tick a motion sequence finishes.
  bool update(ServoDriver& driver, uint32_t nowMs, const BalanceOutput* balanceCorr);

  bool isPlaying() const { return active_; }
  MotionId currentMotion() const { return currentId_; }

 private:
  bool     active_     = false;
  MotionId currentId_  = MotionId::BATTLE_STANCE;
  uint8_t  frameIdx_   = 0;
};

}  // namespace karkinos
