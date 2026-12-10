#include "motion_library.h"

#include "config.h"

namespace karkinos {

namespace {

// Helper to keep keyframe tables compact and readable.
// Order: R_ANK_R, R_KNEE, R_HIP_P, R_HIP_R, L_HIP_R, L_HIP_P, L_KNEE, L_ANK_R,
//        R_SHLD, R_UARM, R_ELB, L_SHLD, L_UARM, L_ELB
constexpr Keyframe kf(
    float rAnkR, float rKnee, float rHipP, float rHipR,
    float lHipR, float lHipP, float lKnee, float lAnkR,
    float rShld, float rUArm, float rElb,
    float lShld, float lUArm, float lElb,
    uint16_t durMs) {
  return {{{rAnkR, rKnee, rHipP, rHipR,
            lHipR, lHipP, lKnee, lAnkR,
            rShld, rUArm, rElb,
            lShld, lUArm, lElb}},
          durMs};
}

// ============================================================================
// Calibrated 14-DOF Keyframe Tables (adapted from Karkinos SS mechanical offsets)
// ============================================================================

const Keyframe K_BATTLE_STANCE[] = {
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35, 10, 55,   35, -10, -55, 220)
};

const Keyframe K_WALK_FORWARD[] = {
    kf( 10, 20, -20,  10,   10, 70, -70,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf( 10, 20, -20,  10,   10, 70,   0,  10,   -20, -20, 40,   20, -20, -40, 110),
    kf(  0, 30,   0,   0,    0, 30,   0,   0,   -20, -10, 40,   20, -20, -40, 110),
    kf(-10, 30,   0, -10,  -10, 30,   0, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 70, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10,  0, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20,  20, -40, 110),
    kf(  0,  0, -30,   0,    0,  0, -30,   0,   -20,  20, 40,   20,  10, -40, 110),
    kf( 10,  0, -30,  10,   10,  0, -30,  10,   -20,  20, 40,   20, -20, -40, 110),
};

const Keyframe K_WALK_BACKWARD[] = {
    kf( 10, 20, -20,  10,   10, 70, -70,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf( 10, 20, -20,  10,   10,  0, -70,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0,  0, -30,   0,    0,  0, -30,   0,   -20,  20, 40,   20,  10, -40, 110),
    kf(-10,  0, -30, -10,  -10,  0, -30, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 70, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 70,   0, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0, 30,   0,   0,    0, 30,   0,   0,   -20, -10, 40,   20, -20, -40, 110),
    kf( 10, 30,   0,  10,   10, 30,   0,  10,   -20,  20, 40,   20, -20, -40, 110),
};

const Keyframe K_TURN_LEFT[] = {
    kf(-10, 20, -20, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 100),
    kf(-10, 70, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10,  0, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0,  0, -30,   0,    0,  0, -30,   0,   -20,  20, 40,   20, -20, -40, 130),
    kf(  0, 12, -24,   0,    0, 12, -24,   0,   -20,  20, 40,   20, -20, -40, 130),
    kf(  0, 20, -20,   0,    0, 20, -20,   0,   -20,   0, 20,   20,   0, -20, 140),
};

const Keyframe K_TURN_RIGHT[] = {
    kf( 10, 20, -20,  10,   10, 20, -20,  10,   -20,  20, 40,   20, -20, -40, 100),
    kf( 10, 20, -20,  10,   10, 70, -70,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf( 10, 20, -20,  10,   10, 70,   0,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0, 30,   0,   0,    0, 30,   0,   0,   -20,  20, 40,   20, -20, -40, 130),
    kf(  0, 24, -12,   0,    0, 24, -12,   0,   -20,  20, 40,   20, -20, -40, 130),
    kf(  0, 20, -20,   0,    0, 20, -20,   0,   -20,   0, 20,   20,   0, -20, 140),
};

const Keyframe K_STRAFE_LEFT[] = {
    kf( 10, 20, -20,  10,   10, 20, -20,  10,   -20,  20, 40,   20, -20, -40, 100),
    kf( 10, 20, -20,  10,   10, 70, -70,  10,   -20,  20, 40,   20, -20, -40, 100),
    kf( 10, 20, -20,  10,   20,  0,   0,  20,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 20, -20, -10,   10, 20, -20,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-20,  0,   0, -20,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 70, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0, 20, -20,   0,    0, 20, -20,   0,   -20,  20, 40,   20, -20, -40, 130),
};

const Keyframe K_STRAFE_RIGHT[] = {
    kf(-10, 20, -20, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 100),
    kf(-10, 70, -70, -10,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 100),
    kf(-20,  0,   0, -20,  -10, 20, -20, -10,   -20,  20, 40,   20, -20, -40, 110),
    kf(-10, 20, -20, -10,   10, 20, -20,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf( 10, 20, -20,  10,   20,  0,   0,  20,   -20,  20, 40,   20, -20, -40, 110),
    kf( 10, 20, -20,  10,   10, 70, -70,  10,   -20,  20, 40,   20, -20, -40, 110),
    kf(  0, 20, -20,   0,    0, 20, -20,   0,   -20,  20, 40,   20, -20, -40, 130),
};

const Keyframe K_PUNCH_LEFT[] = {
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -40,   0, 70,   40,   0, -70, 160),
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -40,  20, 70,   60, 100,   0, 180),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,  10, 55,   35, -10, -55, 200),
};

const Keyframe K_PUNCH_RIGHT[] = {
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -40,    0, 70,   40,   0, -70, 160),
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -60, -100,  0,   40, -20, -70, 180),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,   10, 55,   35, -10, -55, 200),
};

const Keyframe K_COMBO_ONE_TWO[] = {
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -40,    0, 70,   40,   0, -70, 150),
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -40,   20, 70,   60, 100,   0, 170),
    kf(0, 10, -20, 0,   0, 20, -10, 0,   -60, -100,  0,   40, -20, -70, 180),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,   10, 55,   35, -10, -55, 200),
};

const Keyframe K_SUMO_PUSH[] = {
    kf(0, 15, -25, 0,   0, 25, -15, 0,   -40,    0, 70,   40,   0, -70, 180),
    kf(0, 25, -85, 0,   0, 85, -25, 0,     0, -100,  0,    0, 100,   0, 240),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,   10, 55,   35, -10, -55, 260),
};

const Keyframe K_CROUCH_GUARD[] = {
    kf(0, 65, -85, 0,   0, 85, -65, 0,   -80, -95, 70,   80,  95, -70, 240),
    kf(0, 65, -85, 0,   0, 85, -65, 0,   -80, -95, 70,   80,  95, -70, 260),
};

// Face-down get-up (adapted from Karkinos SS roll + standup sequence)
const Keyframe K_RECOVER_PRONE[] = {
    kf(0, 50, -50, 0,   0, 50, -50, 0,   -20,   20,  40,    20,  -20,  -40, 280),
    kf(0, 70,  -5, 0,   0,  5, -70, 0,   -20,   30,  30,    20,  -30,  -30, 300),
    kf(0, 70, -90, 0,   0, 90, -70, 0,   -20,   40, 100,    20,  -40, -100, 320),
    kf(0, 70, -90, 0,   0, 90, -70, 0,   -20,  -50, 100,    20,   50, -100, 320),
    kf(0, 70,  -5, 0,   0,  5, -70, 0,   -20, -120, 100,    20,  120, -100, 340),
    kf(0, 70,  -5, 0,   0,  5, -70, 0,   -50,  -60,  50,    50,   60,  -50, 320),
    kf(0, 70, -50, 0,   0, 50, -70, 0,   -90,    0,  20,    90,    0,  -20, 320),
    kf(0, 70, -90, 0,   0, 90, -70, 0,  -115,   50, -10,   115,  -50,   10, 340),
    kf(0, 50, -50, 0,   0, 50, -50, 0,   -20,   20,  40,    20,  -20,  -40, 320),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,   10,  55,    35,  -10,  -55, 280),
};

// Face-up get-up (adapted from Karkinos SS upside-down sequence)
const Keyframe K_RECOVER_SUPINE[] = {
    kf(0, 50, -50, 0,   0, 50, -50, 0,   -20,  20,  40,   20, -20,  -40, 280),
    kf(0, 70,  -5, 0,   0,  5, -70, 0,   -20,  30,  30,   20, -30,  -30, 300),
    kf(0, 70, -90, 0,   0, 90, -70, 0,   -20,  40, 100,   20, -40, -100, 320),
    kf(0, 70, -90, 0,   0, 90, -70, 0,   -20, -95,  50,   20,  95,  -50, 360),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -20, -95,  50,   20,  95,  -50, 340),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,  10,  55,   35, -10,  -55, 280),
};

// Tuck and swing arms to roll off the side onto front/back
const Keyframe K_RECOVER_ROLL_SIDE[] = {
    kf(0, 40, -40,  15,   15, 40, -40,  15,   -90,  40,  80,   20, -80, -20, 300),
    kf(0, 60, -70, -15,  -15, 70, -60, -15,   -20, -80,  20,   90,  40, -80, 320),
};

const Keyframe K_VICTORY_POSE[] = {
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -20, -100, 50,   20, 100, -50, 320),
    kf(0, 20, -20, 0,   0, 20, -20, 0,   -35,   10, 55,   35, -10, -55, 280),
};

#define SPEC_ENTRY(arr, bal, df, dl, dy) \
  { arr, static_cast<uint8_t>(sizeof(arr) / sizeof((arr)[0])), bal, df, dl, dy }

const MotionSpec kSpecs[static_cast<uint8_t>(MotionId::COUNT)] = {
    SPEC_ENTRY(K_BATTLE_STANCE,     1.00f,  0.0f,             0.0f,           0.0f),
    SPEC_ENTRY(K_WALK_FORWARD,      0.45f,  STEP_FORWARD_M,   0.0f,           0.0f),
    SPEC_ENTRY(K_WALK_BACKWARD,     0.45f, -STEP_BACKWARD_M,  0.0f,           0.0f),
    SPEC_ENTRY(K_TURN_LEFT,         0.50f,  0.0f,             0.0f,           STEP_TURN_RAD),
    SPEC_ENTRY(K_TURN_RIGHT,        0.50f,  0.0f,             0.0f,          -STEP_TURN_RAD),
    SPEC_ENTRY(K_STRAFE_LEFT,       0.45f,  0.0f,             STEP_STRAFE_M,  0.0f),
    SPEC_ENTRY(K_STRAFE_RIGHT,      0.45f,  0.0f,            -STEP_STRAFE_M,  0.0f),
    SPEC_ENTRY(K_PUNCH_LEFT,        0.70f,  0.01f,            0.0f,           0.0f),
    SPEC_ENTRY(K_PUNCH_RIGHT,       0.70f,  0.01f,            0.0f,           0.0f),
    SPEC_ENTRY(K_COMBO_ONE_TWO,     0.65f,  0.015f,           0.0f,           0.0f),
    SPEC_ENTRY(K_SUMO_PUSH,         0.55f,  PUSH_LUNGE_M,     0.0f,           0.0f),
    SPEC_ENTRY(K_CROUCH_GUARD,      1.00f,  0.0f,             0.0f,           0.0f),
    SPEC_ENTRY(K_RECOVER_PRONE,     0.00f,  0.0f,             0.0f,           0.0f),
    SPEC_ENTRY(K_RECOVER_SUPINE,    0.00f,  0.0f,             0.0f,           0.0f),
    SPEC_ENTRY(K_RECOVER_ROLL_SIDE, 0.00f,  0.0f,             0.0f,           0.0f),
    SPEC_ENTRY(K_VICTORY_POSE,      0.90f,  0.0f,             0.0f,           0.0f),
};

#undef SPEC_ENTRY

const char* kMotionNames[static_cast<uint8_t>(MotionId::COUNT)] = {
    "BATTLE_STANCE", "WALK_FWD", "WALK_BACK", "TURN_LEFT", "TURN_RIGHT",
    "STRAFE_LEFT", "STRAFE_RIGHT", "PUNCH_LEFT", "PUNCH_RIGHT", "COMBO_1_2",
    "SUMO_PUSH", "CROUCH_GUARD", "RECOVER_PRONE", "RECOVER_SUPINE",
    "RECOVER_SIDE", "VICTORY"
};

}  // namespace

const MotionSpec& getMotionSpec(MotionId id) {
  const uint8_t idx = static_cast<uint8_t>(id);
  if (idx >= static_cast<uint8_t>(MotionId::COUNT)) {
    return kSpecs[0];
  }
  return kSpecs[idx];
}

const char* motionName(MotionId id) {
  const uint8_t idx = static_cast<uint8_t>(id);
  if (idx >= static_cast<uint8_t>(MotionId::COUNT)) return "UNKNOWN";
  return kMotionNames[idx];
}

void MotionPlayer::play(MotionId id, ServoDriver& driver, uint32_t nowMs) {
  currentId_ = id;
  frameIdx_  = 0;
  active_    = true;
  const MotionSpec& spec = getMotionSpec(id);
  driver.startTransition(spec.frames[0].pose, spec.frames[0].durationMs, nowMs);
}

void MotionPlayer::abort() {
  active_ = false;
}

bool MotionPlayer::update(ServoDriver& driver, uint32_t nowMs, const BalanceOutput* balanceCorr) {
  const MotionSpec& spec = getMotionSpec(currentId_);
  driver.update(nowMs, balanceCorr, active_ ? spec.balanceGainScale : 1.0f);

  if (!active_) return false;
  if (driver.isBusy(nowMs)) return false;

  ++frameIdx_;
  if (frameIdx_ < spec.frameCount) {
    driver.startTransition(spec.frames[frameIdx_].pose,
                           spec.frames[frameIdx_].durationMs, nowMs);
    return false;
  }

  active_ = false;
  return true;
}

}  // namespace karkinos
