#include "combat_fsm.h"

#include <math.h>
#include "config.h"

namespace karkinos {

const char* CombatFSM::stateName(CombatState s) {
  switch (s) {
    case CombatState::SEARCH:      return "SEARCH";
    case CombatState::APPROACH:    return "APPROACH";
    case CombatState::STRIKE:      return "STRIKE";
    case CombatState::DEFEND:      return "DEFEND";
    case CombatState::RING_RETURN: return "RING_RETURN";
    case CombatState::RECOVER:     return "RECOVER";
    default:                       return "UNKNOWN";
  }
}

DecisionOutput CombatFSM::decide(const DecisionInput& in) {
  DecisionOutput out;

  // --------------------------------------------------------------------------
  // Priority 0: Fall recovery overrides everything (even mid-motion)
  // --------------------------------------------------------------------------
  if (in.fallPosture != FallPosture::UPRIGHT) {
    const bool alreadyRecovering = (state_ == CombatState::RECOVER && in.motionBusy);
    state_ = CombatState::RECOVER;
    out.state = state_;
    if (!alreadyRecovering) {
      out.abortCurrent  = true;
      out.triggerMotion = true;
      switch (in.fallPosture) {
        case FallPosture::FALLEN_PRONE:
          out.nextMotion = MotionId::RECOVER_PRONE;
          break;
        case FallPosture::FALLEN_SUPINE:
          out.nextMotion = MotionId::RECOVER_SUPINE;
          break;
        default:
          out.nextMotion = MotionId::RECOVER_ROLL_SIDE;
          break;
      }
    }
    return out;
  }

  // Wait for current non-blocking motion to complete before issuing next command
  if (in.motionBusy) {
    out.state = state_;
    return out;
  }

  // --------------------------------------------------------------------------
  // Priority 1: 1-Meter Virtual Ring Geofence (never leave the ring)
  // --------------------------------------------------------------------------
  if (in.ring.zone() == RingZone::BREACH_IMMINENT) {
    returningToCenter_ = true;
  } else if (returningToCenter_ && in.ring.isInsideSafeReturnZone()) {
    returningToCenter_ = false;
  }

  if (returningToCenter_) {
    state_ = CombatState::RING_RETURN;
    out.state = state_;
    out.triggerMotion = true;

    const float errRad = in.ring.headingErrorToCenterRad();
    if (fabsf(errRad) > 0.35f) {
      out.nextMotion = (errRad > 0.0f) ? MotionId::TURN_LEFT : MotionId::TURN_RIGHT;
    } else {
      out.nextMotion = MotionId::WALK_FORWARD;
    }
    return out;
  }

  // --------------------------------------------------------------------------
  // Priority 2: Active stability defense if shoved hard by opponent
  // --------------------------------------------------------------------------
  if (in.stability < 0.45f) {
    state_ = CombatState::DEFEND;
    out.state = state_;
    out.triggerMotion = true;
    out.nextMotion = MotionId::CROUCH_GUARD;
    return out;
  }

  // --------------------------------------------------------------------------
  // Priority 3: Opponent engagement (VL53L0X ToF target lock)
  // --------------------------------------------------------------------------
  if (in.target.valid && in.target.zone != TargetZone::NONE) {
    searchSteps_ = 0;

    if (in.target.zone == TargetZone::CLINCH || in.target.zone == TargetZone::STRIKE) {
      state_ = CombatState::STRIKE;
      out.state = state_;
      out.triggerMotion = true;
      out.nextMotion = pickAttackMotion(in);
      return out;
    }

    // FAR or APPROACH: close distance only if it won't breach the 1m perimeter
    state_ = CombatState::APPROACH;
    out.state = state_;
    out.triggerMotion = true;
    if (in.ring.canMoveForwardSafely(STEP_FORWARD_M)) {
      out.nextMotion = MotionId::WALK_FORWARD;
    } else if (in.ring.canStrafeSafely(STEP_STRAFE_M)) {
      // Near perimeter: circle laterally to bait opponent instead of stepping out
      out.nextMotion = MotionId::STRAFE_LEFT;
    } else if (in.ring.canStrafeSafely(-STEP_STRAFE_M)) {
      out.nextMotion = MotionId::STRAFE_RIGHT;
    } else {
      out.nextMotion = MotionId::CROUCH_GUARD;
    }
    return out;
  }

  // --------------------------------------------------------------------------
  // Priority 4: Active radar sweep search inside the ring
  // --------------------------------------------------------------------------
  state_ = CombatState::SEARCH;
  out.state = state_;
  out.triggerMotion = true;
  out.nextMotion = pickSearchMotion(in);
  return out;
}

MotionId CombatFSM::pickAttackMotion(const DecisionInput& in) {
  ++attackCounter_;

  if (in.target.zone == TargetZone::CLINCH) {
    if (in.ring.canMoveForwardSafely(PUSH_LUNGE_M)) {
      return MotionId::SUMO_PUSH;
    }
    // Too close to edge for a forward lunge: pivot/strafe off the line
    return in.ring.canStrafeSafely(STEP_STRAFE_M)
               ? MotionId::STRAFE_LEFT
               : MotionId::CROUCH_GUARD;
  }

  // Varied strike pattern in punching range
  switch (attackCounter_ % 4) {
    case 1:  return MotionId::COMBO_ONE_TWO;
    case 2:  return MotionId::PUNCH_LEFT;
    case 3:  return MotionId::PUNCH_RIGHT;
    default:
      return in.ring.canMoveForwardSafely(PUSH_LUNGE_M)
                 ? MotionId::SUMO_PUSH
                 : MotionId::COMBO_ONE_TWO;
  }
}

MotionId CombatFSM::pickSearchMotion(const DecisionInput& in) {
  ++searchSteps_;

  // Every 6 sweep turns, flip scan direction or step toward center if drifted
  if (searchSteps_ >= 6) {
    searchSteps_ = 0;
    searchTurnLeft_ = !searchTurnLeft_;
    if (in.ring.radiusFromCenterM() > 0.18f && !in.ring.isFacingOutward() &&
        in.ring.canMoveForwardSafely(STEP_FORWARD_M)) {
      return MotionId::WALK_FORWARD;
    }
  }

  return searchTurnLeft_ ? MotionId::TURN_LEFT : MotionId::TURN_RIGHT;
}

}  // namespace karkinos
