#pragma once

#include <stdint.h>

namespace karkinos {

// ============================================================================
// Joint Enumeration (14-DOF Karkinos SS layout, wrist/hand servos omitted)
// ============================================================================
enum JointId : uint8_t {
  J_R_ANKLE_ROLL = 0,   // Right foot lateral tilt
  J_R_KNEE_PITCH = 1,   // Right lower leg pitch
  J_R_HIP_PITCH  = 2,   // Right upper leg pitch
  J_R_HIP_ROLL   = 3,   // Right hip lateral sway
  J_L_HIP_ROLL   = 4,   // Left hip lateral sway
  J_L_HIP_PITCH  = 5,   // Left upper leg pitch
  J_L_KNEE_PITCH = 6,   // Left lower leg pitch
  J_L_ANKLE_ROLL = 7,   // Left foot lateral tilt
  J_R_SHOULDER   = 8,   // Right shoulder pitch/abduction
  J_R_UPPER_ARM  = 9,   // Right upper arm swing
  J_R_ELBOW      = 10,  // Right forearm flexion
  J_L_SHOULDER   = 11,  // Left shoulder pitch/abduction
  J_L_UPPER_ARM  = 12,  // Left upper arm swing
  J_L_ELBOW      = 13,  // Left forearm flexion
  JOINT_COUNT    = 14
};

// ============================================================================
// Hardware Pinout (ESP32 DevKit v1 - 14 direct PWM pins via step-down BEC)
// GPIO 21 (SDA) and GPIO 22 (SCL) are reserved for I2C (MPU6050 + VL53L0X).
// ============================================================================
constexpr uint8_t SERVO_PINS[JOINT_COUNT] = {
    13,  // J_R_ANKLE_ROLL
    14,  // J_R_KNEE_PITCH
    27,  // J_R_HIP_PITCH
    26,  // J_R_HIP_ROLL
    16,  // J_L_HIP_ROLL
    4,   // J_L_HIP_PITCH
    17,  // J_L_KNEE_PITCH
    15,  // J_L_ANKLE_ROLL
    32,  // J_R_SHOULDER
    33,  // J_R_UPPER_ARM
    25,  // J_R_ELBOW
    19,  // J_L_SHOULDER
    18,  // J_L_UPPER_ARM
    5    // J_L_ELBOW
};

constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;

constexpr uint8_t MPU6050_I2C_ADDR = 0x68;
constexpr uint8_t VL53L0X_I2C_ADDR = 0x29;

// ============================================================================
// Mechanical Zero (Neutral Calibration Pose from Karkinos SS geometry)
// ============================================================================
constexpr float SERVO_NEUTRAL_DEG[JOINT_COUNT] = {
    130.0f,  // J_R_ANKLE_ROLL  (90 + 40)
    50.0f,   // J_R_KNEE_PITCH  (90 - 40)
    130.0f,  // J_R_HIP_PITCH   (90 + 40)
    130.0f,  // J_R_HIP_ROLL    (90 + 40)
    50.0f,   // J_L_HIP_ROLL    (90 - 40)
    50.0f,   // J_L_HIP_PITCH   (90 - 40)
    130.0f,  // J_L_KNEE_PITCH  (90 + 40)
    50.0f,   // J_L_ANKLE_ROLL  (90 - 40)
    130.0f,  // J_R_SHOULDER    (90 + 40)
    130.0f,  // J_R_UPPER_ARM   (90 + 40)
    50.0f,   // J_R_ELBOW       (90 - 40)
    50.0f,   // J_L_SHOULDER    (90 - 40)
    50.0f,   // J_L_UPPER_ARM   (90 - 40)
    130.0f   // J_L_ELBOW       (90 + 40)
};

// Fine trim offsets (degrees) determined on the bench via tools/servo_calibration.ino
constexpr float SERVO_TRIM_DEG[JOINT_COUNT] = {
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f
};

// Software angle limits to protect 3D-printed brackets and servo gears
constexpr float SERVO_MIN_DEG = 10.0f;
constexpr float SERVO_MAX_DEG = 170.0f;
constexpr int   SERVO_MIN_US  = 500;
constexpr int   SERVO_MAX_US  = 2400;

// ============================================================================
// Mechanical Dimensions (meters) for 2-Link Planar Leg IK & ZMP
// ============================================================================
constexpr float LEG_THIGH_LENGTH_M = 0.072f;   // Hip pitch to knee pitch
constexpr float LEG_SHIN_LENGTH_M  = 0.072f;   // Knee pitch to ankle roll
constexpr float HIP_HALF_WIDTH_M   = 0.036f;   // Half distance between hip rolls
constexpr float COM_NOMINAL_H_M    = 0.165f;   // Nominal CoM height in battle stance

// ============================================================================
// Control Loop & Boot Timing
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_MS = 20;     // 50 Hz deterministic control loop
constexpr float    CONTROL_DT_S      = 0.020f;
constexpr uint16_t IMU_CAL_SAMPLES   = 40;     // ~200 ms fast gyro zeroing on power-on

#ifndef START_DELAY_MS
#define START_DELAY_MS 0
#endif

// ============================================================================
// RoboChallenge 1-Meter Virtual Ring Geofence (meters)
// ============================================================================
constexpr float RING_DIAMETER_M      = 1.00f;
constexpr float RING_RADIUS_M        = 0.50f;
constexpr float RING_WARN_RADIUS_M   = 0.35f;  // Block outward lunges beyond this
constexpr float RING_LIMIT_RADIUS_M  = 0.42f;  // Hard override: turn & return to center
constexpr float RING_SAFE_RETURN_M   = 0.24f;  // Hysteresis target before resuming combat

// Empirical dead-reckoning displacements per gait cycle (calibrated on dohyo mat)
constexpr float STEP_FORWARD_M       = 0.055f;
constexpr float STEP_BACKWARD_M      = 0.048f;
constexpr float STEP_STRAFE_M        = 0.040f;
constexpr float STEP_TURN_RAD        = 0.38f;  // ~22 deg per turn cycle
constexpr float PUSH_LUNGE_M         = 0.035f;

// ============================================================================
// Balance Controller & Fall Detection Thresholds
// ============================================================================
constexpr float BALANCE_KP_PITCH     = 0.42f;
constexpr float BALANCE_KD_PITCH     = 0.06f;
constexpr float BALANCE_KP_ROLL      = 0.48f;
constexpr float BALANCE_KD_ROLL      = 0.07f;
constexpr float BALANCE_MAX_CORR_DEG = 14.0f;

constexpr float FALL_PITCH_DEG       = 58.0f;  // Forward/backward fall threshold
constexpr float FALL_ROLL_DEG        = 65.0f;  // Sideways fall threshold
constexpr uint32_t FALL_CONFIRM_MS   = 380;    // Debounce impact spikes

// ============================================================================
// Opponent Detection (VL53L0X ToF thresholds in mm)
// ============================================================================
constexpr uint16_t TOF_MAX_VALID_MM     = 950;  // Ignore reflections outside 1m ring
constexpr uint16_t TOF_DETECT_MM        = 750;  // Opponent acquired
constexpr uint16_t TOF_APPROACH_MM      = 320;  // Close-quarters combat zone
constexpr uint16_t TOF_STRIKE_MM        = 210;  // Punching range
constexpr uint16_t TOF_CLINCH_MM        = 115;  // Too close -> sumo shove / guard

// Enable/disable compact CSV telemetry over USB Serial (115200 baud)
constexpr bool ENABLE_SERIAL_TELEMETRY = true;

}  // namespace karkinos
