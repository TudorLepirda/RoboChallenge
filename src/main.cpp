#include <Arduino.h>
#include <Wire.h>

#include "balance_controller.h"
#include "combat_fsm.h"
#include "config.h"
#include "imu_sensor.h"
#include "motion_library.h"
#include "ring_odometry.h"
#include "servo_driver.h"
#include "tof_sensor.h"

using namespace karkinos;

namespace {

ServoDriver       gServos;
ImuSensor         gImu;
TofSensor         gTof;
BalanceController gBalance;
RingOdometry      gRing;
MotionPlayer      gPlayer;
CombatFSM         gFsm;

uint32_t gLastTickMs      = 0;
uint32_t gLastTelemetryMs = 0;

void printTelemetry(uint32_t nowMs, const BalanceOutput& bal) {
  if (!ENABLE_SERIAL_TELEMETRY) return;
  if ((nowMs - gLastTelemetryMs) < 200) return;  // 5 Hz compact log
  gLastTelemetryMs = nowMs;

  const auto& att  = gImu.attitude();
  const auto& tgt  = gTof.reading();
  const auto& pose = gRing.pose();

  Serial.printf(
      "[%lu] ST=%s MOT=%s | P=%.1f R=%.1f Y=%.1f stab=%.2f | ToF=%umm | Ring=(%.2f,%.2f r=%.2fm)\n",
      static_cast<unsigned long>(nowMs),
      CombatFSM::stateName(gFsm.state()),
      motionName(gPlayer.currentMotion()),
      att.pitchDeg, att.rollDeg, att.yawDeg, bal.stability,
      tgt.distanceMm,
      pose.xM, pose.yM, gRing.radiusFromCenterM());
}

}  // namespace

void setup() {
  // Never block on USB Serial so the robot starts instantly on battery power-on
  Serial.begin(115200);
  Serial.println(F("\n=== Karkinos-14 | RoboChallenge 2026 ==="));

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);

  // 1. Attach all 14 servos and hold battle stance immediately
  if (!gServos.begin()) {
    Serial.println(F("[WARN] One or more servo channels failed to attach."));
  }
  const MotionSpec& stance = getMotionSpec(MotionId::BATTLE_STANCE);
  gServos.snapToPose(stance.frames[0].pose);

  // 2. Initialize IMU + rapid gyro zero-bias calibration (~200 ms)
  if (gImu.begin()) {
    gImu.calibrateGyroBias(IMU_CAL_SAMPLES);
    Serial.println(F("[OK] MPU6050 online & calibrated."));
  } else {
    Serial.println(F("[WARN] MPU6050 not detected - running open-loop fallback."));
  }

  // 3. Initialize VL53L0X ToF distance sensor
  if (gTof.begin()) {
    Serial.println(F("[OK] VL53L0X ToF online."));
  } else {
    Serial.println(F("[WARN] VL53L0X not detected - running sweep-only fallback."));
  }

  // 4. Initialize 1-meter virtual ring origin at power-on position
  gRing.reset(0.0f, 0.0f, 0.0f);

#if START_DELAY_MS > 0
  Serial.printf("[INFO] Competition start delay: %d ms...\n", START_DELAY_MS);
  delay(START_DELAY_MS);
#endif

  gLastTickMs = millis();
  Serial.println(F("[GO] Autonomous combat active."));
}

void loop() {
  const uint32_t nowMs = millis();
  if ((nowMs - gLastTickMs) < CONTROL_PERIOD_MS) {
    return;
  }
  const float dtS = static_cast<float>(nowMs - gLastTickMs) * 0.001f;
  gLastTickMs = nowMs;

  // 1. Sense
  gImu.update(dtS, nowMs);
  gTof.update(dtS);
  if (gImu.isOnline()) {
    gRing.setHeadingFromImuDeg(gImu.attitude().yawDeg);
  }

  // 2. Compute real-time PD attitude balance correction
  const BalanceOutput bal = gBalance.compute(gImu.attitude());

  // 3. Advance non-blocking servo trajectory & update 1m ring odometry on completion
  const MotionId activeMotion = gPlayer.currentMotion();
  const bool motionFinished = gPlayer.update(gServos, nowMs, &bal);
  if (motionFinished) {
    const MotionSpec& spec = getMotionSpec(activeMotion);
    gRing.recordStep(spec.deltaForwardM, spec.deltaLateralM,
                     spec.deltaYawRad, gImu.isOnline());
  }

  // 4. Run autonomous combat FSM
  DecisionInput in;
  in.fallPosture = gImu.fallPosture();
  in.stability   = bal.stability;
  in.target      = gTof.reading();
  in.ring        = gRing;
  in.motionBusy  = gPlayer.isPlaying();

  const DecisionOutput out = gFsm.decide(in);
  if (out.abortCurrent) {
    gPlayer.abort();
  }
  if (out.triggerMotion) {
    gPlayer.play(out.nextMotion, gServos, nowMs);
  }

  // 5. Optional diagnostics
  printTelemetry(nowMs, bal);
}
