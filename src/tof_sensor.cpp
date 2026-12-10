#include "tof_sensor.h"

#include "math_utils.h"

namespace karkinos {

bool TofSensor::begin() {
#ifndef UNIT_TEST_NATIVE
  tof_.setAddress(VL53L0X_I2C_ADDR);
  tof_.setTimeout(40);
  if (!tof_.init()) {
    online_ = false;
    return false;
  }
  // 20 ms timing budget matches our 50 Hz control tick
  tof_.setMeasurementTimingBudget(20000);
  tof_.startContinuous(20);
  online_ = true;
  return true;
#else
  online_ = false;
  return false;
#endif
}

TargetZone TofSensor::classifyZone(uint16_t distanceMm) {
  if (distanceMm > TOF_DETECT_MM)    return TargetZone::NONE;
  if (distanceMm <= TOF_CLINCH_MM)   return TargetZone::CLINCH;
  if (distanceMm <= TOF_STRIKE_MM)   return TargetZone::STRIKE;
  if (distanceMm <= TOF_APPROACH_MM) return TargetZone::APPROACH;
  return TargetZone::FAR;
}

void TofSensor::update(float dtS) {
#ifndef UNIT_TEST_NATIVE
  if (!online_) {
    reading_.valid = false;
    reading_.zone  = TargetZone::NONE;
    return;
  }

  uint16_t raw = tof_.readRangeContinuousMillimeters();
  if (tof_.timeoutOccurred() || raw == 0 || raw > TOF_MAX_VALID_MM) {
    raw = TOF_MAX_VALID_MM + 50;
  }

  ringBuf_[bufIdx_] = raw;
  bufIdx_ = (bufIdx_ + 1) % 5;

  const uint16_t med = math::median5(ringBuf_);
  prevFiltered_ = filteredMm_;
  filteredMm_   = 0.65f * static_cast<float>(med) + 0.35f * filteredMm_;

  const uint16_t distMm = static_cast<uint16_t>(filteredMm_);
  reading_.distanceMm      = distMm;
  reading_.valid           = (distMm <= TOF_MAX_VALID_MM);
  reading_.zone            = classifyZone(distMm);
  reading_.closingSpeedMmS = (dtS > 1e-4f) ? ((prevFiltered_ - filteredMm_) / dtS) : 0.0f;
#else
  (void)dtS;
#endif
}

}  // namespace karkinos
