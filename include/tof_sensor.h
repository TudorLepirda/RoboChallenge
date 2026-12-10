#pragma once

#include <stdint.h>
#include "config.h"

#ifndef UNIT_TEST_NATIVE
#include <VL53L0X.h>
#endif

namespace karkinos {

enum class TargetZone : uint8_t {
  NONE = 0,  // Nothing within 1m ring
  FAR,       // Detected, needs approach
  APPROACH,  // Mid-range, closing in
  STRIKE,    // Optimal punch range
  CLINCH     // Point-blank, push or guard
};

struct TargetReading {
  uint16_t   distanceMm    = 0xFFFF;
  float      closingSpeedMmS = 0.0f;  // Positive = opponent getting closer
  TargetZone zone          = TargetZone::NONE;
  bool       valid         = false;
};

class TofSensor {
 public:
  bool begin();
  void update(float dtS);

  bool isOnline() const { return online_; }
  const TargetReading& reading() const { return reading_; }

  static TargetZone classifyZone(uint16_t distanceMm);

 private:
#ifndef UNIT_TEST_NATIVE
  VL53L0X tof_;
#endif

  bool          online_       = false;
  uint16_t      ringBuf_[5]   = {999, 999, 999, 999, 999};
  uint8_t       bufIdx_       = 0;
  float         filteredMm_   = 999.0f;
  float         prevFiltered_ = 999.0f;
  TargetReading reading_{};
};

}  // namespace karkinos
