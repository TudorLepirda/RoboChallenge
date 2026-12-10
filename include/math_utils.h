#pragma once

#include <math.h>
#include <stdint.h>

namespace karkinos {
namespace math {

constexpr float PI_F      = 3.14159265358979323846f;
constexpr float TWO_PI_F  = 6.28318530717958647692f;
constexpr float DEG2RAD_F = PI_F / 180.0f;
constexpr float RAD2DEG_F = 180.0f / PI_F;

inline float clamp(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

inline float lerp(float a, float b, float t) {
  return a + (b - a) * clamp(t, 0.0f, 1.0f);
}

// Minimum-jerk (quintic) easing curve: zero velocity & zero acceleration at endpoints.
// s(u) = 10u^3 - 15u^4 + 6u^5, u in [0, 1]
inline float minJerkEase(float u) {
  u = clamp(u, 0.0f, 1.0f);
  const float u2 = u * u;
  const float u3 = u2 * u;
  return u3 * (10.0f + u * (-15.0f + 6.0f * u));
}

// Wrap angle in radians to [-PI, +PI]
inline float wrapPi(float rad) {
  while (rad > PI_F)  rad -= TWO_PI_F;
  while (rad < -PI_F) rad += TWO_PI_F;
  return rad;
}

// Wrap angle in degrees to [-180, +180]
inline float wrap180(float deg) {
  while (deg > 180.0f)  deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// Fast 5-element median filter (insertion sort on stack copy) for ToF spike rejection
inline uint16_t median5(const uint16_t samples[5]) {
  uint16_t a[5] = {samples[0], samples[1], samples[2], samples[3], samples[4]};
  for (int i = 1; i < 5; ++i) {
    uint16_t key = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > key) {
      a[j + 1] = a[j];
      --j;
    }
    a[j + 1] = key;
  }
  return a[2];
}

struct Vec2 {
  float x = 0.0f;
  float y = 0.0f;

  float norm() const { return sqrtf(x * x + y * y); }
  float dot(const Vec2& o) const { return x * o.x + y * o.y; }
};

}  // namespace math
}  // namespace karkinos
