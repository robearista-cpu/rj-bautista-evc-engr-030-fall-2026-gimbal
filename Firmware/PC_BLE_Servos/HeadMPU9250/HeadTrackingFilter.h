#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

// Work in floating-point nominal servo degrees BEFORE integer quantization.
// No zero-only dead zone: suppress rounding chatter at any resting position.
class HeadTrackingFilter {
 public:
  static constexpr float QUIET_TAU_MS = 200.0f;
  static constexpr float MOVING_TAU_MS = 35.0f;
  static constexpr float HOLD_DEGREES = 0.90f;
  static constexpr uint32_t FINE_SETTLE_MS = 100;

  HeadTrackingFilter(int minimum, int maximum) : low(minimum), high(maximum) {}

  void reset(int center, uint32_t sampleMs) {
    output = center < low ? low : center > high ? high : center;
    filtered = float(output);
    previousMs = sampleMs;
    pending = output;
    pendingSince = sampleMs;
  }

  int update(float target, uint32_t sampleMs) {
    const uint32_t elapsed = sampleMs - previousMs; // millis() rollover safe
    if (!isfinite(target) || elapsed == 0) return output;
    previousMs = sampleMs;
    // The caller disarms after stale data. Do not integrate across an outage.
    if (elapsed >= 150) {
      filtered = float(output);
      pending = output;
      return output;
    }
    target = fmaxf(float(low), fminf(float(high), target));
    // Noise gets strong smoothing; deliberate large motion catches up faster.
    const float movement = fmaxf(0, fminf(1, (fabsf(target-filtered)-4.0f)/8.0f));
    const float tau = QUIET_TAU_MS + movement*(MOVING_TAU_MS-QUIET_TAU_MS);
    const float alpha = 1.0f-expf(-float(elapsed)/tau);
    filtered += alpha*(target-filtered);
    // 0.5 would just round. Extra hysteresis prevents repeated +/-1 changes.
    // Keep below 1.0 so a sustained one-degree move and endpoints are reachable.
    if (fabsf(filtered-float(output)) >= HOLD_DEGREES) {
      const int next = int(lroundf(filtered));
      if (abs(next-output) >= 2) {
        output = next; // larger movement does not wait for the fine-motion timer
        pending = output;
      } else {
        if (pending != next) {
          pending = next;
          pendingSince = sampleMs;
        }
        // A one-degree correction must stay outside the hold band, not just
        // briefly touch it. Slow deliberate movement still accumulates.
        if (sampleMs-pendingSince >= FINE_SETTLE_MS) output = next;
      }
    } else {
      pending = output;
    }
    return output;
  }

 private:
  const int low, high;
  float filtered = 90;
  int output = 90;
  int pending = 90;
  uint32_t pendingSince = 0;
  uint32_t previousMs = 0;
};
