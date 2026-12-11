#pragma once
#include <stdint.h>

// Feed |a| in g at 50 Hz. Threshold follows the last 1 s of signal.
struct AdaptiveDetector {
  static constexpr int N = 50;
  float buf[N] = {0};
  int idx = 0, filled = 0;
  float smooth = 1.0f, minSwing = 0.15f;   // g, peak to valley
  bool armed = false;
  uint32_t steps = 0, streak = 0, last = 0;

  void update(float mag, uint32_t now) {
    smooth += 0.3f * (mag - smooth);
    buf[idx] = smooth;
    idx = (idx + 1) % N;
    if (filled < N) filled++;

    float lo = smooth, hi = smooth;
    for (int i = 0; i < filled; i++) {
      if (buf[i] < lo) lo = buf[i];
      if (buf[i] > hi) hi = buf[i];
    }
    float swing = hi - lo, mid = (hi + lo) / 2;
    if (swing < minSwing) return;

    if (smooth < mid - 0.1f * swing) armed = true;
    if (armed && smooth > mid + 0.1f * swing && now - last >= 300) {
      if (now - last > 2000) streak = 0;
      last = now;
      armed = false;
      streak++;
      if (streak == 4) steps += 4;
      else if (streak > 4) steps++;
    }
  }
  void reset() { steps = streak = 0; }
};

// The earlier fixed-threshold method, kept for comparison.
struct FixedDetector {
  float baseline = 1.0f, smooth = 1.0f;
  bool armed = true;
  uint32_t steps = 0, streak = 0, last = 0;

  void update(float mag, uint32_t now) {
    smooth += 0.3f * (mag - smooth);
    baseline += 0.02f * (mag - baseline);
    float s = smooth - baseline;
    if (armed && s > 0.12f && now - last >= 300) {
      if (now - last > 2000) streak = 0;
      last = now;
      armed = false;
      streak++;
      if (streak == 4) steps += 4;
      else if (streak > 4) steps++;
    }
    if (s < 0.02f) armed = true;
  }
  void reset() { steps = streak = 0; }
};
