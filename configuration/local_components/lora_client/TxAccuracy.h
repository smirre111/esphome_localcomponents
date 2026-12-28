#pragma once

#include <stdint.h>

// How far a transmit was from its planned instant, split into the part software
// can fix (the TX write was late) and the part it cannot (the radio's own start).
// The start on air is recovered from TxDone by subtracting the frame's air time.
// Dependency-free; the hub holds an identical copy.
namespace txaccuracy {

// A TxDone further than this from "write + air time" belongs to something else.
static constexpr int64_t kPlausibleUs = 20000;

struct Sample {
  int32_t late_us;    // TX write after the planned instant
  int32_t radio_us;   // TX write to first symbol on air
};

// False, and nothing written, for an unusable TxDone.
inline bool measure(int64_t target_us, int64_t fired_us, int64_t txdone_us, uint32_t airtime_us, Sample &out)
{
  if (txdone_us <= fired_us)
    return false;
  const int64_t radio_us = txdone_us - fired_us - (int64_t) airtime_us;
  if (radio_us > kPlausibleUs || radio_us < -kPlausibleUs)
    return false;
  out.late_us  = (int32_t) (fired_us - target_us);
  out.radio_us = (int32_t) radio_us;
  return true;
}

struct Stat {
  uint32_t n{0};
  int32_t  min_us{0};
  int32_t  max_us{0};
  int64_t  sum_us{0};

  void add(int32_t v)
  {
    if (n == 0 || v < min_us)
      min_us = v;
    if (n == 0 || v > max_us)
      max_us = v;
    sum_us += v;
    n++;
  }
  int32_t mean_us() const { return n == 0 ? 0 : (int32_t) (sum_us / (int64_t) n); }
};

}  // namespace txaccuracy
