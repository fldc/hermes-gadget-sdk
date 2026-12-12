// Signal conditioning for PDM microphones whose hardware decimator has no high-pass filter.
//
// An ESP32-S3 PDM-to-PCM channel can deliver a large DC offset (about -1590 on the T-Watch-S3's
// SPM1423) and a brief startup transient while the microphone's clock wakes up. Removing DC before
// digital gain keeps the offset from eating headroom or tripping voice-activity detectors, and
// dropping the initial settling samples keeps the startup spike out of the recording.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace hg {

class PdmFilter {
 public:
  void reset(uint32_t sample_rate, int gain, int hpf_hz = 0, int warmup_ms = 0) {
    gain_ = gain > 0 ? gain : 1;
    hpf_enabled_ = hpf_hz > 0 && sample_rate > 0;
    if (hpf_enabled_) {
      constexpr float kTwoPi = 6.2831853071795864769f;
      r_ = std::exp(-kTwoPi * static_cast<float>(hpf_hz) / static_cast<float>(sample_rate));
    } else {
      r_ = 0.0f;
    }
    seeded_ = false;
    prev_x_ = 0.0f;
    prev_y_ = 0.0f;
    if (warmup_ms > 0 && sample_rate > 0) {
      warmup_left_ = static_cast<size_t>((static_cast<uint64_t>(sample_rate) * warmup_ms) / 1000);
    } else {
      warmup_left_ = 0;
    }
  }

  // Conditions `count` samples in place and returns how many samples remain after warmup discard.
  // Output samples are compacted to samples[0..returned-1].
  size_t process(int16_t* samples, size_t count) {
    if (!samples || count == 0) return 0;
    size_t out = 0;
    for (size_t i = 0; i < count; ++i) {
      float y = static_cast<float>(samples[i]);
      if (hpf_enabled_) {
        const float x = y;
        if (!seeded_) {
          prev_x_ = x;
          prev_y_ = 0.0f;
          seeded_ = true;
          y = 0.0f;
        } else {
          y = x - prev_x_ + r_ * prev_y_;
          prev_x_ = x;
          prev_y_ = y;
        }
      }
      if (warmup_left_ > 0) {
        --warmup_left_;
        continue;
      }
      const int32_t scaled = static_cast<int32_t>(std::lround(y * static_cast<float>(gain_)));
      samples[out++] = static_cast<int16_t>(std::max<int32_t>(-32768, std::min<int32_t>(32767, scaled)));
    }
    return out;
  }

 private:
  int gain_ = 1;
  bool hpf_enabled_ = false;
  float r_ = 0.0f;
  bool seeded_ = false;
  float prev_x_ = 0.0f;
  float prev_y_ = 0.0f;
  size_t warmup_left_ = 0;
};

}  // namespace hg
