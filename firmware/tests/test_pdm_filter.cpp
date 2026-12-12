#include <cmath>
#include <cstdint>
#include <vector>

#include "check.hpp"
#include "pdm_filter.hpp"

TEST("pdm filter: without HPF or warmup it applies gain with clamping") {
  hg::PdmFilter f;
  f.reset(16000, 4, 0, 0);
  int16_t buf[] = {0, 100, -250, 10000, -10000};
  const size_t n = f.process(buf, 5);
  CHECK_EQ(n, 5u);
  CHECK_EQ(buf[0], 0);
  CHECK_EQ(buf[1], 400);
  CHECK_EQ(buf[2], -1000);
  CHECK_EQ(buf[3], 32767);
  CHECK_EQ(buf[4], -32768);
}

TEST("pdm filter: removes DC offset while preserving speech-band tone and gain") {
  hg::PdmFilter f;
  constexpr uint32_t kRate = 16000;
  f.reset(kRate, 6, 80, 80);

  // 200 ms of 500 Hz tone (amplitude 400) riding on a -1590 DC offset.
  std::vector<int16_t> buf(kRate / 5);
  for (size_t i = 0; i < buf.size(); ++i) {
    const double s = -1590.0 + 400.0 * std::sin(2.0 * 3.141592653589793 * 500.0 * i / kRate);
    buf[i] = static_cast<int16_t>(std::lround(s));
  }
  const size_t out = f.process(buf.data(), buf.size());
  // 80 ms = 1280 samples dropped from 3200 -> 1920 kept.
  CHECK_EQ(out, 1920u);

  double sum = 0.0;
  double sq = 0.0;
  for (size_t i = 0; i < out; ++i) {
    sum += buf[i];
    sq += double(buf[i]) * double(buf[i]);
  }
  const double mean = sum / out;
  const double rms = std::sqrt(sq / out);
  // DC offset is gone (mean near 0), and 400 * 6 / sqrt(2) ~= 1697 RMS survives.
  CHECK(std::fabs(mean) < 25.0);
  CHECK(rms > 1500.0 && rms < 1900.0);
}

TEST("pdm filter: warmup drops startup transient across chunk boundaries and compacts tail") {
  hg::PdmFilter f;
  f.reset(16000, 6, 80, 50);  // 50 ms = 800 samples warmup

  // First chunk: 320 samples (20 ms) with a huge startup pop -> all dropped.
  std::vector<int16_t> c1(320, -1590);
  c1[0] = -15884;
  c1[10] = 4000;
  CHECK_EQ(f.process(c1.data(), c1.size()), 0u);

  // Second chunk: 320 samples -> 640 total dropped, still all dropped.
  std::vector<int16_t> c2(320, -1590);
  CHECK_EQ(f.process(c2.data(), c2.size()), 0u);

  // Third chunk: 320 samples -> 160 dropped, 160 emitted; DC already settled near 0.
  std::vector<int16_t> c3(320, -1590);
  const size_t out = f.process(c3.data(), c3.size());
  CHECK_EQ(out, 160u);
  int max_abs = 0;
  for (size_t i = 0; i < out; ++i) {
    const int a = std::abs(int(c3[i]));
    if (a > max_abs) max_abs = a;
  }
  CHECK(max_abs < 50);
}

TEST("pdm filter: reset starts a fresh warmup and filter state for the next recording") {
  hg::PdmFilter f;
  f.reset(16000, 4, 80, 20);  // 320 samples
  std::vector<int16_t> c(320, -1500);
  CHECK_EQ(f.process(c.data(), c.size()), 0u);
  CHECK_EQ(f.process(c.data(), c.size()), 320u);

  // Second recording: warmup applies again.
  f.reset(16000, 4, 80, 20);
  c.assign(320, -1500);
  c[0] = -15000;
  CHECK_EQ(f.process(c.data(), c.size()), 0u);
}
