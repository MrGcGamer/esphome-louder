// c++ -std=c++17 -o /tmp/test_visu_math test_visu_math.cpp && /tmp/test_visu_math
#include "visu_math.h"

#include <cassert>
#include <cstdio>

using namespace esphome::led_visualizer::math;

int main() {
  constexpr int N = 1024, BANDS = 37, RATE = 48000;
  float cos_t[N / 2], sin_t[N / 2], re[N], im[N], db[BANDS];
  for (int k = 0; k < N / 2; k++) {
    cos_t[k] = std::cos(2 * M_PI * k / N);
    sin_t[k] = std::sin(2 * M_PI * k / N);
  }

  // full-scale 1 kHz sine through a Hann window
  for (int i = 0; i < N; i++) {
    const float hann = 0.5f - 0.5f * std::cos(2 * M_PI * i / (N - 1));
    re[i] = 32767.0f * std::sin(2 * M_PI * 1000.0 * i / RATE) * hann;
    im[i] = 0;
  }
  fft(re, im, N, cos_t, sin_t);
  band_db(re, im, N, RATE, 50, 16000, db, BANDS);

  const int peak = std::max_element(db, db + BANDS) - db;
  const float f0 = 50 * std::pow(320.0f, float(peak) / BANDS), f1 = 50 * std::pow(320.0f, float(peak + 1) / BANDS);
  std::printf("peak band %d (%.0f-%.0f Hz) at %.1f dB, band 0 at %.1f dB\n", peak, f0, f1, db[peak], db[0]);
  assert(f0 <= 1050 && f1 >= 950);
  assert(db[peak] > -3 && db[peak] < 1);
  assert(db[0] < -40);
  assert(to_unit(-30, 60) == 0.5f && to_unit(-90, 60) == 0 && to_unit(5, 60) == 1);
  std::puts("ok");
}
