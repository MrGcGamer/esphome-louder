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

  // the 1 kHz sine has next to nothing in the kick-drum range; an 86 Hz one at full scale fills it
  assert(band_power(re, im, N, RATE, 40, 150) < 1e-3f);
  for (int i = 0; i < N; i++) {
    const float hann = 0.5f - 0.5f * std::cos(2 * M_PI * i / (N - 1));
    re[i] = 32767.0f * std::sin(2 * M_PI * 86.0 * i / RATE) * hann;
    im[i] = 0;
  }
  fft(re, im, N, cos_t, sin_t);
  const float bass = band_power(re, im, N, RATE, 40, 150);
  std::printf("86 Hz full-scale sine: bass power %.2f\n", bass);
  assert(bass > 1 && bass < 2);

  // steady music never beats; a jump does, once per cooldown; a jump in near-silence doesn't
  BeatDetector beats;
  uint32_t t = 0;
  for (int i = 0; i < 100; i++, t += 16)
    assert(!beats.update(0.01f, t, 1.6f));
  assert(beats.update(0.05f, t, 1.6f));
  assert(!beats.update(0.05f, t += 16, 1.6f));
  for (int i = 0; i < 100; i++, t += 16)
    beats.update(0.01f, t, 1.6f);
  assert(beats.update(0.05f, t, 1.6f));

  // techno: a kick every beat on top of a bassline that never stops, so the bass is never quiet between kicks
  for (int bpm : {125, 140, 175}) {
    BeatDetector techno;
    const float beat_ms = 60000.0f / bpm;
    int hits = 0, kicks = 0;
    for (uint32_t ms = 0; ms < 20000; ms += 16) {
      const float since = std::fmod(ms, beat_ms);
      if (since < 16 && ms > 0)
        kicks++;
      const float wobble = 1 + 0.1f * std::sin(ms * 0.05f);
      hits += techno.update((0.02f + 0.04f * std::exp(-since / 60)) * wobble, ms, 1.6f);
    }
    std::printf("%d BPM: %d of %d kicks\n", bpm, hits, kicks);
    assert(hits >= kicks - 1 && hits <= kicks + 1);
  }

  // a bassline swelling to five times as loud over two seconds is not a beat
  BeatDetector swell;
  for (uint32_t ms = 0; ms < 2000; ms += 16)
    assert(!swell.update(0.01f * std::pow(5.0f, ms / 2000.0f), ms, 1.6f));

  BeatDetector quiet;
  for (int i = 0; i < 100; i++, t += 16)
    quiet.update(1e-7f, t, 1.6f);
  assert(!quiet.update(5e-6f, t, 1.6f));
  std::puts("ok");
}
