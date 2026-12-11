// c++ -std=c++17 -o /tmp/test_visu_math test_visu_math.cpp && /tmp/test_visu_math
#include "visu_math.h"

#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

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
  // one band: the timing every band shares (cooldown, floor, how the reference follows)
  const auto one_band = [](BeatDetector<1> &d, float energy, uint32_t ms, float threshold) {
    return d.update(&energy, ms, threshold);
  };
  BeatDetector<1> beats;
  uint32_t t = 0;
  for (int i = 0; i < 100; i++, t += 16)
    assert(!one_band(beats, 0.01f, t, 1.6f));
  assert(one_band(beats, 0.05f, t, 1.6f));
  assert(!one_band(beats, 0.05f, t += 16, 1.6f));
  for (int i = 0; i < 100; i++, t += 16)
    one_band(beats, 0.01f, t, 1.6f);
  assert(one_band(beats, 0.05f, t, 1.6f));

  // techno: a kick every beat on top of a bassline that never stops, so the bass is never quiet between kicks
  for (int bpm : {125, 140, 175}) {
    BeatDetector<1> techno;
    const float beat_ms = 60000.0f / bpm;
    int hits = 0, kicks = 0;
    for (uint32_t ms = 0; ms < 20000; ms += 16) {
      const float since = std::fmod(ms, beat_ms);
      if (since < 16 && ms > 0)
        kicks++;
      const float wobble = 1 + 0.1f * std::sin(ms * 0.05f);
      hits += one_band(techno, (0.02f + 0.04f * std::exp(-since / 60)) * wobble, ms, 1.6f);
    }
    std::printf("%d BPM: %d of %d kicks\n", bpm, hits, kicks);
    assert(hits >= kicks - 1 && hits <= kicks + 1);
  }

  // a bassline swelling to five times as loud over two seconds is not a beat
  BeatDetector<1> swell;
  for (uint32_t ms = 0; ms < 2000; ms += 16)
    assert(!one_band(swell, 0.01f * std::pow(5.0f, ms / 2000.0f), ms, 1.6f));

  BeatDetector<1> quiet;
  for (int i = 0; i < 100; i++, t += 16)
    one_band(quiet, 1e-7f, t, 1.6f);
  assert(!one_band(quiet, 5e-6f, t, 1.6f));
  // across 16 bands: a snare lifting half of them is a beat, the same jump in one band alone is not
  BeatDetector<16> wide, narrow;
  float bands[16];
  std::fill(bands, bands + 16, 1e-3f);
  for (int i = 0; i < 100; i++, t += 16) {
    wide.update(bands, t, 1.4f);
    narrow.update(bands, t, 1.4f);
  }
  float snare[16], one[16];
  std::copy(bands, bands + 16, snare);
  std::copy(bands, bands + 16, one);
  std::fill(snare + 4, snare + 12, 5e-3f);
  one[8] = 1e-1f;
  assert(wide.update(snare, t, 1.4f));
  assert(!narrow.update(one, t, 1.4f));

  // The whole chain, on synthesised 140 BPM techno: kick on the beat, hi-hat off it, a sawtooth bassline and a
  // pad that never stop. Then steady noise (rain, a crowd), which has no hits at all.
  constexpr int AUDIO_RATE = 44100, HOP = AUDIO_RATE * 16 / 1000, SECONDS = 20;
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> white(-1, 1);
  std::vector<float> techno_pcm(AUDIO_RATE * SECONDS), noise_pcm(AUDIO_RATE * SECONDS);
  float phase = 0, previous = 0, lowpass = 0;
  for (size_t i = 0; i < techno_pcm.size(); i++) {
    const float s = float(i) / AUDIO_RATE, beat_s = 60.0f / 140;
    const float since_kick = std::fmod(s, beat_s), since_hat = std::fmod(s + beat_s / 2, beat_s);
    phase += 2 * M_PI * (50 + 100 * std::exp(-since_kick / 0.01f)) / AUDIO_RATE;
    const float n = white(rng), highpass = n - previous;
    previous = n;
    techno_pcm[i] = 0.6f * std::sin(phase) * std::exp(-since_kick / 0.12f) +
                    0.15f * highpass * std::exp(-since_hat / 0.04f) +
                    0.25f * (2 * std::fmod(55 * s, 1.0f) - 1) * (1 - 0.3f * std::exp(-since_kick / 0.1f)) +
                    0.05f * (std::sin(2 * M_PI * 220 * s) + std::sin(2 * M_PI * 277 * s) + std::sin(2 * M_PI * 330 * s));
    lowpass += 0.05f * (white(rng) - lowpass);
    noise_pcm[i] = 0.3f * white(rng) + 2 * lowpass;
  }
  const float hits = SECONDS * 140 / 60.0f * 2;
  for (auto *pcm : {&techno_pcm, &noise_pcm}) {
    const float peak = std::abs(*std::max_element(pcm->begin(), pcm->end(), [](float a, float b) {
      return std::abs(a) < std::abs(b);
    }));
    BeatDetector<8> detector;
    int count = 0;
    for (size_t end = N; end <= pcm->size(); end += HOP) {
      for (int i = 0; i < N; i++) {
        re[i] = (*pcm)[end - N + i] / peak * 0.7f * 32767 * (0.5f - 0.5f * std::cos(2 * M_PI * i / (N - 1)));
        im[i] = 0;
      }
      fft(re, im, N, cos_t, sin_t);
      float powers[8];
      band_powers(re, im, N, AUDIO_RATE, 50, 16000, powers, 8);
      count += detector.update(powers, end * 1000 / AUDIO_RATE, 1.6f);
    }
    if (pcm == &techno_pcm) {
      std::printf("techno: %d beats for %.0f kicks and hi-hats\n", count, hits);
      assert(count >= 0.85f * hits && count <= hits + 2);
    } else {
      // noise flickers enough for the odd false beat at this threshold, but no more than one every few seconds
      std::printf("steady noise: %d beats\n", count);
      assert(count <= 6);
    }
  }

  std::puts("ok");
}
