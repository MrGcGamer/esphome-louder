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

  // every bin of noise must match the full-size complex FFT
  {
    std::mt19937 noise(2);
    std::uniform_real_distribution<float> sample(-32768, 32767);
    float full_re[N], full_im[N]{};
    for (int i = 0; i < N; i++)
      re[i] = full_re[i] = sample(noise);
    fft(full_re, full_im, N, cos_t, sin_t, N);
    real_fft(re, im, N, cos_t, sin_t);
    for (int k = 0; k < N / 2; k++)
      assert(std::hypot(re[k] - full_re[k], im[k] - full_im[k]) < 3);  // the bins are around 600,000
  }

  // full-scale 1 kHz sine through a Hann window
  for (int i = 0; i < N; i++) {
    const float hann = 0.5f - 0.5f * std::cos(2 * M_PI * i / (N - 1));
    re[i] = 32767.0f * std::sin(2 * M_PI * 1000.0 * i / RATE) * hann;
    im[i] = 0;
  }
  real_fft(re, im, N, cos_t, sin_t);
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
  real_fft(re, im, N, cos_t, sin_t);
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

  // LevelMeter: the fall is linear in time whatever the call spacing, a rise is near-instant, gaps are clamped
  {
    LevelMeter at16, at32;
    at16.update(1, 0, 800);
    at32.update(1, 0, 800);
    at16.update(1, 50, 800);  // settle at the top
    at32.update(1, 50, 800);
    float v16 = 0, v32 = 0;
    // 384 ms: 24 calls 16 ms apart, or 12 calls 32 ms apart
    for (uint32_t ms = 50 + 16; ms <= 50 + 384; ms += 16)
      v16 = at16.update(0, ms, 800);
    for (uint32_t ms = 50 + 32; ms <= 50 + 384; ms += 32)
      v32 = at32.update(0, ms, 800);
    std::printf("level meter after 384 ms of silence: %.3f (16 ms calls), %.3f (32 ms calls)\n", v16, v32);
    assert(std::abs(v16 - (1 - 384.0f / 800)) < 1e-3f && std::abs(v32 - v16) < 1e-3f);
    // linear: the rest empties it in the remaining 416 ms
    for (uint32_t ms = 50 + 400; ms <= 50 + 800; ms += 16)
      v16 = at16.update(0, ms, 800);
    assert(v16 < 1e-4f);

    LevelMeter rise;
    rise.update(0, 0, 800);
    float v = 0;
    for (uint32_t ms = 16; ms <= 48; ms += 16)
      v = rise.update(1, ms, 800);
    assert(v > 0.99f);

    LevelMeter gap;
    gap.update(1, 0, 800);
    gap.update(1, 50, 800);
    // a 5 s gap counts as MAX_DT_MS: down by 100/800, not empty
    assert(std::abs(gap.update(0, 5050, 800) - (1 - LevelMeter::MAX_DT_MS / 800)) < 1e-4f);
  }

  // window_end: trails what was played, stays within the ring, and works across the counters' wrap
  {
    constexpr uint32_t RING = 1 << 15, WIN = 1024;
    uint32_t end = 0;
    // normal: written 5000, played 3000 → ends at 3000
    assert(window_end(5000, 3000, 5000, 0, RING, WIN, &end) && end == 3000);
    // delay pushes it further back
    assert(window_end(5000, 3000, 5000, 500, RING, WIN, &end) && end == 2500);
    // not a full window behind it yet
    assert(!window_end(1500, 800, 1500, 0, RING, WIN, &end));
    // played ahead of written (padding): clamped to the write head
    assert(window_end(5000, 6000, 5000, 0, RING, WIN, &end) && end == 5000);
    // further behind than the ring holds: clamped to the oldest full window
    assert(window_end(100000, 10, RING, 0, RING, WIN, &end) && end == 100000 - (RING - WIN));
    // written has wrapped, played not yet: same answer as 2000 frames apart anywhere else
    assert(window_end(500, 0xFFFFFFFFu - 1499, RING, 0, RING, WIN, &end) && end == 0xFFFFFFFFu - 1499);
    // both wrapped
    assert(window_end(9000, 7000, RING, 0, RING, WIN, &end) && end == 7000);
    // the end can lie across the wrap and still index the ring consistently, as RING divides 2^32
    assert(window_end(100, 0xFFFFFF00u, RING, 0, RING, WIN, &end) && end == 0xFFFFFF00u);
    assert((end - WIN) % RING == (0xFFFFFF00u - WIN) % RING);
  }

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
      real_fft(re, im, N, cos_t, sin_t);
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

  {
    uint8_t brown[3] = {60, 40, 20}, red[3] = {255, 0, 0};
    assert(make_vivid(brown) && brown[0] == 255 && brown[1] == 153 && brown[2] == 51);
    assert(make_vivid(red) && red[0] == 255 && red[1] == 0 && red[2] == 0);
    uint8_t colourless[4][3] = {{0, 0, 0}, {20, 5, 5}, {130, 125, 120}, {255, 255, 255}};
    for (auto &rgb : colourless)
      assert(!make_vivid(rgb));
  }

  // audio cut at any byte must fill the ring as if it came whole, across the ring's end and the counter's wrap, and give
  // the same loudness as the frames themselves
  for (const auto &[stereo, shift] : {std::pair{true, 0}, {true, 1}, {false, 0}, {false, 1}}) {
    constexpr uint32_t RING = 2048, BLOCK = 128;
    const size_t frame_bytes = stereo ? 4 : 2;
    std::vector<uint8_t> bytes(shift + frame_bytes * 20000);
    for (auto &byte : bytes)
      byte = rng();
    // at an odd address, samples can't be read in place
    const uint8_t *audio = bytes.data() + shift;
    const size_t size = bytes.size() - shift;
    std::vector<Frame> ring(RING);
    LoudnessHistory<BLOCK, RING / BLOCK> loudness;
    PartialFrame partial;
    const uint32_t start = -10u * BLOCK;
    uint32_t w = start;
    for (size_t at = 0; at < size;) {
      const size_t length = std::min<size_t>(rng() % 9000, size - at);
      for_each_run(audio + at, length, stereo, partial, [&](const Frame *frames, uint32_t n) {
        loudness.add(w, frames, n);
        copy_to_ring(ring.data(), RING, w, frames, n);
        w += n;
      });
      at += length;
      assert(w - start == at / frame_bytes && partial.length == at % frame_bytes);
      for (uint32_t i = w - std::min<uint32_t>(w - start, RING); i != w; i++) {
        int16_t expected[2];
        std::memcpy(expected, audio + (i - start) * frame_bytes, frame_bytes);
        assert(ring[i % RING].left == expected[0] && ring[i % RING].right == expected[stereo ? 1 : 0]);
      }
      if (w - start < N + BLOCK)
        continue;
      const uint32_t end = w - w % BLOCK;
      double sum = 0;
      for (uint32_t i = end - N; i != end; i++) {
        const double mono = (ring[i % RING].left + ring[i % RING].right) * 0.5;
        sum += mono * mono;
      }
      assert(std::abs(loudness.mean_square(w, N / BLOCK) / (sum / N) - 1) < 1e-5);
    }
  }

  // from the quietest the meter can show (-60 dB) to full scale, and at the extremes
  for (const int amplitude : {33, 1000, 32767}) {
    std::vector<Frame> sine(N);
    for (int i = 0; i < N; i++)
      sine[i].left = sine[i].right = std::lround(amplitude * std::sin(2 * M_PI * i / 64));
    LoudnessHistory<128, 16> loudness;
    loudness.add(0, sine.data(), N);
    const float error_db = 10 * std::log10(loudness.mean_square(N, 8) / (amplitude * amplitude / 2.0f));
    assert(std::abs(error_db) < 0.1f);
  }
  LoudnessHistory<128, 16> loudness;
  const std::vector<Frame> loudest(N, Frame{-32768, -32768}), silent(N, Frame{0, 0});
  loudness.add(0, loudest.data(), N);
  assert(loudness.mean_square(N, 8) == 32768.0f * 32768.0f);
  loudness.add(N, silent.data(), N);
  assert(loudness.mean_square(2 * N, 8) == 0);

  std::puts("ok");
}
