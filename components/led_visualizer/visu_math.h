#pragma once

// No ESPHome includes, so the analysis can be checked on a host compiler (see test_visu_math.cpp).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace esphome::led_visualizer::math {

/// In-place iterative radix-2 FFT. `cos_t`/`sin_t` hold cos/sin(2*pi*k/n) for k < n/2.
inline void fft(float *re, float *im, int n, const float *cos_t, const float *sin_t) {
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1)
      j ^= bit;
    j ^= bit;
    if (i < j) {
      std::swap(re[i], re[j]);
      std::swap(im[i], im[j]);
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    const int half = len / 2, step = n / len;
    for (int i = 0; i < n; i += len) {
      for (int k = 0; k < half; k++) {
        const float wr = cos_t[k * step], wi = -sin_t[k * step];
        const int a = i + k, b = a + half;
        const float tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
        re[b] = re[a] - tr;
        im[b] = im[a] - ti;
        re[a] += tr;
        im[a] += ti;
      }
    }
  }
}

/// Peak level in dBFS of each of `n` log-spaced bands between `low_hz` and `high_hz`, from the FFT of a
/// Hann-windowed int16 signal; a full-scale sine reads about 0 dB.
inline void band_db(const float *re, const float *im, int fft_n, uint32_t sample_rate, float low_hz, float high_hz,
                    float *out, int n) {
  const float bin_hz = static_cast<float>(sample_rate) / fft_n;
  // a Hann window halves the amplitude, and a real sine splits it between two mirrored bins
  const float full_scale = 32768.0f * fft_n / 4.0f;
  for (int b = 0; b < n; b++) {
    const float f0 = low_hz * std::pow(high_hz / low_hz, static_cast<float>(b) / n);
    const float f1 = low_hz * std::pow(high_hz / low_hz, static_cast<float>(b + 1) / n);
    // the lowest bands are narrower than a bin, so neighbours can end up sharing one
    const int k0 = std::max(1, static_cast<int>(f0 / bin_hz));
    const int k1 = std::min(fft_n / 2, std::max(k0 + 1, static_cast<int>(f1 / bin_hz)));
    float peak = 0;
    for (int k = k0; k < k1; k++)
      peak = std::max(peak, re[k] * re[k] + im[k] * im[k]);
    out[b] = 10.0f * std::log10(peak / (full_scale * full_scale) + 1e-12f);
  }
}

/// Maps `db` in [-range_db, 0] onto [0, 1].
inline float to_unit(float db, float range_db) { return std::clamp((db + range_db) / range_db, 0.0f, 1.0f); }

/// Total power between `low_hz` and `high_hz`, from the same FFT as band_db(), relative to a full-scale sine
/// (which reads about 1.5 here, as the Hann window spreads it over three bins).
inline float band_power(const float *re, const float *im, int fft_n, uint32_t sample_rate, float low_hz,
                        float high_hz) {
  const float bin_hz = static_cast<float>(sample_rate) / fft_n;
  const float full_scale = 32768.0f * fft_n / 4.0f;
  const int k0 = std::max(1, static_cast<int>(low_hz / bin_hz));
  const int k1 = std::min(fft_n / 2, static_cast<int>(high_hz / bin_hz) + 1);
  float sum = 0;
  for (int k = k0; k < k1; k++)
    sum += re[k] * re[k] + im[k] * im[k];
  return sum / (full_scale * full_scale);
}

/// Fills `n` log-spaced bands between `low_hz` and `high_hz` with their band_power().
inline void band_powers(const float *re, const float *im, int fft_n, uint32_t sample_rate, float low_hz,
                        float high_hz, float *out, int n) {
  for (int b = 0; b < n; b++)
    out[b] = band_power(re, im, fft_n, sample_rate, low_hz * std::pow(high_hz / low_hz, static_cast<float>(b) / n),
                        low_hz * std::pow(high_hz / low_hz, static_cast<float>(b + 1) / n));
}

/// Flags a beat when the energy of N bands jumps to `threshold` times where it just was, on geometric average
/// across them. A drum hits within a few milliseconds, while a bassline or a fade-in swells over many, so this
/// picks the hits out even of techno, whose bass never really drops between kicks. Across many bands, one
/// band alone can't trigger it: a kick lifts the lows, a snare the mids, a hi-hat the highs.
///
/// One band is not enough on real music: two notes sharing an FFT bin beat against each other, so a narrow
/// band flickers from frame to frame and every flicker reads as a jump.
template<int N> class BeatDetector {
 public:
  // How fast each reference follows its band: up slowly next to a drum's attack, quick next to a swell; down
  // fast, so it rests in the gap before the next hit, but not instantly, or it would sink into every flicker.
  static constexpr float RISE_MS = 80;
  static constexpr float FALL_MS = 40;
  // 50 dB below full scale in all bands together, so a quiet passage or a fade-out never triggers
  static constexpr float FLOOR = 1e-5f;
  // a band this quiet counts as silent, so noise flickering in an empty band isn't a rise
  static constexpr float BAND_FLOOR = 1e-6f;
  // 10 dB: caps what one band can add, so a single loud band can't stand in for a hit across several
  static constexpr float MAX_RISE = 10;

  /// `cooldown_ms` is the least time between beats. Under about 100 ms, one drum hit, which lasts several
  /// calls, can count twice.
  bool update(const float *in, uint32_t now_ms, float threshold, uint32_t cooldown_ms = 200) {
    // averaged with the previous call, which halves the flicker
    float energy[N];
    for (int b = 0; b < N; b++)
      energy[b] = this->primed_ ? 0.5f * (in[b] + this->previous_[b]) : in[b];
    std::copy(in, in + N, this->previous_);
    if (!this->primed_) {
      this->primed_ = true;
      std::copy(energy, energy + N, this->reference_);
      this->last_ms_ = now_ms;
      return false;
    }
    float total = 0, log_rise = 0;
    for (int b = 0; b < N; b++) {
      total += energy[b];
      // only rises count; a band fading out says nothing against a hit in another
      const float rise = std::max(energy[b], BAND_FLOOR) / std::max(this->reference_[b], BAND_FLOOR);
      log_rise += std::log(std::clamp(rise, 1.0f, MAX_RISE));
    }
    const bool beat = total > FLOOR && std::exp(log_rise / N) > threshold && now_ms - this->last_beat_ms_ >= cooldown_ms;
    if (beat)
      this->last_beat_ms_ = now_ms;
    const float dt = now_ms - this->last_ms_;
    for (int b = 0; b < N; b++) {
      float &ref = this->reference_[b];
      ref += std::min(1.0f, dt / (energy[b] < ref ? FALL_MS : RISE_MS)) * (energy[b] - ref);
    }
    this->last_ms_ = now_ms;
    return beat;
  }

 protected:
  bool primed_{false};
  float reference_[N]{};
  float previous_[N]{};
  uint32_t last_ms_{0};
  uint32_t last_beat_ms_{0};
};

}  // namespace esphome::led_visualizer::math
