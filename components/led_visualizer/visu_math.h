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

/// Flags a beat when the energy jumps above `threshold` times its recent average, the way a kick drum stands
/// out from the rest of a bar.
class BeatDetector {
 public:
  // spans a few beats, yet follows a song getting louder or quieter
  static constexpr float AVERAGE_MS = 1000;
  // 240 BPM; also stops one drum hit, which lasts several calls, counting twice
  static constexpr uint32_t COOLDOWN_MS = 250;
  // 50 dB below full scale, so a quiet passage or a fade-out never triggers
  static constexpr float FLOOR = 1e-5f;

  bool update(float energy, uint32_t now_ms, float threshold) {
    if (!this->primed_) {
      this->primed_ = true;
      this->average_ = energy;
      this->last_ms_ = now_ms;
      return false;
    }
    const bool beat = energy > FLOOR && energy > threshold * this->average_ &&
                      now_ms - this->last_beat_ms_ >= COOLDOWN_MS;
    if (beat)
      this->last_beat_ms_ = now_ms;
    this->average_ += std::min(1.0f, (now_ms - this->last_ms_) / AVERAGE_MS) * (energy - this->average_);
    this->last_ms_ = now_ms;
    return beat;
  }

 protected:
  bool primed_{false};
  float average_{0};
  uint32_t last_ms_{0};
  uint32_t last_beat_ms_{0};
};

}  // namespace esphome::led_visualizer::math
