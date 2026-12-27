#pragma once

// No ESPHome includes, so the analysis can be checked on a host compiler (see test_visu_math.cpp).

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <utility>

namespace esphome::led_visualizer::math {

/// In-place iterative radix-2 FFT. `cos_t`/`sin_t` hold cos/sin(2*pi*k/table_n) for k < table_n/2.
inline void fft(float *re, float *im, int n, const float *cos_t, const float *sin_t, int table_n) {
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
    const int half = len / 2, step = table_n / len;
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

/// FFT of `n` real samples in `re`, leaving bins 0 to n/2 - 1 in `re` and `im`. Takes half the work of fft(): the even
/// and odd samples go through one FFT of half the size as its real and imaginary parts, and are separated after it.
/// `im` needs room for n/2 values; the tables are those of an `n`-point fft().
inline void real_fft(float *re, float *im, int n, const float *cos_t, const float *sin_t) {
  const int half = n / 2;
  for (int i = 0; i < half; i++) {
    im[i] = re[2 * i + 1];
    re[i] = re[2 * i];
  }
  fft(re, im, half, cos_t, sin_t, n);
  re[0] += im[0];
  im[0] = 0;
  for (int k = 1; k <= half / 2; k++) {
    const int m = half - k;
    const float even_re = 0.5f * (re[k] + re[m]), even_im = 0.5f * (im[k] - im[m]);
    const float odd_re = 0.5f * (im[k] + im[m]), odd_im = 0.5f * (re[m] - re[k]);
    const float tr = odd_re * cos_t[k] + odd_im * sin_t[k], ti = odd_im * cos_t[k] - odd_re * sin_t[k];
    re[k] = even_re + tr;
    im[k] = even_im + ti;
    re[m] = even_re - tr;
    im[m] = ti - even_im;
  }
}

/// Peak level in dBFS of each of `n` log-spaced bands between `low_hz` and `high_hz`, from the FFT of a
/// Hann-windowed int16 signal; a full-scale sine reads about 0 dB.
inline void band_db(const float *re, const float *im, int fft_n, uint32_t sample_rate, float low_hz, float high_hz,
                    float *out, int n) {
  const float bin_hz = static_cast<float>(sample_rate) / fft_n;
  // a Hann window halves the amplitude, and a real sine splits it between two mirrored bins
  const float full_scale = 32768.0f * fft_n / 4.0f;
  float f0 = low_hz;
  for (int b = 0; b < n; b++) {
    const float f1 = low_hz * std::pow(high_hz / low_hz, static_cast<float>(b + 1) / n);
    // the lowest bands are narrower than a bin, so neighbours can end up sharing one
    const int k0 = std::max(1, static_cast<int>(f0 / bin_hz));
    const int k1 = std::min(fft_n / 2, std::max(k0 + 1, static_cast<int>(f1 / bin_hz)));
    float peak = 0;
    for (int k = k0; k < k1; k++)
      peak = std::max(peak, re[k] * re[k] + im[k] * im[k]);
    out[b] = 10.0f * std::log10(peak / (full_scale * full_scale) + 1e-12f);
    f0 = f1;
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
  float f0 = low_hz;
  for (int b = 0; b < n; b++) {
    const float f1 = low_hz * std::pow(high_hz / low_hz, static_cast<float>(b + 1) / n);
    out[b] = band_power(re, im, fft_n, sample_rate, f0, f1);
    f0 = f1;
  }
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

/// Smooths a 0..1 level: rises with a short time constant, falls at a fixed rate. As the level is already a dB
/// scale mapped onto 0..1, that is a constant number of dB per second, the way a meter's needle falls; a fall
/// in proportion to the value instead would drop the higher bar faster. Driven by elapsed time, not calls,
/// because the light effects skip frames.
class LevelMeter {
 public:
  // fast enough to follow a drum hit, slow enough not to jump with every sample of a 23 ms window
  static constexpr float ATTACK_MS = 10;
  // a gap longer than this (an effect switched back on) moves the meter as far as this, not a whole fall
  static constexpr float MAX_DT_MS = 100;

  /// `release_ms` is how long a full bar takes to empty.
  float update(float raw, uint32_t now_ms, float release_ms) {
    const float dt = this->primed_ ? std::min<float>(now_ms - this->last_ms_, MAX_DT_MS) : 0;
    this->primed_ = true;
    this->last_ms_ = now_ms;
    if (raw > this->value_) {
      this->value_ += std::min(1.0f, dt / ATTACK_MS) * (raw - this->value_);
    } else {
      this->value_ = std::max(raw, this->value_ - dt / release_ms);
    }
    return this->value_;
  }

 protected:
  bool primed_{false};
  float value_{0};
  uint32_t last_ms_{0};
};

/// Turns a colour taken from an image into one that looks good on LEDs: deeper, and as bright as it goes, because
/// covers are often dark or washed out. False, leaving it alone, for one too close to black, grey or white to have a
/// colour of its own.
inline bool make_vivid(uint8_t *rgb) {
  const int high = std::max({rgb[0], rgb[1], rgb[2]});
  const int low = std::min({rgb[0], rgb[1], rgb[2]});
  if (high < 24 || (high - low) * 4 < high)
    return false;
  // taking away half of what the channels share deepens the colour without changing its hue
  const int shared = low / 2;
  for (int i = 0; i < 3; i++)
    rgb[i] = (rgb[i] - shared) * 255 / (high - shared);
  return true;
}

/// Where in a ring of `ring` frames the analysis window of `window` frames ends: `delay` frames before what was
/// last played, kept within what the ring still holds and no further ahead than what was written. `captured` is
/// how many frames were written since playback started (saturating at the ring's size). False when there isn't
/// a full window behind that point yet.
///
/// The counters wrap after 2^32 frames (27 h at 44.1 kHz) and needn't wrap together, so only their difference
/// is used, never one counter on its own.
inline bool window_end(uint32_t written, uint32_t played, uint32_t captured, uint32_t delay, uint32_t ring,
                       uint32_t window, uint32_t *end) {
  // the output speaker can report more played than was written (silence it padded with), hence signed
  int64_t behind = static_cast<int64_t>(static_cast<int32_t>(written - played)) + delay;
  behind = std::clamp<int64_t>(behind, 0, ring - window);
  if (captured < behind + window)
    return false;
  *end = written - static_cast<uint32_t>(behind);
  return true;
}

struct Frame {
  int16_t left, right;
};

/// A frame of which only the first bytes have arrived yet.
struct PartialFrame {
  uint8_t bytes[sizeof(Frame)];
  uint8_t length{0};
};

/// Hands 16-bit audio to `sink(const Frame *, uint32_t count)` in runs of whole frames, a mono sample going to both
/// channels. `length` may end inside a frame; `partial` carries that part over to the next call.
template<class Sink>
void for_each_run(const uint8_t *data, size_t length, bool stereo, PartialFrame &partial, Sink &&sink) {
  const size_t frame_bytes = stereo ? sizeof(Frame) : sizeof(int16_t);
  while (length > 0) {
    // this runs on the audio task for all that is played, so whole stereo frames are not taken one by one
    if (stereo && partial.length == 0 && length >= sizeof(Frame) &&
        reinterpret_cast<uintptr_t>(data) % alignof(Frame) == 0) {
      const uint32_t frames = length / sizeof(Frame);
      sink(reinterpret_cast<const Frame *>(data), frames);
      data += frames * sizeof(Frame);
      length -= frames * sizeof(Frame);
      continue;
    }
    const size_t take = std::min(length, frame_bytes - partial.length);
    std::memcpy(partial.bytes + partial.length, data, take);
    partial.length += take;
    data += take;
    length -= take;
    if (partial.length < frame_bytes)
      break;
    partial.length = 0;
    Frame f;
    std::memcpy(&f, partial.bytes, frame_bytes);
    if (!stereo)
      f.right = f.left;
    sink(&f, 1);
  }
}

/// Copies `n` frames into a ring of `ring_frames`, starting at the write counter `at`.
inline void copy_to_ring(Frame *ring, uint32_t ring_frames, uint32_t at, const Frame *frames, uint32_t n) {
  while (n > 0) {
    const uint32_t offset = at % ring_frames;
    const uint32_t run = std::min(n, ring_frames - offset);
    std::memcpy(ring + offset, frames, run * sizeof(Frame));
    at += run;
    frames += run;
    n -= run;
  }
}

/// The loudness of the last BLOCK * COUNT frames, kept as one sum per BLOCK frames. That is small enough for internal
/// memory, while reading the audio back from external memory for every light update took over a tenth of a core.
template<uint32_t BLOCK, uint32_t COUNT> class LoudnessHistory {
 public:
  /// Takes the `n` frames from write counter `at` on. Counters have to follow on from each other, or start at a multiple
  /// of BLOCK.
  void add(uint32_t at, const Frame *frames, uint32_t n) {
    while (n > 0) {
      const uint32_t offset = at % BLOCK;
      if (offset == 0)
        this->sum_ = 0;
      const uint32_t run = std::min(n, BLOCK - offset);
      for (const Frame *last = frames + run; frames != last; frames++) {
        const int32_t both = frames->left + frames->right;
        this->sum_ += static_cast<int64_t>(both) * both;
      }
      at += run;
      n -= run;
      if (offset + run == BLOCK)
        this->blocks_[(at / BLOCK - 1) % COUNT] = this->sum_ >> SHIFT;
    }
  }

  /// Mean square of the mono mix (L+R)/2 over the last `blocks` blocks that were complete at write counter `end`.
  float mean_square(uint32_t end, uint32_t blocks) const {
    uint64_t sum = 0;
    for (uint32_t i = 1; i <= blocks; i++)
      sum += this->blocks_[(end / BLOCK - i) % COUNT];
    return static_cast<float>(sum) * ((1 << SHIFT) / (4.0f * BLOCK * blocks));
  }

 protected:
  // a full-scale block sums to BLOCK * 2^32; what this drops is far below what the meter shows
  static constexpr int SHIFT = 8;
  static_assert(BLOCK < (1 << SHIFT) && (BLOCK & (BLOCK - 1)) == 0 && (COUNT & (COUNT - 1)) == 0);

  uint64_t sum_{0};
  uint32_t blocks_[COUNT]{};
};

}  // namespace esphome::led_visualizer::math
