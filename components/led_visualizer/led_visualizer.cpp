#include "led_visualizer.h"

#ifdef USE_ESP32

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cstring>

namespace esphome::led_visualizer {

static const char *const TAG = "led_visualizer";

// played_ advances in DMA-sized steps of 10-15 ms, so this long without one means nothing is reaching the DAC
static constexpr uint32_t STALL_MS = 100;

template<class T> static T *alloc(size_t n) { return RAMAllocator<T>().allocate(n); }

void LedVisualizer::setup() {
  this->ring_ = alloc<Frame>(RING_FRAMES);
  this->window_frames_ = alloc<Frame>(FFT_SIZE);
  this->re_ = alloc<float>(FFT_SIZE);
  this->im_ = alloc<float>(FFT_SIZE);
  this->hann_ = alloc<float>(FFT_SIZE);
  this->cos_t_ = alloc<float>(FFT_SIZE / 2);
  this->sin_t_ = alloc<float>(FFT_SIZE / 2);
  if (!this->ring_ || !this->window_frames_ || !this->re_ || !this->im_ || !this->hann_ || !this->cos_t_ ||
      !this->sin_t_) {
    ESP_LOGE(TAG, "Not enough memory for the analysis buffers");
    this->mark_failed();
    return;
  }
  for (int i = 0; i < FFT_SIZE; i++)
    this->hann_[i] = 0.5f - 0.5f * cosf(2 * M_PI * i / (FFT_SIZE - 1));
  for (int k = 0; k < FFT_SIZE / 2; k++) {
    this->cos_t_[k] = cosf(2 * M_PI * k / FFT_SIZE);
    this->sin_t_[k] = sinf(2 * M_PI * k / FFT_SIZE);
  }

  // upstream (the mixer, and through it Sendspin) times playback from this callback, so it must pass through
  this->output_speaker_->add_audio_output_callback([this](uint32_t frames, int64_t write_timestamp) {
    this->played_.fetch_add(frames, std::memory_order_relaxed);
    this->audio_output_callback_(frames, write_timestamp);
  });

#ifdef USE_SENDSPIN_COLOR
  if (this->sendspin_hub_ != nullptr) {
    // also called with an empty palette when there is no cover
    this->sendspin_hub_->add_color_callback([this](const sendspin::ServerColorStateObject &palette) {
      auto main = palette.primary, accent = palette.accent;
      if (main && !math::make_vivid(main->data()))
        main.reset();
      if (accent && !math::make_vivid(accent->data()))
        accent.reset();
      this->has_cover_colors_ = main || accent;
      if (!this->has_cover_colors_)
        return;
      const auto &m = main ? *main : *accent;
      const auto &a = accent ? *accent : *main;
      this->cover_main_ = Color(m[0], m[1], m[2]);
      this->cover_accent_ = Color(a[0], a[1], a[2]);
    });
  }
#endif
}

void LedVisualizer::loop() {
  // is_running()/is_stopped() are not virtual, so the output speaker's state has to be mirrored into ours
  if (this->output_speaker_->is_running()) {
    this->state_ = speaker::STATE_RUNNING;
  } else if (this->output_speaker_->is_stopped()) {
    this->state_ = speaker::STATE_STOPPED;
  }
}

void LedVisualizer::dump_config() {
  ESP_LOGCONFIG(TAG,
                "LED Visualizer:\n"
                "  Delay: %" PRIu32 " ms",
                this->delay_ms_);
}

void LedVisualizer::start() {
  this->written_.store(0, std::memory_order_relaxed);
  this->played_.store(0, std::memory_order_relaxed);
  this->captured_.store(0, std::memory_order_relaxed);
  this->carry_len_ = 0;
  this->beat_ = {};
  // set_audio_stream_info() is not virtual either, so the format the mixer gave us is handed on here
  this->output_speaker_->set_audio_stream_info(this->audio_stream_info_);
  this->output_speaker_->start();
  this->state_ = speaker::STATE_STARTING;
}

void LedVisualizer::stop() {
  this->output_speaker_->stop();
  this->state_ = speaker::STATE_STOPPING;
}

void LedVisualizer::finish() {
  this->output_speaker_->finish();
  this->state_ = speaker::STATE_STOPPING;
}

size_t LedVisualizer::play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) {
  // The mixer sets the format once and then relies on the output starting itself on the first write, so the
  // format has to reach it here too, or it starts with the 16 kHz mono default and plays at a third of the speed.
  if (!this->output_speaker_->is_running())
    this->output_speaker_->set_audio_stream_info(this->audio_stream_info_);
  const size_t written = this->output_speaker_->play(data, length, ticks_to_wait);
  if (this->ring_ != nullptr)
    this->capture_(data, written);
  return written;
}

void LedVisualizer::capture_(const uint8_t *data, size_t length) {
  const auto &info = this->audio_stream_info_;
  if (info.get_bits_per_sample() != 16)
    return;
  const size_t frame_bytes = info.frames_to_bytes(1);
  const bool stereo = info.get_channels() > 1;
  uint32_t w = this->written_.load(std::memory_order_relaxed);
  const uint32_t first = w;
  // the output speaker may accept a partial frame, so the remainder is carried into the next call
  while (length > 0) {
    const size_t take = std::min(length, frame_bytes - this->carry_len_);
    std::memcpy(this->carry_ + this->carry_len_, data, take);
    this->carry_len_ += take;
    data += take;
    length -= take;
    if (this->carry_len_ < frame_bytes)
      break;
    this->carry_len_ = 0;
    Frame f;
    std::memcpy(&f.left, this->carry_, 2);
    if (stereo) {
      std::memcpy(&f.right, this->carry_ + 2, 2);
    } else {
      f.right = f.left;
    }
    this->ring_[w % RING_FRAMES] = f;
    w++;
  }
  // before written_, whose release then covers it
  const uint32_t captured = this->captured_.load(std::memory_order_relaxed);
  if (captured < RING_FRAMES)
    this->captured_.store(std::min<uint32_t>(captured + (w - first), RING_FRAMES), std::memory_order_relaxed);
  this->written_.store(w, std::memory_order_release);
}

bool LedVisualizer::window_() {
  if (this->ring_ == nullptr || !this->is_running())
    return false;
#ifdef USE_SWITCH
  // With the DAC off nothing is heard, though the buffers behind it can take seconds to run empty.
  if (this->dac_switch_ != nullptr && !this->dac_switch_->state)
    return false;
#endif
  // A pause, or a source going idle, can leave the output speaker running while nothing plays; without this
  // the same last window would be analysed again and again, freezing the lights.
  const uint32_t played = this->played_.load(std::memory_order_relaxed);
  const uint32_t now = millis();
  if (played != this->seen_played_) {
    this->seen_played_ = played;
    this->played_moved_ms_ = now;
  }
  if (now - this->played_moved_ms_ > STALL_MS)
    return false;
  const uint32_t written = this->written_.load(std::memory_order_acquire);
  const uint32_t captured = this->captured_.load(std::memory_order_relaxed);
  uint32_t end;
  if (!math::window_end(written, played, captured, this->audio_stream_info_.ms_to_frames(this->delay_ms_),
                        RING_FRAMES, FFT_SIZE, &end))
    return false;
  for (uint32_t i = 0; i < FFT_SIZE; i++)
    this->window_frames_[i] = this->ring_[(end - FFT_SIZE + i) % RING_FRAMES];
  return true;
}

float LedVisualizer::level(float range_db, float release_ms) {
  float raw = 0;
  if (this->window_()) {
    double sum = 0;
    for (int i = 0; i < FFT_SIZE; i++) {
      const float mono = (this->window_frames_[i].left + this->window_frames_[i].right) * 0.5f;
      sum += mono * mono;
    }
    const float rms = sqrtf(sum / FFT_SIZE) / 32768.0f;
    raw = math::to_unit(20.0f * log10f(rms + 1e-9f), range_db);
  }
  return this->level_meter_.update(raw, millis(), release_ms);
}

void LedVisualizer::spectrum_() {
  for (int i = 0; i < FFT_SIZE; i++) {
    this->re_[i] = (this->window_frames_[i].left + this->window_frames_[i].right) * 0.5f * this->hann_[i];
    this->im_[i] = 0;
  }
  math::fft(this->re_, this->im_, FFT_SIZE, this->cos_t_, this->sin_t_);
}

bool LedVisualizer::beat(float threshold, float max_per_minute) {
  if (!this->window_())
    return false;
  this->spectrum_();
  float bands[BEAT_BANDS];
  math::band_powers(this->re_, this->im_, FFT_SIZE, this->audio_stream_info_.get_sample_rate(), 50, 16000, bands,
                    BEAT_BANDS);
  return this->beat_.update(bands, millis(), threshold, 60000 / max_per_minute);
}

bool LedVisualizer::cover_colors(Color &main, Color &accent) const {
  if (!this->has_cover_colors_)
    return false;
  main = this->cover_main_;
  accent = this->cover_accent_;
  return true;
}

void LedVisualizer::bands(float *out, int n, float range_db, float release_ms) {
  n = std::min(n, MAX_BANDS);
  float raw[MAX_BANDS]{};
  if (this->window_()) {
    this->spectrum_();
    math::band_db(this->re_, this->im_, FFT_SIZE, this->audio_stream_info_.get_sample_rate(), 50, 16000, raw, n);
    for (int b = 0; b < n; b++)
      raw[b] = math::to_unit(raw[b], range_db);
  }
  const uint32_t now = millis();
  for (int b = 0; b < n; b++)
    out[b] = this->band_meters_[b].update(raw[b], now, release_ms);
}

}  // namespace esphome::led_visualizer

#endif
