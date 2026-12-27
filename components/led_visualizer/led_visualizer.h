#pragma once

#ifdef USE_ESP32

#include "esphome/components/speaker/speaker.h"
#include "esphome/core/color.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_SENDSPIN_COLOR
#include "esphome/components/sendspin/sendspin_hub.h"
#endif

#include "visu_math.h"

#include <atomic>

namespace esphome::led_visualizer {

/// Pass-through speaker that remembers the audio on its way to the output speaker, so light effects can draw
/// a VU meter or spectrum of whatever is playing, regardless of the media source it came from.
///
/// The analysed window ends at what the output speaker reports as played rather than at what was written,
/// so the lights follow the sound instead of running a buffer's length ahead of it.
class LedVisualizer final : public Component, public speaker::Speaker {
 public:
  static constexpr int FFT_SIZE = 1024;
  static constexpr int MAX_BANDS = 64;
  // about an octave each; more bands didn't catch more hits in testing, only flickered more
  static constexpr int BEAT_BANDS = 8;

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  size_t play(const uint8_t *data, size_t length, TickType_t ticks_to_wait) override;
  size_t play(const uint8_t *data, size_t length) override { return this->play(data, length, 0); }

  void start() override;
  void stop() override;
  void finish() override;

  void set_pause_state(bool pause_state) override { this->output_speaker_->set_pause_state(pause_state); }
  bool get_pause_state() const override { return this->output_speaker_->get_pause_state(); }
  bool has_buffered_data() const override { return this->output_speaker_->has_buffered_data(); }

  void set_volume(float volume) override {
    this->volume_ = volume;
    this->output_speaker_->set_volume(volume);
  }
  float get_volume() override { return this->output_speaker_->get_volume(); }
  void set_mute_state(bool mute_state) override {
    this->mute_state_ = mute_state;
    this->output_speaker_->set_mute_state(mute_state);
  }
  bool get_mute_state() override { return this->output_speaker_->get_mute_state(); }

  void set_output_speaker(speaker::Speaker *speaker) { this->output_speaker_ = speaker; }
  void set_delay(uint32_t delay_ms) { this->delay_ms_ = delay_ms; }
#ifdef USE_SWITCH
  void set_dac_switch(switch_::Switch *dac_switch) { this->dac_switch_ = dac_switch; }
#endif
#ifdef USE_SENDSPIN_COLOR
  void set_sendspin_hub(sendspin_::SendspinHub *hub) { this->sendspin_hub_ = hub; }
#endif

  /// Mono (L+R)/2 RMS level mapped from [-range_db, 0] dBFS onto [0, 1]. Rises quickly and falls steadily, a
  /// full bar emptying in `release_ms`, down to 0 once playback stops or stalls. Call from the main loop only
  /// (light effects).
  float level(float range_db = 48.0f, float release_ms = 800.0f);
  /// Fills `n` (capped at MAX_BANDS) log-spaced spectrum bands from 50 Hz to 16 kHz, each mapped like level().
  void bands(float *out, int n, float range_db = 60.0f, float release_ms = 400.0f);
  /// True on the call that hears a beat: the sound jumping to `threshold` times where it just was, across
  /// BEAT_BANDS bands from 50 Hz to 16 kHz, at most `max_per_minute` times a minute. Call from the main loop only.
  bool beat(float threshold = 1.6f, float max_per_minute = 300);
  /// The cover art's main and accent colours, as Music Assistant sends them over Sendspin, brightened for LEDs. Both
  /// are the same if only one of them is colourful. False, leaving them alone, if there is no cover or neither is.
  bool cover_colors(Color &main, Color &accent) const;

 protected:
  using Frame = math::Frame;

  void capture_(const uint8_t *data, size_t length);
  /// Finds the write counter `end` that the sound being heard has got to. False if nothing is heard, or if fewer than
  /// `frames` before it are among the last `available` ones written.
  bool window_(uint32_t available, uint32_t frames, uint32_t *end);
  /// Like window_(), for the FFT_SIZE frames before `end` in the ring, which it keeps being filled.
  bool ring_window_(uint32_t *end);
  /// FFT of the mono mix of the window ending at `end` into re_/im_.
  void spectrum_(uint32_t end);

  speaker::Speaker *output_speaker_{nullptr};
#ifdef USE_SWITCH
  switch_::Switch *dac_switch_{nullptr};
#endif
#ifdef USE_SENDSPIN_COLOR
  sendspin_::SendspinHub *sendspin_hub_{nullptr};
#endif
  bool has_cover_colors_{false};
  Color cover_main_, cover_accent_;

  // 2^15 frames is 680 ms at 48 kHz: the output speaker's buffer (500 ms), DMA and `delay` all have to fit
  // behind the write head, or the window ends up ahead of what is audible
  static constexpr uint32_t RING_FRAMES = 1 << 15;
  Frame *ring_{nullptr};
  // Written by the audio task, read by the main loop. The read window trails the write head by the output
  // buffer's length, so the two only overlap if the main loop stalls; the cost then is one garbled frame.
  std::atomic<uint32_t> written_{0};
  std::atomic<uint32_t> played_{0};
  // Frames written since start(), saturating at RING_FRAMES: unlike written_, they never wrap. captured_ counts those
  // in the ring, which is only filled while an effect that needs it runs, as external memory is slow.
  std::atomic<uint32_t> metered_{0};
  std::atomic<uint32_t> captured_{0};
  std::atomic<uint32_t> ring_wanted_ms_{0};
  static constexpr uint32_t BLOCK_FRAMES = 128;
  math::LoudnessHistory<BLOCK_FRAMES, RING_FRAMES / BLOCK_FRAMES> loudness_;
  // main loop only: when played_ last moved, to tell a pause or an idle source from playback
  uint32_t seen_played_{0};
  uint32_t played_moved_ms_{0};
  math::PartialFrame partial_;

  float *re_{nullptr}, *im_{nullptr}, *hann_{nullptr}, *cos_t_{nullptr}, *sin_t_{nullptr};
  math::LevelMeter level_meter_;
  math::LevelMeter band_meters_[MAX_BANDS];
  math::BeatDetector<BEAT_BANDS> beat_;
  uint32_t delay_ms_{0};
};

}  // namespace esphome::led_visualizer

#endif
