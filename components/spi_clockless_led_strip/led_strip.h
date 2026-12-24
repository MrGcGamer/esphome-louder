#pragma once

#ifdef USE_ESP32

#include "esphome/components/light/addressable_light.h"
#include "esphome/components/light/channel_colors.h"
#include "esphome/core/component.h"

#include <driver/spi_master.h>

namespace esphome::spi_clockless_led_strip {

/// Drives a WS2812-style strip from the data line of an SPI port. The whole frame lies in memory and goes out in
/// one DMA transfer, so a busy CPU can't disturb it. ESPHome's RMT driver has to refill a small buffer several
/// times a frame, and on the classic ESP32, which has no DMA for RMT, Wi-Fi and Bluetooth made it late.
class SPIClocklessLEDStrip final : public light::AddressableLight {
 public:
  void setup() override;
  void write_state(light::LightState *state) override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  int32_t size() const override { return this->num_leds_; }
  light::LightTraits get_traits() override { return this->colors_.channel_colors.traits(); }
  void clear_effect_data() override { this->colors_.clear_effect_data(this->num_leds_); }

  void set_pin(uint8_t pin) { this->pin_ = pin; }
  /// Only before setup(), which sizes the buffers from it.
  void set_num_leds(uint16_t num_leds) { this->num_leds_ = num_leds; }
  void set_channel_colors(light::ChannelColors channel_colors) { this->colors_.channel_colors = channel_colors; }

 protected:
  size_t data_size_() const { return this->num_leds_ * this->colors_.channel_colors.bytes_per_led(); }

  uint16_t num_leds_{0};
  uint8_t pin_{0};
  bool in_flight_{false};
  light::CorrectedBufferColorAccessor colors_{nullptr, nullptr, {0, 1, 2}, &this->correction_};
  spi_device_handle_t device_{nullptr};
  uint8_t *spi_buf_{nullptr};
  // the driver keeps a pointer to it until the transfer is done
  spi_transaction_t transaction_{};
};

}  // namespace esphome::spi_clockless_led_strip

#endif
