#include "led_strip.h"

#ifdef USE_ESP32

#include "encoding.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <esp_heap_caps.h>

namespace esphome::spi_clockless_led_strip {

static const char *const TAG = "spi_clockless_led_strip";

void SPIClocklessLEDStrip::setup() {
  const size_t spi_size = encoded_size(this->data_size_());
  RAMAllocator<uint8_t> allocator(RAMAllocator<uint8_t>::ALLOC_INTERNAL);
  this->spi_buf_ = static_cast<uint8_t *>(heap_caps_calloc(1, spi_size, MALLOC_CAP_DMA));
  if (this->spi_buf_ == nullptr || !this->colors_.allocate(allocator, this->num_leds_)) {
    this->mark_failed(LOG_STR("Not enough memory for the LED buffers"));
    return;
  }

  spi_bus_config_t bus{};
  bus.mosi_io_num = this->pin_;
  bus.miso_io_num = -1;
  bus.sclk_io_num = -1;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = spi_size;
  spi_device_interface_config_t device{};
  device.clock_speed_hz = SPI_HZ;
  device.spics_io_num = -1;
  device.queue_size = 1;
  if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK ||
      spi_bus_add_device(SPI2_HOST, &device, &this->device_) != ESP_OK) {
    this->mark_failed(LOG_STR("SPI setup failed"));
    return;
  }

  this->transaction_.length = spi_size * 8;
  this->transaction_.tx_buffer = this->spi_buf_;
  this->accessor_ = &this->colors_;
}

void SPIClocklessLEDStrip::write_state(light::LightState *state) {
  if (this->is_failed())
    return;
  if (this->in_flight_) {
    spi_transaction_t *done;
    if (spi_device_get_trans_result(this->device_, &done, 0) != ESP_OK) {
      this->schedule_show();
      return;
    }
    this->in_flight_ = false;
  }
  this->mark_shown_();
  encode(this->colors_.color_data, this->data_size_(), this->spi_buf_);
  if (spi_device_queue_trans(this->device_, &this->transaction_, 0) != ESP_OK) {
    this->status_set_warning();
    this->schedule_show();
    return;
  }
  this->in_flight_ = true;
  this->status_clear_warning();
}

void SPIClocklessLEDStrip::dump_config() {
  ESP_LOGCONFIG(TAG,
                "SPI Clockless LED Strip:\n"
                "  Pin: %u\n"
                "  Number of LEDs: %u",
                this->pin_, this->num_leds_);
}

}  // namespace esphome::spi_clockless_led_strip

#endif
