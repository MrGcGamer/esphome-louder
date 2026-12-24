#pragma once

// No ESPHome includes, so it can be checked on a host compiler (see test_encoding.cpp).

#include <cstddef>
#include <cstdint>

namespace esphome::spi_clockless_led_strip {

/// Each LED data bit goes out as four SPI bits of 312.5 ns: 1000 for a 0, 1110 for a 1. That suits the WS2812B
/// and WS2815 alike.
static constexpr int SPI_HZ = 3200000;
static constexpr size_t SPI_BYTES_PER_BYTE = 4;
/// Zeros after each frame hold the line low for 300 us, the pause that makes a WS2815 show it (it needs 280).
static constexpr size_t RESET_BYTES = 120;

inline size_t encoded_size(size_t len) { return len * SPI_BYTES_PER_BYTE + RESET_BYTES; }

/// Writes `len` bytes of LED data to `out` as SPI data, most significant bit first. Leaves the reset bytes alone.
inline void encode(const uint8_t *in, size_t len, uint8_t *out) {
  static constexpr uint8_t PAIRS[4] = {0x88, 0x8E, 0xE8, 0xEE};
  for (size_t i = 0; i < len; i++) {
    for (int shift = 6; shift >= 0; shift -= 2)
      *out++ = PAIRS[(in[i] >> shift) & 3];
  }
}

}  // namespace esphome::spi_clockless_led_strip
