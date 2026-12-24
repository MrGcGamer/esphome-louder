// Host check: c++ -std=c++17 -o /tmp/test_encoding test_encoding.cpp && /tmp/test_encoding
#undef NDEBUG
#include "encoding.h"

#include <cassert>
#include <cstdio>

using namespace esphome::spi_clockless_led_strip;

int main() {
  for (int value = 0; value < 256; value++) {
    const uint8_t in[2] = {static_cast<uint8_t>(value), static_cast<uint8_t>(~value)};
    uint8_t out[9];
    out[8] = 0x5A;
    encode(in, 2, out);
    assert(out[8] == 0x5A);
    // read it back the way an LED does: by how long the line stays high in each bit
    for (int bit = 0; bit < 16; bit++) {
      const int nibble = (out[bit / 2] >> (bit % 2 ? 0 : 4)) & 0xF;
      const bool one = (in[bit / 8] >> (7 - bit % 8)) & 1;
      assert(nibble == (one ? 0b1110 : 0b1000));
    }
  }
  assert(RESET_BYTES * 8 * 1000000.0 / SPI_HZ >= 280);
  puts("ok");
}
