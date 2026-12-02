#pragma once

#include <cstdint>

#include "protocol.hpp"

namespace esp32_firmware
{

class EncoderBank
{
public:
  bool configure(const int8_t enc_a_pins[NUM_WHEELS], const int8_t enc_b_pins[NUM_WHEELS],
    const int8_t encoder_sign[NUM_WHEELS]);
  void reset_all();
  void sample_all(int32_t ticks_out[NUM_WHEELS]);

private:
  void detach_all();

  bool configured_ = false;
  int8_t a_pins_[NUM_WHEELS]{-1, -1, -1, -1, -1, -1};
  int8_t b_pins_[NUM_WHEELS]{-1, -1, -1, -1, -1, -1};
  int8_t signs_[NUM_WHEELS]{1, 1, 1, 1, 1, 1};
};

}  // namespace esp32_firmware
