#include "encoders.hpp"

#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/pcnt.h"

namespace esp32_firmware
{

namespace
{

constexpr std::size_t kNumPcntEncoders = 4;
constexpr std::size_t kNumIsrEncoders = 2;
constexpr int16_t kPcntLimit = 30000;

constexpr int8_t kQuadTable[16] = {
  0, -1, 1, 0,
  1, 0, 0, -1,
  -1, 0, 0, 1,
  0, 1, -1, 0
};

struct IsrEncoderState
{
  int8_t pin_a = -1;
  int8_t pin_b = -1;
  volatile uint8_t prev_ab = 0;
  volatile int32_t ticks = 0;
};

portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t g_pcnt_overflow[kNumPcntEncoders]{0, 0, 0, 0};
bool g_pcnt_isr_installed = false;
IsrEncoderState g_isr_states[kNumIsrEncoders]{};

void IRAM_ATTR pcnt_overflow_isr(void * arg)
{
  const int unit_idx = static_cast<int>(reinterpret_cast<intptr_t>(arg));
  const pcnt_unit_t unit = static_cast<pcnt_unit_t>(unit_idx);
  uint32_t status = 0;
  pcnt_get_event_status(unit, &status);
  if ((status & PCNT_EVT_H_LIM) != 0) {
    g_pcnt_overflow[unit_idx] += kPcntLimit;
  }
  if ((status & PCNT_EVT_L_LIM) != 0) {
    g_pcnt_overflow[unit_idx] -= kPcntLimit;
  }
}

void IRAM_ATTR gpio_quad_isr(void * arg)
{
  auto * state = static_cast<IsrEncoderState *>(arg);
  const uint8_t a = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(state->pin_a)));
  const uint8_t b = static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(state->pin_b)));
  const uint8_t ab = static_cast<uint8_t>((a << 1) | b);
  const uint8_t idx = static_cast<uint8_t>((state->prev_ab << 2) | ab);
  state->prev_ab = ab;
  state->ticks += kQuadTable[idx];
}

void configure_pcnt_quad_unit(int unit_idx, int8_t pin_a, int8_t pin_b)
{
  const pcnt_unit_t unit = static_cast<pcnt_unit_t>(unit_idx);

  pcnt_config_t ch0{};
  ch0.pulse_gpio_num = pin_a;
  ch0.ctrl_gpio_num = pin_b;
  ch0.channel = PCNT_CHANNEL_0;
  ch0.unit = unit;
  ch0.pos_mode = PCNT_COUNT_DEC;
  ch0.neg_mode = PCNT_COUNT_INC;
  ch0.lctrl_mode = PCNT_MODE_REVERSE;
  ch0.hctrl_mode = PCNT_MODE_KEEP;
  ch0.counter_h_lim = kPcntLimit;
  ch0.counter_l_lim = -kPcntLimit;
  pcnt_unit_config(&ch0);

  pcnt_config_t ch1{};
  ch1.pulse_gpio_num = pin_b;
  ch1.ctrl_gpio_num = pin_a;
  ch1.channel = PCNT_CHANNEL_1;
  ch1.unit = unit;
  ch1.pos_mode = PCNT_COUNT_INC;
  ch1.neg_mode = PCNT_COUNT_DEC;
  ch1.lctrl_mode = PCNT_MODE_REVERSE;
  ch1.hctrl_mode = PCNT_MODE_KEEP;
  ch1.counter_h_lim = kPcntLimit;
  ch1.counter_l_lim = -kPcntLimit;
  pcnt_unit_config(&ch1);

  pcnt_set_filter_value(unit, 100);  // ~1.25 us glitch filter @ 80 MHz APB
  pcnt_filter_enable(unit);

  pcnt_event_enable(unit, PCNT_EVT_H_LIM);
  pcnt_event_enable(unit, PCNT_EVT_L_LIM);

  if (!g_pcnt_isr_installed) {
    pcnt_isr_service_install(0);
    g_pcnt_isr_installed = true;
  }
  pcnt_isr_handler_remove(unit);
  pcnt_isr_handler_add(unit, pcnt_overflow_isr, reinterpret_cast<void *>(static_cast<intptr_t>(unit_idx)));

  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  g_pcnt_overflow[unit_idx] = 0;
  pcnt_counter_resume(unit);
}

}  // namespace

void EncoderBank::detach_all()
{
  if (!configured_) {
    return;
  }
  for (std::size_t i = 0; i < kNumPcntEncoders; ++i) {
    const pcnt_unit_t unit = static_cast<pcnt_unit_t>(i);
    pcnt_counter_pause(unit);
    pcnt_isr_handler_remove(unit);
  }
  for (std::size_t i = 0; i < kNumIsrEncoders; ++i) {
    if (g_isr_states[i].pin_a >= 0) {
      detachInterrupt(digitalPinToInterrupt(g_isr_states[i].pin_a));
    }
    if (g_isr_states[i].pin_b >= 0) {
      detachInterrupt(digitalPinToInterrupt(g_isr_states[i].pin_b));
    }
    g_isr_states[i].pin_a = -1;
    g_isr_states[i].pin_b = -1;
  }
  configured_ = false;
}

bool EncoderBank::configure(
  const int8_t enc_a_pins[NUM_WHEELS],
  const int8_t enc_b_pins[NUM_WHEELS],
  const int8_t encoder_sign[NUM_WHEELS])
{
  detach_all();

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    a_pins_[i] = enc_a_pins[i];
    b_pins_[i] = enc_b_pins[i];
    signs_[i] = encoder_sign[i];
    pinMode(a_pins_[i], INPUT_PULLUP);
    pinMode(b_pins_[i], INPUT_PULLUP);
  }

  for (std::size_t i = 0; i < kNumPcntEncoders; ++i) {
    configure_pcnt_quad_unit(static_cast<int>(i), a_pins_[i], b_pins_[i]);
  }

  for (std::size_t i = 0; i < kNumIsrEncoders; ++i) {
    const std::size_t wheel_idx = kNumPcntEncoders + i;
    IsrEncoderState & st = g_isr_states[i];
    st.pin_a = a_pins_[wheel_idx];
    st.pin_b = b_pins_[wheel_idx];
    const uint8_t a = static_cast<uint8_t>(digitalRead(st.pin_a));
    const uint8_t b = static_cast<uint8_t>(digitalRead(st.pin_b));
    st.prev_ab = static_cast<uint8_t>((a << 1) | b);
    st.ticks = 0;
    attachInterruptArg(digitalPinToInterrupt(st.pin_a), gpio_quad_isr, &st, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(st.pin_b), gpio_quad_isr, &st, CHANGE);
  }

  configured_ = true;
  return true;
}

void EncoderBank::reset_all()
{
  if (!configured_) {
    return;
  }
  portENTER_CRITICAL(&g_enc_mux);
  for (std::size_t i = 0; i < kNumPcntEncoders; ++i) {
    const pcnt_unit_t unit = static_cast<pcnt_unit_t>(i);
    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    g_pcnt_overflow[i] = 0;
    pcnt_counter_resume(unit);
  }
  for (std::size_t i = 0; i < kNumIsrEncoders; ++i) {
    g_isr_states[i].ticks = 0;
  }
  portEXIT_CRITICAL(&g_enc_mux);
}

void EncoderBank::sample_all(int32_t ticks_out[NUM_WHEELS])
{
  if (!configured_) {
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      ticks_out[i] = 0;
    }
    return;
  }

  for (std::size_t i = 0; i < kNumPcntEncoders; ++i) {
    int16_t count = 0;
    int32_t overflow = 0;
    portENTER_CRITICAL(&g_enc_mux);
    pcnt_get_counter_value(static_cast<pcnt_unit_t>(i), &count);
    overflow = g_pcnt_overflow[i];
    portEXIT_CRITICAL(&g_enc_mux);
    ticks_out[i] = (overflow + static_cast<int32_t>(count)) * static_cast<int32_t>(signs_[i]);
  }

  for (std::size_t i = 0; i < kNumIsrEncoders; ++i) {
    int32_t raw = 0;
    portENTER_CRITICAL(&g_enc_mux);
    raw = g_isr_states[i].ticks;
    portEXIT_CRITICAL(&g_enc_mux);
    const std::size_t wheel_idx = kNumPcntEncoders + i;
    ticks_out[wheel_idx] = raw * static_cast<int32_t>(signs_[wheel_idx]);
  }
}

}  // namespace esp32_firmware
