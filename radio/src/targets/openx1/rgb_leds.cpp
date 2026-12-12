/*
 * Copyright (C) OpenTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * S31 WS2812 strip. Same public API and 900 ns timing as PA01
 * (T0H 250 ns, T1H 583 ns, period 917 ns), GRB, MSB first.
 * RMT idle is low, so the 50 ms refresh gap is the reset pulse.
 */

#include "edgetx.h"

#if defined(LED_STRIP_GPIO)

#include "boards/generic_stm32/rgb_leds.h"
#include "os/task.h"
#include "os/timer.h"

#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"

#include <string.h>

// 40 MHz: 1 tick = 25 ns. 250/25=10, 667/25=27, 583/25=23, 334/25=13.
#define RGB_TICK_T0H 10
#define RGB_TICK_T0L 27
#define RGB_TICK_T1H 23
#define RGB_TICK_T1L 13

static uint8_t _led_colors[3 * LED_STRIP_LENGTH];
static uint8_t _back_colors[3 * LED_STRIP_LENGTH];

static volatile uint32_t _commit_seq = 0;
static uint32_t _consumed_seq = 0;

static inline void _compiler_barrier()
{
  asm volatile("" ::: "memory");
}

static inline void _begin_batch()
{
  _commit_seq |= 1u;
  _compiler_barrier();
}

static timer_handle_t _refresh_timer = TIMER_INITIALIZER;
static rmt_channel_handle_t _tx = nullptr;
static rmt_encoder_handle_t _encoder = nullptr;

static void set_pixel(uint8_t* buf, uint8_t led, uint8_t r, uint8_t g, uint8_t b)
{
  if (led >= LED_STRIP_LENGTH) return;
  uint8_t* pixel = buf + led * 3;
  pixel[0] = g;
  pixel[1] = r;
  pixel[2] = b;
}

static void flush()
{
  if (!_tx || !_encoder) return;
  if (rmt_tx_wait_all_done(_tx, 0) != ESP_OK) return;

  uint32_t seq = _commit_seq;
  if ((seq & 1u) == 0u && seq != _consumed_seq) {
    memcpy(_led_colors, _back_colors, sizeof(_led_colors));
    _consumed_seq = seq;
  }

  rmt_transmit_config_t tx_cfg = {
      .loop_count = 0,
      .flags = {
          .eot_level = 0,
      },
  };
  rmt_transmit(_tx, _encoder, _led_colors, sizeof(_led_colors), &tx_cfg);
}

__attribute__((weak)) void rgbLedOnUpdate() {}

static void refresh_cb(timer_handle_t* timer)
{
  (void)timer;
  rgbLedOnUpdate();
  flush();
}

static void rgbLedStart()
{
  if (!timer_is_created(&_refresh_timer)) {
    timer_create(&_refresh_timer, refresh_cb, "rgbled",
                 LED_STRIP_REFRESH_PERIOD, true);
  }
  if (timer_start(&_refresh_timer) != 0) {
    TRACE("rgb: refresh timer failed");
  }
}

void rgbLedStop()
{
  timer_stop(&_refresh_timer);
}

void rgbLedHwInit()
{
  if (_tx) return;

  rmt_tx_channel_config_t tx_cfg = {
      .gpio_num = LED_STRIP_GPIO,
      .clk_src = RMT_CLK_SRC_DEFAULT,
      .resolution_hz = 40000000,
      .mem_block_symbols = 64,
      .trans_queue_depth = 4,
      .flags = {
          .init_level = 0,
      },
  };
  rmt_bytes_encoder_config_t enc_cfg = {
      .bit0 = {
          .duration0 = RGB_TICK_T0H,
          .level0 = 1,
          .duration1 = RGB_TICK_T0L,
          .level1 = 0,
      },
      .bit1 = {
          .duration0 = RGB_TICK_T1H,
          .level0 = 1,
          .duration1 = RGB_TICK_T1L,
          .level1 = 0,
      },
      .flags = {
          .msb_first = 1,
      },
  };

  esp_err_t err = rmt_new_tx_channel(&tx_cfg, &_tx);
  if (err == ESP_OK) err = rmt_new_bytes_encoder(&enc_cfg, &_encoder);
  if (err == ESP_OK) err = rmt_enable(_tx);
  if (err != ESP_OK) {
    if (_encoder) rmt_del_encoder(_encoder);
    if (_tx) rmt_del_channel(_tx);
    _encoder = nullptr;
    _tx = nullptr;
    TRACE("rgb: RMT init failed");
    return;
  }
  rgbLedClearAll();
}

void rgbLedInit()
{
  rgbLedHwInit();
  rgbLedStart();
}

void rgbSetLedColor(uint8_t led, uint8_t r, uint8_t g, uint8_t b)
{
  _begin_batch();
  set_pixel(_back_colors, led, r, g, b);
}

uint32_t rgbGetLedColor(uint8_t led)
{
  if (led >= LED_STRIP_LENGTH) return 0;
  const uint8_t* pixel = _back_colors + led * 3;
  return (pixel[1] << 16) + (pixel[0] << 8) + pixel[2];
}

bool rgbGetState(uint8_t led)
{
  if (led >= LED_STRIP_LENGTH) return false;
  const uint8_t* pixel = _back_colors + led * 3;
  return pixel[0] || pixel[1] || pixel[2];
}

void rgbLedColorApply()
{
  _compiler_barrier();
  _commit_seq = (_commit_seq | 1u) + 1u;
  if (!scheduler_is_running()) {
    flush();
  }
}

void rgbLedClearAll()
{
  _begin_batch();
  memset(_back_colors, 0, sizeof(_back_colors));
  rgbLedColorApply();
}

void turnOffRGBLeds()
{
  rgbLedClearAll();
}

#endif
