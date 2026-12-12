/*
 * Copyright (C) OpenTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * S31 haptic. Same contract as PA01: 10 kHz PWM, duty is a percent
 * (0 = off, 100 = full). Strength comes from haptic.cpp.
 */

#include "edgetx.h"

#if defined(HAPTIC_PWM)

#include "driver/gpio.h"
#include "driver/ledc.h"

// Timer 0 / channel 0 stay free for the backlight helper.
#define HAPTIC_LEDC_MODE   LEDC_LOW_SPEED_MODE
#define HAPTIC_LEDC_TIMER  LEDC_TIMER_1
#define HAPTIC_LEDC_CHAN   LEDC_CHANNEL_1
#define HAPTIC_LEDC_BITS   LEDC_TIMER_10_BIT
#define HAPTIC_DUTY_MAX    ((1u << 10) - 1)

static bool haptic_ready = false;

void hapticInit(void)
{
  ledc_timer_config_t timer = {
      .speed_mode = HAPTIC_LEDC_MODE,
      .duty_resolution = HAPTIC_LEDC_BITS,
      .timer_num = HAPTIC_LEDC_TIMER,
      .freq_hz = 10000,
      .clk_cfg = LEDC_AUTO_CLK,
  };
  ledc_channel_config_t channel = {
      .gpio_num = HAPTIC_GPIO,
      .speed_mode = HAPTIC_LEDC_MODE,
      .channel = HAPTIC_LEDC_CHAN,
      .timer_sel = HAPTIC_LEDC_TIMER,
      .duty = 0,
      .hpoint = 0,
  };

  if (ledc_timer_config(&timer) != ESP_OK ||
      ledc_channel_config(&channel) != ESP_OK) {
    TRACE("haptic: LEDC init failed");
    return;
  }
  haptic_ready = true;
}

void hapticOn(uint32_t pwmPercent)
{
  if (!haptic_ready) return;
  if (pwmPercent > 100) pwmPercent = 100;
  uint32_t duty = (pwmPercent * HAPTIC_DUTY_MAX) / 100;
  ledc_set_duty_and_update(HAPTIC_LEDC_MODE, HAPTIC_LEDC_CHAN, duty, 0);
}

void hapticOff(void) { hapticOn(0); }

void hapticDone(void) { hapticOff(); }

#endif
