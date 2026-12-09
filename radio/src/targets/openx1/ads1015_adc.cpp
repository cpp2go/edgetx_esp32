/*
 * Copyright (C) OpenTX
 *
 * Based on code named
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#include "edgetx.h"
#include "hal/adc_driver.h"
#include <string.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "i2c_driver.h"
#include "ads1x15.h"
#include "hal_adc_inputs.inc"

#include "tasks.h"
#include "tasks/mixer_task.h"

#if defined(CONFIG_IDF_TARGET_ESP32S31) || defined(CONFIG_IDF_TARGET_ESP32P4)
#define OPENX1_ADS1115_ONBOARD 1
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#endif

extern i2c_master_bus_handle_t ads_i2c_bus_handle;

typedef struct {
  uint8_t ads_index;
  uint16_t mux;
  uint8_t etx_adc_channel;
} ads1015_channel_t;

#include "ads1015_adc_inputs.inc"

static TaskHandle_t s_task_handle;
static bool s_ads_present;

uint8_t m_bitShift;   ///< bit shift amount
adsGain_t m_gain;     ///< ADC gain
uint16_t m_dataRate;  ///< Data rate

#if defined(OPENX1_ADS1115_ONBOARD)
// Chip index 1 in ads1015_adc_inputs.inc is the on-chip ADC
// (potentiometers, then VBAT). RTC_BAT stays a copy of VBAT.
#define ONBOARD_ADC_SAMPLES 16
// S31 is 0 dB only, about -2 V..+2 V. P4 at 12 dB reads about 0..3.3 V.
#if defined(CONFIG_IDF_TARGET_ESP32S31)
#define ONBOARD_ADC_ATTEN    ADC_ATTEN_DB_0
#define ONBOARD_POT_FULL_MV  2000
#else
#define ONBOARD_ADC_ATTEN    ADC_ATTEN_DB_12
#define ONBOARD_POT_FULL_MV  3300
#endif

static adc_oneshot_unit_handle_t s_adc1;
static adc_channel_t s_onboard_chan[3];
static adc_cali_handle_t s_onboard_cali[3];
static bool s_onboard_cali_ok[3];
static int s_onboard_cnt;
static adc_channel_t s_vbat_chan;
static bool s_vbat_valid;

static bool onboard_adc_init(void)
{
  const int pins[] = { ADC_POT1_GPIO, ADC_POT2_GPIO, ADC_VBAT_GPIO };
  adc_oneshot_unit_init_cfg_t unit_cfg = {
      .unit_id = ADC_UNIT_1,
#if SOC_ADC_RTC_CTRL_SUPPORTED
      .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
#else
      .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
#endif
      .ulp_mode = ADC_ULP_MODE_DISABLE,
  };
  if (adc_oneshot_new_unit(&unit_cfg, &s_adc1) != ESP_OK) {
    TRACE_ERROR("on-chip ADC unit init failed");
    return false;
  }

  adc_oneshot_chan_cfg_t chan_cfg = {
      .atten = ONBOARD_ADC_ATTEN,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  s_onboard_cnt = 0;
  for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
    adc_unit_t unit;
    adc_channel_t chan;
    if (adc_oneshot_io_to_channel(pins[i], &unit, &chan) != ESP_OK || unit != ADC_UNIT_1) {
      TRACE_ERROR("GPIO %d is not ADC1", (int)pins[i]);
      continue;
    }
    if (adc_oneshot_config_channel(s_adc1, chan, &chan_cfg) != ESP_OK) {
      TRACE_ERROR("on-chip ADC channel config failed");
      continue;
    }
#if defined(CONFIG_IDF_TARGET_ESP32S31)
    if (!s_onboard_cali_ok[0]) {
      adc_cali_line_fitting_config_t cal = {
          .unit_id = ADC_UNIT_1,
          .atten = ONBOARD_ADC_ATTEN,
          .bitwidth = ADC_BITWIDTH_DEFAULT,
      };
      s_onboard_cali_ok[0] =
          adc_cali_create_scheme_line_fitting(&cal, &s_onboard_cali[0]) == ESP_OK;
      if (!s_onboard_cali_ok[0]) TRACE_ERROR("S31 ADC calibration unavailable");
    }
#else
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1,
        .chan = chan,
        .atten = ONBOARD_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_onboard_cali_ok[s_onboard_cnt] =
        adc_cali_create_scheme_curve_fitting(&cal, &s_onboard_cali[s_onboard_cnt]) == ESP_OK;
    if (!s_onboard_cali_ok[s_onboard_cnt]) TRACE_ERROR("P4 ADC calibration unavailable");
#endif
    if (pins[i] == ADC_VBAT_GPIO) {
      s_vbat_chan = chan;
      s_vbat_valid = true;
    }
    s_onboard_chan[s_onboard_cnt++] = chan;
  }
  return s_onboard_cnt > 0;
}

// Average to the pin voltage in mV. S31 N-side channels come back non-inverted.
static int onboard_read_mv(int idx)
{
  if (!s_adc1 || idx < 0 || idx >= s_onboard_cnt) return 0;
#if defined(CONFIG_IDF_TARGET_ESP32S31)
  if (!s_onboard_cali_ok[0]) return 0;
#else
  if (!s_onboard_cali_ok[idx]) return 0;
#endif
  int sum = 0;
  int n = 0;
  for (int i = 0; i < ONBOARD_ADC_SAMPLES; i++) {
    int raw = 0;
    int mv = 0;
    if (adc_oneshot_read(s_adc1, s_onboard_chan[idx], &raw) != ESP_OK) continue;
#if defined(CONFIG_IDF_TARGET_ESP32S31)
    if (adc_cali_chan_raw_to_voltage(s_onboard_cali[0], s_onboard_chan[idx], raw, &mv) != ESP_OK)
      continue;
#else
    if (adc_cali_raw_to_voltage(s_onboard_cali[idx], raw, &mv) != ESP_OK) continue;
#endif
    sum += mv;
    n++;
  }
  return n ? sum / n : 0;
}

// VBAT is scaled as a 3.3 V ADC so getBatteryVoltage() divider math stays valid.
// Pot full scale follows the chip: 2.0 V on S31, 3.3 V on P4.
static uint16_t onboard_mv_to_counts(int mv, bool vbat)
{
  const int full_mv = vbat ? 3300 : ONBOARD_POT_FULL_MV;
  if (mv < 0) mv = 0;
  if (mv > full_mv) mv = full_mv;
  return (uint16_t)((mv * ADC_MAX_VALUE) / full_mv);
}
#endif

static bool ads1015_hal_adc_init() { 
    return true; 
}

static esp_err_t startADCReading(i2c_master_dev_handle_t ads, uint16_t mux)
{
  uint16_t config =
      ADS1X15_REG_CONFIG_CQUE_1CONV |
      ADS1X15_REG_CONFIG_CLAT_NONLAT |
      ADS1X15_REG_CONFIG_CPOL_ACTVLOW |
      ADS1X15_REG_CONFIG_CMODE_TRAD |
      ADS1X15_REG_CONFIG_MODE_SINGLE;

  config |= m_gain;
  config |= m_dataRate;
  config |= mux;
  config |= ADS1X15_REG_CONFIG_OS_SINGLE;

  esp_err_t ret = i2c_register_write_uint16(ads, ADS1X15_REG_POINTER_CONFIG, config);
  if (ret != ESP_OK) { TRACE_ERROR("ADS startADC config err=%d", (int)ret); return ret; }

  ret = i2c_register_write_uint16(ads, ADS1X15_REG_POINTER_HITHRESH, 0x8000);
  if (ret != ESP_OK) { TRACE_ERROR("ADS startADC hithresh err=%d", (int)ret); return ret; }

  ret = i2c_register_write_uint16(ads, ADS1X15_REG_POINTER_LOWTHRESH, 0x0000);
  if (ret != ESP_OK) { TRACE_ERROR("ADS startADC lowthresh err=%d", (int)ret); }
  return ret;
}

static int16_t getLastConversionResults(i2c_master_dev_handle_t ads)
{
  uint16_t res = 0;
  esp_err_t ret = i2c_register_read_uint16(ads, ADS1X15_REG_POINTER_CONVERT, &res);
  if (ret != ESP_OK) { TRACE_ERROR("ADS getResult err=%d", (int)ret); return 0; }

  if (m_bitShift == 0) {
    return (int16_t)res;
  }

  res = res >> m_bitShift;
  if (res > 0x07FF) {
    res |= 0xF000;
  }
  return (int16_t)res;
}

static bool conversionComplete(i2c_master_dev_handle_t ads)
{
  uint16_t result = 0;
  esp_err_t ret = i2c_register_read_uint16(ads, ADS1X15_REG_POINTER_CONFIG, &result);
  if (ret != ESP_OK) return true; // treat as done to break the wait loop
  return (result & 0x8000) != 0;
}

static int16_t readADC(i2c_master_dev_handle_t ads, uint16_t mux)
{
  if (startADCReading(ads, mux) != ESP_OK) return 0;

  // Wait for conversion with timeout (~10ms at 3300 SPS)
  int timeout = 200;
  while (!conversionComplete(ads) && --timeout > 0)
    ;

  if (timeout <= 0) { TRACE_ERROR("ADS conversionComplete timeout"); return 0; }

  return getLastConversionResults(ads);
}

float computeVolts(int16_t counts) {
  // see data sheet Table 3
  float fsRange;
  switch (m_gain) {
  case GAIN_TWOTHIRDS:
    fsRange = 6.144f;
    break;
  case GAIN_ONE:
    fsRange = 4.096f;
    break;
  case GAIN_TWO:
    fsRange = 2.048f;
    break;
  case GAIN_FOUR:
    fsRange = 1.024f;
    break;
  case GAIN_EIGHT:
    fsRange = 0.512f;
    break;
  case GAIN_SIXTEEN:
    fsRange = 0.256f;
    break;
  default:
    fsRange = 0.0f;
  }
  return counts * (fsRange / (32768 >> m_bitShift));
}

static bool ads1015_hal_adc_start_read() { 
    return true; 
}

static void ads1015_hal_adc_wait_completion() {
}

static const etx_hal_adc_driver_t ads1015_hal_adc_driver = {
    .inputs = _hal_inputs,
    .default_pots_cfg = _pot_default_config,
    .init = ads1015_hal_adc_init,
    .start_conversion = ads1015_hal_adc_start_read,
    .wait_completion = ads1015_hal_adc_wait_completion,
};

static void task_adc()
{
  s_task_handle = xTaskGetCurrentTaskHandle();
  int channel_cnt = sizeof(ads_channels) / sizeof(ads_channels[0]);
  int index = 0;
#if defined(OPENX1_ADS1115_ONBOARD)
  int onboard_i = 0;
#endif
  while (1) {
    if (0xFFFF == ads_channels[index].mux) {
      // OpenX1 has no separate RTC battery — mirror main VBAT channel.
      uint8_t offset = adcGetInputOffset(ADC_INPUT_VBAT);
      uint16_t vbat = getAnalogValue(offset);
      setAnalogValue(ads_channels[index].etx_adc_channel, vbat);
    }
#if defined(OPENX1_ADS1115_ONBOARD)
    else if (ads_channels[index].ads_index != 0) {
      // Second ADS chip is not fitted: pots and VBAT are on ADC1.
      if (onboard_i < s_onboard_cnt) {
        bool vbat = s_vbat_valid && s_onboard_chan[onboard_i] == s_vbat_chan;
        int mv = onboard_read_mv(onboard_i);
        setAnalogValue(ads_channels[index].etx_adc_channel, onboard_mv_to_counts(mv, vbat));
      }
      onboard_i++;
    }
#endif
    else if (s_ads_present) {
      int16_t adcval = readADC(ads[ads_channels[index].ads_index], ads_channels[index].mux);
#if defined(OPENX1_ADS1115_ONBOARD)
      if (adcval < 0) adcval = 0;
#endif
      setAnalogValue(ads_channels[index].etx_adc_channel, adcval);
    }
    index++;
    if (index >= channel_cnt) {
      index = 0;
#if defined(OPENX1_ADS1115_ONBOARD)
      onboard_i = 0;
      // Four ADS1115 conversions already take ~5 ms; just yield.
      RTOS_WAIT_MS(1);
#else
      RTOS_WAIT_MS(MS_BETWEEN_CHANNEL);
#endif
    }
  }
}

#define TASKADC_STACK_SIZE (1024 * 4)
#define TASKADC_PRIO 5

static task_handle_t taskIdADC;
TASK_DEFINE_STACK(taskADC_stack, TASKADC_STACK_SIZE);
void ads1015_adc_init(void)
{
#if defined(OPENX1_ADS1115_ONBOARD)
  // One ADS1115, ±4.096 V, 860 SPS. Four single-ended sticks share it,
  // so each stick updates at about 170 Hz. bitShift 0 keeps the 16-bit code.
  m_bitShift = 0;
  m_gain = GAIN_ONE;
  m_dataRate = RATE_ADS1115_860SPS;
  onboard_adc_init();
  // Only the stick converter (ADDR = GND, 0x48) is fitted.
  s_ads_present =
      i2c_master_probe(ads_i2c_bus_handle, i2c_dev_conf[0].device_address, 50) == ESP_OK;
  if (s_ads_present) {
    ESP_ERROR_CHECK(i2c_master_bus_add_device(ads_i2c_bus_handle, &i2c_dev_conf[0], &ads[0]));
  } else {
    TRACE("ADS1115 not detected on I2C bus - sticks disabled");
  }
#else
  m_bitShift = 4;
  m_gain = GAIN_ONE; /* +/-4.096V range = Gain 1 */
  m_dataRate = RATE_ADS1015_1600SPS;

  // ADS1015 is radio-only hardware and is not fitted on the OSPTEK dev board.
  // Probe the bus first so we don't NACK-spam the ADC task on boards without
  // it; the real OpenX1 radio (both chips present) still works as before.
  s_ads_present =
      (i2c_master_probe(ads_i2c_bus_handle, i2c_dev_conf[0].device_address, 50) == ESP_OK) &&
      (i2c_master_probe(ads_i2c_bus_handle, i2c_dev_conf[1].device_address, 50) == ESP_OK);

  if (s_ads_present) {
    for (int i = 0; i < NUM_OF_ADS; i++) {
      ESP_ERROR_CHECK(i2c_master_bus_add_device(ads_i2c_bus_handle, &i2c_dev_conf[i], &ads[i]));
    }
  } else {
    TRACE("ADS1015 not detected on I2C bus - analog inputs disabled");
  }
#endif

  adcInit(&ads1015_hal_adc_driver);

#if defined(OPENX1_ADS1115_ONBOARD)
  // Always run: pots and VBAT come from the on-chip ADC even with no ADS1115.
  task_create(&taskIdADC, task_adc, "ADC task", taskADC_stack, TASKADC_STACK_SIZE, TASKADC_PRIO);
#else
  if (s_ads_present) {
    task_create(&taskIdADC, task_adc, "ADC task", taskADC_stack, TASKADC_STACK_SIZE, TASKADC_PRIO);
  }
#endif
}