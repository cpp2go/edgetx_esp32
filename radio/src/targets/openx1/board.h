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

#ifndef _BOARD_H_
#define _BOARD_H_

#include "board_common.h"

#define auxSerialGetPort(port_nr) nullptr

//++++++++++++++++++++++++++++++++++++++++++++++++++++TODO-OPENX1

#define BACKLIGHT_LEVEL_MAX     100
#define BACKLIGHT_LEVEL_MIN     10

#define MB                              *1024*1024
#define LUA_MEM_EXTRA_MAX               (2 MB)    // max allowed memory usage for Lua bitmaps (in bytes)
#define LUA_MEM_MAX                     (6 MB)    // max allowed memory usage for complete Lua  (in bytes), 0 means unlimited

// Board driver
void boardInit();
void boardOff();

// TODO-OpenX1 cleanup
#define TRAINER_PPM_OUT_TASK_CORE 0
#define MIXER_TASK_CORE 0
#define PULSES_TASK_CORE 0
#define MENU_TASK_CORE 1
#define AUDIO_TASK_CORE 1

/*
From Kconfig
  LCD D0 - D7: 10, 11, 12, 13, 14, 21, 47, 48
  LCD CS    3
  LCD DC/RS 46
  LCD WR    9
  LCD LED   45

#define I2C_SCL 40
#define I2C_SDA 39

//  MOSI -1
//  MISO -1
//  RESET -1
//  SCLK -1

//  TOUCH CS -1
//  TOUCH INT 38

SPEAK_DATA  16
SPEAK_BCLK  17
SPEAK_LRCLK 18

SD_MISO 4
SD_SCK  5
SD_MOSI 6
SD_CS   7
*/

/* ---- OSPTEK ESP32-P4C5 module dev board (V1.3) pin mapping ----
 *
 * The openx1 firmware is being brought up on the OSPTEK ESP32-P4C5 dev
 * board (see osptek/esp32-p4c5-module-dev-board). Its I2C/peripheral layout
 * follows the ESP32-P4-Function-EV-Board that OSPTEK's demos are based on:
 *
 *   I2C0  : SDA = GPIO7, SCL = GPIO8  (ST7123 touch + ES8311 codec share it)
 *   Audio : MCLK = GPIO13, BCLK = GPIO12, LRCLK = GPIO10, DOUT = GPIO9,
 *           (mic) DIN = GPIO11, PA enable = GPIO53
 *   SD    : SDMMC slot0 4-bit (CLK=43 CMD=44 D0=39 D1=40 D2=41 D3=42)
 *   BL    : DSI backlight enable = GPIO20
 *   Display / Touch : MIPI-DSI dedicated pins; ST7123 on I2C0 above
 */

// ---------------------------------------------------------------------------
// Physical GPIO pin assignments (chip-specific)
//
// The openx1 firmware can be built for three SoCs, selected by the IDF target
// (`idf.py set-target <chip>`; see esp32_build/README.md):
//   - ESP32-P4   : OSPTEK P4C5 dev board (MIPI-DSI display, ES8311 codec,
//                  SDMMC TF slot).  This is the default / bring-up target.
//   - ESP32-S31  : native I80 16-bit parallel LCD, plain I2S DAC, TF card on
//                  SDIO (SDMMC 4-bit).
//   - ESP32-S3   : legacy openx1 board (I80 8-bit LCD, SPI-mode SD card).
// Peripheral instance numbers (I2C/SPI/UART ports) are shared and defined once
// after the per-chip pin blocks.
// ---------------------------------------------------------------------------
#if CONFIG_IDF_TARGET_ESP32P4

#define I2C_0_SCL GPIO_NUM_8
#define I2C_0_SDA GPIO_NUM_7

#define BACKLITE_PIN GPIO_NUM_20

#define FLYSKY_UART_RX_PIN GPIO_NUM_41  // GIMBLE_TX
#define FLYSKY_UART_TX_PIN GPIO_NUM_42  // GIMBLE_RX

#define INTMOD_ESP_UART_TX GPIO_NUM_2 // INTMOD_RX
#define INTMOD_ESP_UART_RX GPIO_NUM_1 // INTMOD_TX

#define EXTMOD_UART_TX GPIO_NUM_15  // EXTMOD_RX
#define EXTMOD_UART_RX GPIO_NUM_8   // EXTMOD_TX

// Single-wire S.Port, same role as PA01 USART1 on PB14. Half duplex, inverted
// inside the UART, not the two-wire external-module port above.
// GPIO21 is unused by the dev-board peripherals in this file. It is also
// ADC1_CH5; it is not used as an ADC input.
#define SPORT_UART_PIN GPIO_NUM_21

// SD card on the OSPTEK board TF slot: SDMMC slot 0, 4-bit mode.
#define SD_SDMMC_HOST 1
#define SDMMC_CLK  GPIO_NUM_43
#define SDMMC_CMD  GPIO_NUM_44
#define SDMMC_D0   GPIO_NUM_39
#define SDMMC_D1   GPIO_NUM_40
#define SDMMC_D2   GPIO_NUM_41
#define SDMMC_D3   GPIO_NUM_42

// Audio I2S / ES8311 codec (see sound driver in targets/common/esp32)
#define I2S_MCLK  GPIO_NUM_13
#define I2S_BCLK  GPIO_NUM_12
#define I2S_LRCLK GPIO_NUM_10
#define I2S_DOUT  GPIO_NUM_9
#define I2S_DIN   GPIO_NUM_11
#define I2S_AMP_EN_GPIO GPIO_NUM_53

// On-chip ADC1 for the slow analog inputs. The four sticks stay on one
// ADS1115. ADC1 is GPIO16-23; GPIO20 is the backlight, so it is not used.
// 12 dB attenuation reads about 0-3.3 V, so the potentiometers can be wired
// directly. The 1S pack is still above that and uses the same divider as S31.
#define ADC_POT1_GPIO       GPIO_NUM_16  // ADC1_CH0  potentiometer 1
#define ADC_POT2_GPIO       GPIO_NUM_17  // ADC1_CH1  potentiometer 2
#define ADC_VBAT_GPIO       GPIO_NUM_18  // ADC1_CH2  1S pack after divider

// Bring-up: enable the ES8311 ADC (MEMS mic) capture self-test. After boot it
// logs per-channel peak/RMS every second for ~20 s so the mic can be verified.
#define OPENX1_MIC_SELFTEST

#elif CONFIG_IDF_TARGET_ESP32S31

// ESP32-S31 openx1 board: 16-bit parallel (I80) LCD, TF card on SDIO (SDMMC,
// 4-bit), plain I2S DAC (no ES8311 codec).
//
// Pin assignments taken from the ESP32-S31NRV32 (U16) schematic. Net names are
// from the MCU's point of view (xxx_TX = MCU transmit).
//
// LCD (16-bit I80), configured in sdkconfig.defaults.esp32s31:
//   D6..D0 = GPIO5..11, LED_ON=GPIO12, WR=GPIO13, RS(DC)=GPIO14, CS=GPIO15
//   D7=MTMS(GPIO57) D8=MTDI(GPIO56) D9=MTCK(GPIO55) D10=MTDO(GPIO54)
//   D11=GPIO53 D12=GPIO52 D13=GPIO51 D14=GPIO50 D15=GPIO49
// Left edge, top to bottom, matches the FPC left to right:
//   TOUCH_INT, D15..D7. Bottom edge continues D6..D0, then LED_ON, WR, RS, CS.
// TF card: SDIO pads are GPIO20-25 (DATA0, DATA1, DATA2, DATA3, CLK, CMD).
// The SDMMC host claims them; they are not free GPIO. Flash is GPIO26-32,
// USB D-/D+ are GPIO33-34.
// NOTE: GPIO54..57 for the MTDO/MTCK/MTDI/MTMS pads are inferred from the pin
// order (GPIO53 and GPIO58 bound them) - confirm against the S31 datasheet.
#define TOUCH_IRQ           GPIO_NUM_48  // TOUCH_INT, left edge top pad
#define I2C_0_SCL           GPIO_NUM_0   // SCL (XTAL_32K_N pad)
#define I2C_0_SDA           GPIO_NUM_1   // SDA (XTAL_32K_P pad)
#define BACKLITE_PIN        GPIO_NUM_12  // LED_ON
#define FLYSKY_UART_RX_PIN  GPIO_NUM_46  // GIMBAL_RX
#define FLYSKY_UART_TX_PIN  GPIO_NUM_47  // GIMBAL_TX
// Right edge, the pads that were LCD_D10..D7, top to bottom toward INTMOD/EXTMOD.
#define INTMOD_ESP_UART_TX  GPIO_NUM_19  // INTMOD_TX, was LCD_D10
#define INTMOD_ESP_UART_RX  GPIO_NUM_18  // INTMOD_RX, was LCD_D9
#define EXTMOD_UART_TX      GPIO_NUM_17  // EXTMOD_TX, was LCD_D8
#define EXTMOD_UART_RX      GPIO_NUM_16  // EXTMOD_RX, was LCD_D7

// Single-wire S.Port, same role as PA01 USART1 on PB14. Half duplex, inverted
// inside the UART. GPIO35 is a free digital pad: SDIO is 20-25, flash is
// 26-32, USB is 33-34, strapping is 36-40 and 60-61, console UART0 is 58-59.
#define SPORT_UART_PIN      GPIO_NUM_35

// Power hold. The 3.3 V rail has to stay latched before I2C starts, so this
// stays on the SoC. GPIO44 is the only free pad that is not a boot strap.
#define PWR_HOLD_GPIO       GPIO_NUM_44

// Haptic, same drive as PA01: 10 kHz PWM, duty 0-100% from haptic strength.
// GPIO38 is an ordinary GPIO. High turns the motor on (NPN / N-MOSFET).
#define HAPTIC_GPIO         GPIO_NUM_38
#define HAPTIC
#define HAPTIC_PWM

// WS2812, GRB, 900 ns/bit, refreshed every 50 ms, same timing as PA01.
// GPIO39. All 14 LEDs are decorative; this board has no function-switch LEDs.
#define LED_STRIP_GPIO              GPIO_NUM_39
#define LED_STRIP_LENGTH            14
#define BLING_LED_STRIP_START       0
#define BLING_LED_STRIP_LENGTH      14
#define LED_STRIP_REFRESH_PERIOD    50
#define RGB_LEDS

// Two AW9523B, direct (no matrix), same I2C bus as the ADS1115.
// Every input needs an external pull-up; the AW9523B has none.
// Chip 0, AD1=0 AD0=0, address 0x58:
//   P0.0-P0.5  MODEL SYS TELE PAGE EXIT ENTER
//   P0.6 P0.7  encoder A / B
//   P1.0-P1.7  trims RHR RHL RVD RVU LHR LHL LVD LVU
// Chip 1, AD1=0 AD0=1, address 0x59:
//   P0.0-P0.7  SA SB SC_L SC_H SD_L SD_H SE SF
//   P1.0 LED, P1.2 intmod 5V, P1.3 intmod BOOT, P1.4 extmod 5V,
//   P1.5 VBUS, P1.7 power key. P1.1 and P1.6 are spare.

// TF card on SDIO: SDMMC slot 0, 4-bit mode (GPIO20-25).
#define SD_SDMMC_HOST       1

// Audio: plain I2S to the amplifier (3-wire, no codec / MCLK / mic)
#define I2S_DOUT            GPIO_NUM_2   // SPK_DIN
#define I2S_BCLK            GPIO_NUM_3   // SPK_BCLK
#define I2S_LRCLK           GPIO_NUM_4   // SPK_LRCLK

// On-chip ADC1 for the slow analog inputs. The four sticks stay on one
// ADS1115. These pins are the only ADC pads not taken by the LCD or UARTs.
// Each input must be divided to stay inside about -2 V..+2 V (0 dB only).
// GPIO42 is the N side of a differential pair; the driver flips it.
// GPIO44 is the power-hold output, not an ADC input.
#define ADC_POT1_GPIO       GPIO_NUM_43  // ADC1_CH0_P  potentiometer 1
#define ADC_POT2_GPIO       GPIO_NUM_45  // ADC1_CH1_P  potentiometer 2
#define ADC_VBAT_GPIO       GPIO_NUM_42  // ADC1_CH0_N  1S pack after divider

#else  // ESP32-S3: legacy openx1 board layout (8-bit LCD, SPI-mode SD)

#define TOUCH_IRQ           GPIO_NUM_38
#define I2C_0_SCL           GPIO_NUM_40
#define I2C_0_SDA           GPIO_NUM_39
#define BACKLITE_PIN        GPIO_NUM_45
#define FLYSKY_UART_RX_PIN  GPIO_NUM_41  // GIMBLE_RX
#define FLYSKY_UART_TX_PIN  GPIO_NUM_42  // GIMBLE_TX
#define INTMOD_ESP_UART_TX  GPIO_NUM_2   // INTMOD_TX
#define INTMOD_ESP_UART_RX  GPIO_NUM_1   // INTMOD_RX
#define EXTMOD_UART_TX      GPIO_NUM_15  // EXTMOD_TX
#define EXTMOD_UART_RX      GPIO_NUM_8   // EXTMOD_RX

// SD card in SPI mode on a dedicated SPI host
#define SDSPI_CLK           GPIO_NUM_5
#define SDSPI_MOSI          GPIO_NUM_6
#define SDSPI_MISO          GPIO_NUM_4
#define SDCARD_CS_GPIO      GPIO_NUM_7
#define SD_DEDICATED_SPI
#define SD_SPI_HOST         SPI2_HOST

// Audio: plain I2S to the amplifier (3-wire, no codec / MCLK / mic)
#define I2S_DOUT            GPIO_NUM_16
#define I2S_BCLK            GPIO_NUM_17
#define I2S_LRCLK           GPIO_NUM_18

#endif  // chip-specific pins

// Peripheral instance numbers (identical on ESP32-P4 / S3 / S31)
#define I2C_MASTER_NUM I2C_NUM_0

#define USE_RMT -1
#if CONFIG_ESP_CONSOLE_UART_NUM == 0
#define FLYSKY_UART_PORT USE_RMT
#define EXTMOD_UART_PORT UART_NUM_1
#define INTMOD_UART_PORT UART_NUM_2
#else
#define FLYSKY_UART_PORT UART_NUM_0
#define EXTMOD_UART_PORT UART_NUM_1
#define INTMOD_UART_PORT UART_NUM_2
#endif

// Fourth HP UART. S3 only has three, so the legacy board keeps S.Port on the
// external-module UART. S31 has four, P4 has five.
#if defined(SPORT_UART_PIN)
#define SPORT_UART_PORT UART_NUM_3
#endif

// True stereo audio output (interleaved L/R). Enables the AUDIO_STEREO code
// paths in the shared audio pipeline (stereo AudioBuffers, L/R mixing) and the
// stereo I2S slot config - the ES8311 DAC only locks its clocks cleanly on
// standard 32-BCLK-per-WS stereo I2S frames (mono framing caused hiss on top
// of the audio while playing).
//
// Sample rate stays at the EdgeTX default (32000 Hz = 8.192 MHz MCLK) exactly
// as in the 2.12 branch reference; the ES8311 clock-coefficient registers in
// board.cpp are programmed for 32 kHz / 8.192 MHz. (A 24 kHz trial left those
// registers mismatched with the I2S clock and produced no audio.)
#define AUDIO_STEREO

// PCM is sent straight to the ES8311 over standard I2S, which is signed
// two's-complement 16-bit (silence = 0x0000). Without this override the
// shared audio pipeline falls back to AUDIO_SAMPLE_FMT_U16 (silence = 0x8000)
// on non-sim/non-AUDIO_SPI targets, so playback carried a full-scale DC
// offset on the DAC -> hiss/noise on top of the audio while playing (clean
// when idle, because nothing is sent and the amp/DAC are muted).
#define AUDIO_SAMPLE_FMT AUDIO_SAMPLE_FMT_S16

#define SOFT_PWR_CTRL
uint32_t pwrCheck();
void pwrHoldInit();
void pwrOn();
void pwrOff();
bool pwrPressed();
bool pwrOffPressed();
#define pwrForcePressed() false

void INTERNAL_MODULE_ON(void);
void INTERNAL_MODULE_OFF(void);
void INTERNAL_MODULE_BOOTCMD(uint8_t enable);
void EXTERNAL_MODULE_ON(void);
void EXTERNAL_MODULE_OFF(void);
void internal_protocol_led_on(bool on);

struct TouchState getInternalTouchState();
struct TouchState touchPanelRead();
bool touchPanelEventOccured();

#define BATTERY_WARN                  35 // 3.5V
#define BATTERY_MIN                   34 // 3.4V
#define BATTERY_MAX                   42 // 4.2V
#define BATTERY_TYPE_FIXED

void backlightInit();
#define BACKLIGHT_FORCED_ON 101
void backlightDisable();
#define BACKLIGHT_DISABLE()             backlightDisable()
void backlightEnable(uint8_t level);
#define BACKLIGHT_ENABLE()            backlightEnable(currentBacklightBright)
bool isBacklightEnabled();
void lcdFadeOut();

// Audio driver
void audioInit() ;
#if defined(OPENX1_MIC_SELFTEST)
void audioStartMicSelfTest();
#endif
#define VOLUME_LEVEL_MAX  23
#define VOLUME_LEVEL_DEF  12
#if !defined(SOFTWARE_VOLUME)
void setScaledVolume(uint8_t volume);
void setVolume(uint8_t volume);
int32_t getVolume();
#endif
void setSampleRate(uint32_t frequency);
void audioConsumeCurrentBuffer();

#define audioDisableIrq()               taskDISABLE_INTERRUPTS()
#define audioEnableIrq()                taskENABLE_INTERRUPTS()

#if defined(HAPTIC_PWM)
void hapticInit();
void hapticDone();
void hapticOff();
void hapticOn(uint32_t pwmPercent);
#else
#define hapticOff()
#define hapticOn()
#endif

#if defined(RGB_LEDS)
void rgbLedInit();
#endif

// Second serial port driver
#define DEBUG_BAUDRATE                  115200
#define LUA_DEFAULT_BAUDRATE            115200

void lcdRefresh();
bool touchPanelInit(void);

void lcdInit();
void lcdInitFinish();
void lcdOff();

void lcdSetInitalFrameBuffer(void* fbAddress);

#define lcdRefreshWait()

// Top LCD driver
void toplcdInit();
void toplcdRefresh();

#if defined(CROSSFIRE)
#define TELEMETRY_FIFO_SIZE             128
#else
#define TELEMETRY_FIFO_SIZE             64
#endif

#if defined(CONFIG_IDF_TARGET_ESP32S31) || defined(CONFIG_IDF_TARGET_ESP32P4)
// 1S pack (4.2 V). 15 kΩ top / 10 kΩ bottom: 4.2 V reads 1.68 V at the pin.
// S31 saturates near 2.0 V, so the divider is required there. P4 at 12 dB
// reaches about 3.3 V; the same divider still applies.
// Change these two values if the divider resistors differ.
#define VBAT_DIV_R1 15000
#define VBAT_DIV_R2 10000
#else
#define BATT_SCALE 1251
#define BATTERY_DIVIDER 320384
#endif
#define VOLTAGE_DROP 0

#define SLAVE_MODE()                    (g_model.trainerData.mode == TRAINER_MODE_SLAVE)

// WiFi
#ifndef ESPNOW_ETH_ALEN
#define ESPNOW_ETH_ALEN 6
#endif

void initWiFi();
void startWiFi( char *ssid_zchar, char *passwd_zchar, char* ftppass_zchar);
void stopWiFi();
const char* getWiFiStatus();
bool isWiFiStarted(uint32_t expire);

void startWiFiESPNow();
void stopWiFiESPNow();
void init_espnow();
void disable_espnow();
void pause_espnow();
void resume_espnow();
void init_bind_espnow();
void stop_bind_espnow();
bool is_binding_espnow();
void DMAInit(void);
#if defined(ROTARY_ENCODER_NAVIGATION)
void rotaryEncoderInit();
#endif

#endif // _BOARD_H_
