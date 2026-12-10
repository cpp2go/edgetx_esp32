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
#include "i2c_driver.h"
#include "mcp23xxx.h"
#include "driver/gpio.h"

// S31 uses two AW9523B in place of the two MCP23017s. Pin numbers below stay
// the same, so the generated key/switch tables still match ShadowInput.
#if defined(CONFIG_IDF_TARGET_ESP32S31)
#define OPENX1_AW9523B 1
#define AW9523B_ADDR_0 0x58
#define AW9523B_ADDR_1 0x59
#define AW_REG_INPUT   0x00
#define AW_REG_OUTPUT  0x02
#define AW_REG_DIR     0x04
#define AW_REG_INT     0x06
#define AW_REG_CTL     0x11
#define AW_REG_LEDMODE 0x12
#define AW_CTL_P0_PP   0x10
#endif

#include "mcp_pins.h"
#include "mcp23017_keys.inc"

extern i2c_master_bus_handle_t gpioext_i2c_bus_handle;
static i2c_master_dev_handle_t mcp[2] = {NULL, NULL};

// Set once keysInit() has confirmed the MCP23017 expanders are actually on
// the bus (they are radio-only parts, absent on the OSPTEK dev board).
static bool mcp_available = false;

static uint32_t ShadowOutput = 0U;
static uint8_t *pShadowData = (uint8_t *)&ShadowOutput;
uint32_t ShadowInput = MCP23017_PULLUP;
static uint8_t *pShadowInput = (uint8_t *)&ShadowInput;

 #define ROTARY_ENCODER_POSITION() ((ShadowInput>>6) & 0x03)

void rotaryEncoderCheck(uint32_t result);

void pwrHoldInit()
{
#if defined(PWR_HOLD_GPIO)
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PWR_HOLD_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level((gpio_num_t)PWR_HOLD_GPIO, 1);
#endif
}

static void mcp_set_gpio(uint32_t pin, uint32_t level)
{
    if (!mcp_available) return;   // no GPIO expander on the bus

    if (0 == level)
    {
        ShadowOutput &= ~(1U << pin);
    }
    else
    {
        ShadowOutput |= (1U << pin);
    }
    uint32_t port = MCP_PORT(pin);
#if defined(OPENX1_AW9523B)
    // Output latch is 0x02 (P0) / 0x03 (P1). 1 = input in the direction reg.
    uint8_t reg = AW_REG_OUTPUT + (port & 1);
#else
    uint8_t reg = MCP_REG_ADDR(MCP23XXX_GPIO, port);
#endif

    esp_err_t ret = i2c_register_write_byte(MCP_HANDLE(port), reg, pShadowData[port]);
    if (ret != ESP_OK) {
        TRACE_ERROR("mcp_set_gpio pin=%d err=%d", (int)pin, (int)ret);
    }
}

void pollKeys()
{
}

uint32_t readKeys()
{
    uint32_t result = 0;

    if (!mcp_available) return 0;   // no keys without the MCP23017s

    for (int i = 0; i < 4; i++) {
#if defined(OPENX1_AW9523B)
        uint8_t reg = AW_REG_INPUT + (i & 1);
#else
        uint8_t reg = MCP_REG_ADDR(MCP23XXX_GPIO, i);
#endif
        esp_err_t ret = i2c_register_read(MCP_HANDLE(i), reg, &pShadowInput[i], 1);
        if (ret != ESP_OK) {
            TRACE_ERROR("readKeys I2C[%d] err=%d", i, (int)ret);
            // Keep previous ShadowInput byte; recover on next poll
        }
    }

    for (int i = 0; i < sizeof(key_mapping)/sizeof(key_mapping[0]); i++) {
        if ((key_mapping[i].bit & ShadowInput) ^ key_mapping[i].xor_bit) {
            result |= key_mapping[i].key_code_bit;
        }
    }

    rotaryEncoderCheck(result);

    return result;
}

uint32_t readTrims()
{
    uint32_t result = 0;
    if (!mcp_available) return 0;   // no trim switches without the MCP23017s
    for (int i = 0; i < sizeof(trim_mapping)/sizeof(trim_mapping[0]); i++) {
        if ((trim_mapping[i].bit & ShadowInput) ^ trim_mapping[i].xor_bit) {
            result |= trim_mapping[i].key_code_bit;
        }
    }
    return result;
}


#if defined(OPENX1_AW9523B)
static esp_err_t aw_write(int chip, uint8_t reg, uint8_t val)
{
    return i2c_register_write_byte(mcp[chip], reg, val);
}

// dir bit 1 = input. Output latch is written before the pin becomes an output.
static esp_err_t aw_init_chip(int chip, uint8_t dir_p0, uint8_t dir_p1,
                              uint8_t out_p0, uint8_t out_p1)
{
    esp_err_t ret = aw_write(chip, AW_REG_CTL, AW_CTL_P0_PP);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_LEDMODE, 0xFF);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_LEDMODE + 1, 0xFF);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_INT, 0xFF);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_INT + 1, 0xFF);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_OUTPUT, out_p0);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_OUTPUT + 1, out_p1);
    if (ret != ESP_OK) return ret;
    ret = aw_write(chip, AW_REG_DIR, dir_p0);
    if (ret != ESP_OK) return ret;
    return aw_write(chip, AW_REG_DIR + 1, dir_p1);
}
#endif

void keysInit()
{
    pwrHoldInit();

    // Expanders are radio-only parts; they are not fitted on the OSPTEK dev
    // board. Probe before configuring so we don't NACK-spam the key and trim
    // scan for the whole session on boards without them.
#if defined(OPENX1_AW9523B)
    const uint8_t addr0 = AW9523B_ADDR_0;
    const uint8_t addr1 = AW9523B_ADDR_1;
#else
    const uint8_t addr0 = MCP23XXX_ADDR;
    const uint8_t addr1 = MCP23XXX_ADDR + 1;
#endif
    if (i2c_master_probe(gpioext_i2c_bus_handle, addr0, 50) != ESP_OK ||
        i2c_master_probe(gpioext_i2c_bus_handle, addr1, 50) != ESP_OK) {
#if defined(OPENX1_AW9523B)
        TRACE("AW9523B GPIO expanders not detected - keys/rotary disabled");
#else
        TRACE("MCP23017 GPIO expanders not detected - keys/rotary disabled");
#endif
        mcp_available = false;
        return;
    }
    mcp_available = true;

    i2c_device_config_t i2c_dev0_conf = {
        .device_address = addr0,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(gpioext_i2c_bus_handle, &i2c_dev0_conf, &mcp[0]));

    i2c_device_config_t i2c_dev1_conf = {
        .device_address = addr1,
        .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(gpioext_i2c_bus_handle, &i2c_dev1_conf, &mcp[1]));

#if !defined(OPENX1_AW9523B)
    // Pre-set PWR_EN bit so the GPIO write doesn't briefly kill power during init
    ShadowOutput |= (1U << MCP_PWR_EN);
#endif

    // Default the internal-module BOOT strap high (normal run); the firmware
    // update flow drives it low via INTERNAL_MODULE_BOOTCMD() when needed.
    ShadowOutput |= (1U << MCP_INTMOD_BOOT);

#if defined(OPENX1_AW9523B)
    // Chip 0 is all inputs. Chip 1 P1: outputs are LED, intmod 5V, BOOT,
    // extmod 5V (bits 0,2,3,4). VBUS and the power key stay inputs.
    esp_err_t ret = aw_init_chip(0, 0xFF, 0xFF, pShadowData[0], pShadowData[1]);
    if (ret == ESP_OK) {
        ret = aw_init_chip(1, 0xFF, 0xE2, pShadowData[2], pShadowData[3]);
    }
    if (ret != ESP_OK) {
        TRACE_ERROR("Error during AW9523B init");
    } else {
        TRACE("AW9523B initialized");
    }
#else
    esp_err_t ret  = ESP_OK;
    uint32_t pullup = MCP23017_PULLUP;
    uint32_t dir = MCP23017_DIR_REG;
    for (int i = 0; i < 4; i++) {
        if (ESP_OK == ret) {
            ret = i2c_register_write_byte(MCP_HANDLE(i), MCP_REG_ADDR(MCP23XXX_GPPU, i), ((uint8_t *)&pullup)[i]);
        }
        if (ESP_OK == ret) {
            ret = i2c_register_write_byte(MCP_HANDLE(i), MCP_REG_ADDR(MCP23XXX_GPPU, i), ((uint8_t *)&pullup)[i]); // TODO: for some reason need to set pull up twice?
        }
        if (ESP_OK == ret) {
            ret = i2c_register_write_byte(MCP_HANDLE(i), MCP_REG_ADDR(MCP23XXX_GPIO, i), pShadowData[i]);
        }
        if (ESP_OK == ret) {
            ret = i2c_register_write_byte(MCP_HANDLE(i), MCP_REG_ADDR(MCP23XXX_IODIR, i), ((uint8_t *)&dir)[i]);
        }
    }

    if (ESP_OK != ret) {
        TRACE_ERROR("Error during MCP23017 init");
    } else {
        TRACE("MCP23017 initialized, now hold 3V3 active and enable 5V");
        mcp_set_gpio(MCP_PWR_EN, 1);
        //mcp_set_gpio(MCP_5V_EN, 1);
    }
#endif
}

void INTERNAL_MODULE_ON(void) {
    mcp_set_gpio(MCP_INTMOD_5V_EN, 1);
}
void INTERNAL_MODULE_OFF(void) {
    mcp_set_gpio(MCP_INTMOD_5V_EN, 0);
}

// Internal-module boot strap (G1B3), driven independently of power so the
// firmware-update flow can assert it before set_pwr() powers the module up
// (see frsky_firmware_update.cpp: set_bootcmd(true); set_pwr(true); ...).
//   enable=1 -> hold module in serial bootloader/download mode (BOOT low)
//   enable=0 -> normal run (BOOT high)
void INTERNAL_MODULE_BOOTCMD(uint8_t enable) {
    mcp_set_gpio(MCP_INTMOD_BOOT, enable ? 0 : 1);
}

void EXTERNAL_MODULE_ON(void) {
    mcp_set_gpio(MCP_EXTMOD_5V_EN, 1);
}
void EXTERNAL_MODULE_OFF(void) {
    mcp_set_gpio(MCP_EXTMOD_5V_EN, 0);
}

void internal_protocol_led_on(bool on) {
    mcp_set_gpio(MCP_INTERNAL_PROTO_LED, on);
}

void pwrOff()
{
    TRACE("Power off");
    RTOS_WAIT_MS(200);
#if defined(PWR_HOLD_GPIO)
    gpio_set_level((gpio_num_t)PWR_HOLD_GPIO, 0);
#else
    //mcp_set_gpio(MCP_5V_EN, 0);
    //mcp_set_gpio(MCP_PWR_EN, 0);
#endif
    while (1) RTOS_WAIT_MS(20); // should never return
}

bool pwrPressed()
{
  return (0 != (ShadowInput & MCP_PWR_SW_DET));
}

bool pwrOffPressed() {
    return !pwrPressed(); // Muffin uses switch for power    
}

#if defined(ROTARY_ENCODER_NAVIGATION)

#define ROTARY_ENCODER_GRANULARITY 2

// Value increment for each state transition of the RE pins
#if defined(ROTARY_ENCODER_INVERTED)
  static int8_t reInc[4][4] = {
    // Prev = 0
    {  0, -1,  1, -2 },
    // Prev = 1
    {  1,  0,  0, -1 },
    // Prev = 2
    { -1,  0,  0,  1 },
    // Prev = 3
    {  2,  1, -1,  0 },
  };
#else
  static int8_t reInc[4][4] = {
    // Prev = 0
    {  0,  1, -1,  2 },
    // Prev = 1
    { -1,  0,  0,  1 },
    // Prev = 2
    {  1,  0,  0, -1 },
    // Prev = 3
    { -2, -1,  1,  0 },
  };
#endif

volatile rotenc_t rotencValue = 0;
volatile uint32_t rotencDt = 0;
static uint8_t lastPins = 0;
int8_t reChgPos = 0;
// Used on start to ignore movement until encoder position on detent
bool skipUntilDetent = false;

#if ROTARY_ENCODER_GRANULARITY == 2
  #define ON_DETENT(p) ((p == 3) || (p == 0))
#elif ROTARY_ENCODER_GRANULARITY == 4
  #define ON_DETENT(p) (p == 3)
#endif

rotenc_t rotaryEncoderGetValue()
{
  return rotencValue;
}

void rotaryEncoderCheck(uint32_t result)
{
    //uint8_t pinValA = ((ShadowInput & MCP_ROTARY_A_DET)^MCP_ROTARY_A_DET);
    //uint8_t pinValB = ((ShadowInput & MCP_ROTARY_B_DET)^MCP_ROTARY_B_DET);
	//uint8_t pins = (pinValA << 1) | pinValB;
    uint8_t pins = ROTARY_ENCODER_POSITION();
    if (pins == lastPins)
    {
        return ;
    }
    // Handle case where radio started with encoder not on detent position
    if (skipUntilDetent) 
    {
        if (ON_DETENT(pins)) 
        {
            lastPins = pins;
            skipUntilDetent = false;
        }
        return;
    }

    // Get increment value for pin state transition
    int inc = reInc[lastPins][pins];

#if !defined(BOOT)
    if (g_eeGeneral.rotEncMode == ROTARY_ENCODER_MODE_INVERT_BOTH)
    {
        inc = -inc;
    }
#endif

    // Update position change between detents
    reChgPos += inc;

    // Update reported value on full detent change
    if (reChgPos >= ROTARY_ENCODER_GRANULARITY) 
    {
        // If ENTER pressed - ignore scrolling
        if ((result & (1 << KEY_ENTER)) == 0) 
        {
            rotencValue += 1;
        }
        reChgPos -= ROTARY_ENCODER_GRANULARITY;
    } 
    else if (reChgPos <= -ROTARY_ENCODER_GRANULARITY) 
    {
        // If ENTER pressed - ignore scrolling
        if ((result & (1 << KEY_ENTER)) == 0) 
        {
            rotencValue -= 1;
        }
        reChgPos += ROTARY_ENCODER_GRANULARITY;
    }

    lastPins = pins;

#if !defined(BOOT) && defined(COLORLCD)
  static uint32_t last_tick = 0;
  static rotenc_t last_value = 0;

  rotenc_t value = rotencValue;
  rotenc_t diff = (value - last_value);

  if (diff != 0) 
  {
    uint32_t now = timersGetMsTick();
    uint32_t dt = now - last_tick;
    // pre-compute accumulated dt (dx/dt is done later in LVGL driver)
    rotencDt += dt;
    last_tick = now;
    last_value = value;
  }
#endif

    TRACE("Rotary==== %d %d", pins, rotencValue);
}

void rotaryEncoderInit()
{
   // Get initial position
  lastPins = ROTARY_ENCODER_POSITION();
  skipUntilDetent = !ON_DETENT(lastPins);

}

#endif