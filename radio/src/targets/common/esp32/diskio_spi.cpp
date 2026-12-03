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
#include "diskio_spi.h"

#include "driver/gpio.h"
#include "soc/soc_caps.h"
#include "driver/sdmmc_host.h"
#include "driver/sdmmc_defs.h"
#include "sdmmc_cmd.h"
#if !defined(SD_SDMMC_HOST)
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#endif

// Two SD card back-ends, selected by the target board.h:
//
//  * SD_SDMMC_HOST defined (ESP32-P4, OSPTEK P4C5 dev board): the TF slot is
//    wired to the SDMMC controller (slot 0, 4-bit) on the module's SD1 pads:
//      CLK = GPIO43, CMD = GPIO44, D0 = GPIO39, D1 = GPIO40, D2 = GPIO41,
//      D3 = GPIO42 (see SDMMC_* in the target board.h). Slot 0 uses the fixed
//      IO-MUX pin mapping, so no GPIOs need to be passed to the host driver.
//
//    The ESP32-S31 board likewise uses its dedicated SDIO pads (SDIO_DATA0..3,
//    SDIO_CLK, SDIO_CMD) in 4-bit mode on slot 0.
//
//  * otherwise (ESP32-S3): SD card in SPI mode (SDSPI_* pins).

static bool card_present = false;
static sdmmc_card_t sdcard;
static sdmmc_card_t* card = &sdcard;

#if defined(SD_SDMMC_HOST)

static bool sdmmc_host_initialized = false;
static sdmmc_host_t config = SDMMC_HOST_DEFAULT();

static DSTATUS sdcard_spi_initialize(BYTE lun)
{
    if (!card_present) {
        if (!sdmmc_host_initialized) {
            config.slot = SDMMC_HOST_SLOT_0;
            config.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

            sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
            slot_config.width = 4;
            slot_config.flags = 0;  // TF slot has its own pull-ups
            // ESP32-P4 has a single SDMMC host controller. On this board it is
            // already claimed by ESP-Hosted (the SDIO WiFi link, started from a
            // constructor that runs before app_main) using slot 1. Since
            // ESP-IDF >= 6.0 the controller can only be created once:
            //   - a second sdmmc_host_init() fails ("no available sd host
            //     controller"), and
            //   - sdmmc_host_deinit() would also tear down ESP-Hosted's slot 1
            //     + controller, crashing the WiFi transport later.
            // So only call sdmmc_host_init() when we are the first user, and
            // never deinit the host once another driver is sharing it.
            esp_err_t host_res = sdmmc_host_init();
            if (host_res == ESP_OK) {
                // No other user yet: we own the controller, add our slot.
                host_res = sdmmc_host_init_slot(SDMMC_HOST_SLOT_0, &slot_config);
                if (host_res != ESP_OK) {
                    sdmmc_host_deinit();
                }
            } else {
                // Controller already up (e.g. ESP-Hosted SDIO): register slot 0
                // on the shared host. Do not deinit it.
                host_res = sdmmc_host_init_slot(SDMMC_HOST_SLOT_0, &slot_config);
            }
            sdmmc_host_initialized = (host_res == ESP_OK);
        }

        if (sdmmc_host_initialized && 0 == sdmmc_card_init(&config, card)) {
            card_present = true;
        }
    }
    // Return STA_NODISK|STA_NOINIT when no card so f_mount returns FR_NOT_READY cleanly.
    return card_present ? 0 : (STA_NODISK | STA_NOINIT);
}

#else  // SPI-mode SD card (ESP32-S3)

static bool spi_bus_initialized = false;
static sdmmc_host_t config = SDSPI_HOST_DEFAULT();
static sdspi_dev_handle_t handle;
static sdspi_device_config_t dev_config = SDSPI_DEVICE_CONFIG_DEFAULT();

// SDSPI clock. SDSPI_HOST_DEFAULT() (SDMMC_FREQ_DEFAULT = 20 MHz) is what this
// board has always run at. SDMMC_FREQ_HIGHSPEED (40 MHz) passes card init but
// block reads then fail with CRC/timeout errors on this wiring, which shows up
// as an unreadable SD card. Only override SDCARD_SPI_FREQ_KHZ after proving a
// specific card/board combination is stable at high speed.
#ifndef SDCARD_SPI_FREQ_KHZ
#define SDCARD_SPI_FREQ_KHZ SDMMC_FREQ_DEFAULT
#endif

static bool sdcard_spi_try_init(int freq_khz)
{
    config.max_freq_khz = freq_khz;
    config.slot = handle;
    return sdmmc_card_init(&config, card) == 0;
}

static DSTATUS sdcard_spi_initialize(BYTE lun)
{
    if (!card_present) {
#ifdef SD_DEDICATED_SPI
        if (!spi_bus_initialized) {
            spi_bus_config_t bus_config = {};
            bus_config.mosi_io_num = SDSPI_MOSI;
            bus_config.miso_io_num = SDSPI_MISO;
            bus_config.sclk_io_num = SDSPI_CLK;
            bus_config.quadwp_io_num = -1;
            bus_config.quadhd_io_num = -1;
            // Allow multi-sector DMA bursts (default is often too small).
            bus_config.max_transfer_sz = 16 * 512;
            config.slot = SD_SPI_HOST;
            if (spi_bus_initialize((spi_host_device_t)config.slot, &bus_config, SPI_DMA_CH_AUTO) != ESP_OK) {
                return STA_NOINIT;
            }
            spi_bus_initialized = true;
        } else {
            // SPI bus already initialized; restore host slot id before reuse.
            config.slot = SD_SPI_HOST;
        }
#endif
        dev_config.host_id = (spi_host_device_t)config.slot;
        dev_config.gpio_cs = SDCARD_CS_GPIO;
        sdspi_host_init();
        if (sdspi_host_init_device(&dev_config, &handle) != ESP_OK) {
            sdspi_host_deinit();
            return STA_NODISK | STA_NOINIT;
        }

        if (sdcard_spi_try_init(SDCARD_SPI_FREQ_KHZ)) {
            card_present = true;
        } else {
            sdspi_host_remove_device(handle);
            sdspi_host_deinit();
        }
    }
    // Return STA_NODISK|STA_NOINIT when no card so f_mount returns FR_NOT_READY cleanly.
    return card_present ? 0 : (STA_NODISK | STA_NOINIT);
}

#endif  // SD_SDMMC_HOST

static DSTATUS sdcard_spi_status(BYTE lun)
{
    // STA_NOINIT (not STA_NODISK) so storageIsPresent() still returns true and
    // mount attempts are not suppressed when the card is simply absent.
    return card_present ? 0 : STA_NOINIT;
}

static DRESULT sdcard_spi_read(BYTE lun, BYTE * buff, DWORD sector, UINT count)
{
    // TRACE("disk_read %d %p %10d %d", lun, buff, sector, count);

    DRESULT state = RES_OK;
    if (0 != sdmmc_read_sectors(card, buff, sector, count)) {
        state = RES_ERROR;
    }

    return state;
}

static DRESULT sdcard_spi_write(BYTE lun, const BYTE* buff, DWORD sector, UINT count)
{
    // TRACE("disk_write %d %p %10d %d", lun, buff, sector, count);

    DRESULT res = RES_OK;
    if (0 != sdmmc_write_sectors(card, buff, sector, count)) {
        res = RES_ERROR;
    }
    return res;
}

static DRESULT sdcard_spi_ioctl(BYTE lun, BYTE ctrl, void *buff)
{
    assert(card);
    switch(ctrl) {
    case CTRL_SYNC:
        return RES_OK;
    case GET_SECTOR_COUNT:
        *((DWORD*) buff) = card->csd.capacity;
        return RES_OK;
    case GET_SECTOR_SIZE:
        *((WORD*) buff) = card->csd.sector_size;
        return RES_OK;
    case GET_BLOCK_SIZE:
        return RES_ERROR;
    }
    return RES_ERROR;
}

const diskio_driver_t sdcard_spi_driver = {
    .initialize = sdcard_spi_initialize,
    .status = sdcard_spi_status,
    .read = sdcard_spi_read,
    .write = sdcard_spi_write,
    .ioctl = sdcard_spi_ioctl,
};

sdmmc_card_t* sdcard_spi_get_card(void)
{
    return card_present ? card : NULL;
}

