Use ESP-IDF to build EdgeTX to run on the openx1 board
(ESP32-P4, ESP32-S31 or ESP32-S3).

Build environment:
This source tree builds with ESP-IDF 6.0.1 (ESP32-P4 / ESP32-S3).
ESP32-S31 additionally needs an ESP-IDF release that lists `esp32s31` as a
supported target (v6.0.1 only contains a partial S31 HAL).

Select the target chip (run from this directory, `radio/src/targets/openx1/esp32_build`):

- ESP32-P4 (OSPTEK P4C5 dev board, MIPI-DSI + ES8311 + SDMMC):
  `idf.py set-target esp32p4`
- ESP32-S31 (16-bit I80 LCD, I2S DAC, TF card on SDIO):
  `idf.py set-target esp32s31`
- ESP32-S3 (legacy board: 8-bit I80 LCD, SPI-mode SD):
  `idf.py set-target esp32s3`

Per-target configuration is taken from `sdkconfig.defaults` (common) plus
`sdkconfig.defaults.<target>` (`esp32p4`, `esp32s3`, `esp32s31`). Raw GPIO
numbers are selected per IDF target in `radio/src/targets/openx1/board.h`
(`CONFIG_IDF_TARGET_ESP32P4` / `CONFIG_IDF_TARGET_ESP32S31` / S3 default).

ESP32-S31 notes:
- Pins in `board.h` and the LCD pins in `sdkconfig.defaults.esp32s31` come from
  the ESP32-S31NRV32 board schematic. LCD D11..D14 use the MTMS/MTDI/MTCK/MTDO
  pads, whose GPIO numbers (57/56/55/54) were inferred from the pin order -
  confirm against the S31 datasheet. The PSRAM options are still TODO.
- S31 uses the TF card over SDIO (SDMMC slot 0, 4-bit, dedicated SDIO pads),
  plain I2S audio (no ES8311) and a 16-bit parallel I80 LCD
  (`CONFIG_LV_TFT_MCU_BUS_WIDTH_16`, `CONFIG_LV_TFT_MCU_DATA0..15`).

Note: `idf.py set-target` regenerates `sdkconfig`. Do not commit a `sdkconfig`
generated for a different chip than the one already committed.

Build:
`idf.py build`

Flash and monitor:
`idf.py -p <PORT> flash monitor`

WiFi / web update:
- Radio -> WiFi tab in the color LCD UI. Turning `WiFi ON` starts an open
  hotspot `OpenX1-<last4 of MAC>` (IP `192.168.4.1`, see the `Hotspot` row);
  connect a phone/PC to it and open `http://192.168.4.1/`.
- The web page shows chip/flash/PSRAM/firmware/partition info and accepts a
  firmware `.bin` drag-and-drop. The image is validated and written to the
  inactive OTA slot, then the radio reboots into it.
- `Scan` scans nearby networks and lists them; picking one fills the SSID and
  asks for the password, `Connect` joins it on top of the hotspot (APSTA), so
  the device is still reachable at `192.168.4.1` or via the router IP shown in
  `Status`.
- FTP (`edgetx` / `ftppass`, port 21) and HTTP (port 80) both run while the
  WiFi page is open. Leaving the page stops WiFi after ~500 ms.
- The partition table (`partitions.csv`) has two 4 MB OTA slots
  (`ota_0` @0x20000, `ota_1` @0x420000) plus `otadata`; this needs one full
  USB/UART flash (include `ota_data_initial.bin`). After that, updates can be
  done from the web page.

System diagram:
![alt text](system_diagram.png)
