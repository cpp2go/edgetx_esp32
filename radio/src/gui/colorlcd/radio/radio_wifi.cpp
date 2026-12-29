/*
 * Copyright (C) EdgeTX
 *
 * Based on code named
 *   opentx - https://github.com/opentx/opentx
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

#include "radio_wifi.h"
#include "edgetx.h"
#include "getset_helpers.h"
#include "static.h"
#include "toggleswitch.h"
#include "WiFi.h"

#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <string>

#define SET_DIRTY() storageDirty(EE_GENERAL)

static const lv_coord_t col_dsc[] = {LV_GRID_FR(1), LV_GRID_FR(2),
                                     LV_GRID_TEMPLATE_LAST};

static constexpr int WIFI_SCAN_MAX = 12;

static uint8_t wifi_en = 0;
static char wifi_status[STATUS_LEN];

static wifi_ap_record_t scan_results[WIFI_SCAN_MAX];
static volatile int scan_count = 0;
static volatile int scan_done_seq = 0;
static volatile bool scan_running = false;

static void wifiScanTask(void *arg)
{
  // Wait for the radio to come up (the hotspot is brought up first)
  for (int i = 0; i < 100 && wifiState != WIFI_CONNECTED; i++) {
    vTaskDelay(pdMS_TO_TICKS(50));
  }

  int count = wifi_scan_networks(scan_results, WIFI_SCAN_MAX);
  if (count < 0) count = 0;

  std::sort(scan_results, scan_results + count,
            [](const wifi_ap_record_t &a, const wifi_ap_record_t &b) {
              return a.rssi > b.rssi;
            });

  scan_count = count;
  scan_done_seq = scan_done_seq + 1;
  scan_running = false;
  vTaskDelete(nullptr);
}

RadioWiFiPage::RadioWiFiPage(const PageDef& pageDef)
  : PageGroupItem(pageDef)
{
}

void RadioWiFiPage::checkEvents()
{
  PageGroupItem::checkEvents();

  if (wifi_en != isWiFiStarted(500)) {
    if (wifi_en) {
      startWiFi(g_eeGeneral.wifi_ssid, g_eeGeneral.wifi_password, g_eeGeneral.ftppass);
    } else {
      stopWiFi();
    }
  }

  if (scan_running) {
    strncpy(wifi_status, "Scanning...", sizeof(wifi_status) - 1);
  } else {
    strncpy(wifi_status, getWiFiStatus(), sizeof(wifi_status) - 1);
  }
  wifi_status[sizeof(wifi_status) - 1] = 0;
  if (status) status->update();

  if (hotspot) {
    char buf[80];
    snprintf(buf, sizeof(buf), "%s  http://192.168.4.1", wifi_get_ap_ssid());
    if (hotspot->getText() != buf) hotspot->setText(buf);
  }

  if (scanBox && scan_done_seq != shownScanSeq) {
    shownScanSeq = scan_done_seq;
    scanBox->clear();

    bool any = false;
    for (int i = 0; i < scan_count; i++) {
      char name[33];
      memcpy(name, scan_results[i].ssid, sizeof(name));
      name[32] = 0;
      if (name[0] == 0) continue;

      char label[64];
      snprintf(label, sizeof(label), "%s  (%d dBm%s)", name,
               scan_results[i].rssi,
               scan_results[i].authmode == WIFI_AUTH_OPEN ? ", open" : "");

      std::string ssid(name);
      new TextButton(scanBox, {0, 0, LV_PCT(100), EdgeTxStyles::UI_ELEMENT_HEIGHT},
                     label, [=]() {
                       strncpy(g_eeGeneral.wifi_ssid, ssid.c_str(),
                               sizeof(g_eeGeneral.wifi_ssid) - 1);
                       g_eeGeneral.wifi_ssid[sizeof(g_eeGeneral.wifi_ssid) - 1] = 0;
                       SET_DIRTY();
                       if (ssidEdit) ssidEdit->update();
                       // ask for the password of the selected network
                       if (passEdit) passEdit->onClicked();
                       return 0;
                     });
      any = true;
    }

    if (!any) {
      new StaticText(scanBox, {0, 0, LV_PCT(100), LV_SIZE_CONTENT},
                     "No networks found", COLOR_THEME_PRIMARY1_INDEX, 0);
    }
  }
}

void RadioWiFiPage::build(Window * window)
{
  window->setFlexLayout();
  FlexGridLayout grid(col_dsc, PAD_TINY);
  lv_obj_set_style_pad_all(window->getLvObj(), lv_dpx(8), 0);
  window->padBottom(PAD_LARGE);

  strcpy(wifi_status, getWiFiStatus());

  auto line = window->newLine(grid);
  new StaticText(line, rect_t{}, "Hotspot", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  hotspot = new StaticText(line, rect_t{}, "", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);

  line = window->newLine(grid);
  new StaticText(line, rect_t{}, "WiFi ON", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  auto box = new Window(line, rect_t{});
  box->setFlexLayout(LV_FLEX_FLOW_ROW, lv_dpx(8));
  lv_obj_set_style_grid_cell_x_align(box->getLvObj(), LV_GRID_ALIGN_STRETCH, 0);
  lv_obj_set_style_flex_cross_place(box->getLvObj(), LV_FLEX_ALIGN_CENTER, 0);
  new ToggleSwitch(box, rect_t{}, GET_SET_DEFAULT(wifi_en));

  line = window->newLine(grid);
  new StaticText(line, rect_t{}, "Status", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  status = new RadioTextEdit(line, rect_t{}, wifi_status, sizeof(wifi_status));

  line = window->newLine(grid);
  new StaticText(line, rect_t{}, "SSID", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  ssidEdit = new RadioTextEdit(line, rect_t{}, g_eeGeneral.wifi_ssid,
                               sizeof(g_eeGeneral.wifi_ssid));

  line = window->newLine(grid);
  new StaticText(line, rect_t{}, "Password", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  passEdit = new RadioTextEdit(line, rect_t{}, g_eeGeneral.wifi_password,
                               sizeof(g_eeGeneral.wifi_password));

  line = window->newLine(grid);
  new StaticText(line, rect_t{}, "", COLOR_THEME_PRIMARY1_INDEX, COLOR_THEME_PRIMARY1);
  auto btnBox = new Window(line, rect_t{});
  btnBox->setFlexLayout(LV_FLEX_FLOW_ROW, lv_dpx(8));
  lv_obj_set_style_grid_cell_x_align(btnBox->getLvObj(), LV_GRID_ALIGN_STRETCH, 0);
  lv_obj_set_style_flex_cross_place(btnBox->getLvObj(), LV_FLEX_ALIGN_CENTER, 0);

  new TextButton(btnBox, {0, 0, 140, EdgeTxStyles::UI_ELEMENT_HEIGHT}, "Scan", [=]() {
    if (!wifi_en) wifi_en = 1;
    if (!scan_running) {
      scan_running = true;
      if (xTaskCreate(wifiScanTask, "wifi_scan", 4096, nullptr,
                      tskIDLE_PRIORITY + 1, nullptr) != pdPASS) {
        scan_running = false;
      }
    }
    return 0;
  });

  new TextButton(btnBox, {0, 0, 140, EdgeTxStyles::UI_ELEMENT_HEIGHT}, "Connect", [=]() {
    if (!wifi_en) {
      // WiFi starts with the selected SSID/password
      wifi_en = 1;
    } else if (wifiState == WIFI_CONNECTED) {
      wifi_connect_sta(g_eeGeneral.wifi_ssid, g_eeGeneral.wifi_password);
    }
    return 0;
  });

  scanBox = new Window(window, rect_t{0, 0, LV_PCT(100), 0});
  scanBox->setFlexLayout(LV_FLEX_FLOW_COLUMN, PAD_TINY);
  shownScanSeq = scan_done_seq;
}
