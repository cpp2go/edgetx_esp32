/*
 * Copyright (C) EdgeTX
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

// Small HTTP server for the WiFi page: shows hardware/firmware info and
// accepts a firmware .bin upload that is written to the inactive OTA slot.

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_app_desc.h"
#include "esp_idf_version.h"
#include "esp_ota_ops.h"
#include "esp_http_server.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "WiFi.h"

#ifndef FLAVOUR
#define FLAVOUR "unknown"
#endif

static const char *TAG = "web";
static httpd_handle_t s_httpd = nullptr;

static const char PAGE_HEAD[] =
    "<!doctype html><html><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>OpenX1</title><style>"
    "body{font-family:system-ui,sans-serif;background:#141414;color:#eee;"
    "margin:16px;max-width:640px}"
    "h2{margin:0 0 8px}h3{margin:20px 0 8px}"
    "table{border-collapse:collapse;width:100%}"
    "td{padding:5px 8px;border-bottom:1px solid #333;font-size:14px}"
    "td:first-child{color:#9e9e9e;width:42%}"
    "#drop{border:2px dashed #4caf50;border-radius:8px;padding:28px;"
    "text-align:center;color:#4caf50;cursor:pointer}"
    "#drop.over{background:#1b3a1f}"
    "progress{width:100%;height:16px;margin-top:8px}"
    "#msg{margin-top:8px;white-space:pre-wrap}"
    "</style></head><body><h2>OpenX1</h2><table>";

static const char PAGE_TAIL[] =
    "</table><h3>Firmware update</h3>"
    "<div id=\"drop\">Drop firmware .bin here or click to select"
    "<input id=\"file\" type=\"file\" accept=\".bin\" hidden></div>"
    "<progress id=\"p\" max=\"100\" value=\"0\"></progress>"
    "<div id=\"msg\"></div><script>"
    "const drop=document.getElementById('drop'),file=document.getElementById('file'),"
    "p=document.getElementById('p'),msg=document.getElementById('msg');"
    "drop.onclick=()=>file.click();"
    "file.onchange=()=>{if(file.files[0])upload(file.files[0]);};"
    "['dragenter','dragover'].forEach(e=>drop.addEventListener(e,ev=>{"
    "ev.preventDefault();drop.classList.add('over');}));"
    "['dragleave','drop'].forEach(e=>drop.addEventListener(e,ev=>{"
    "ev.preventDefault();drop.classList.remove('over');}));"
    "drop.addEventListener('drop',ev=>{ev.preventDefault();"
    "const f=ev.dataTransfer.files[0];if(f)upload(f);});"
    "function upload(f){"
    "if(!f.name.endsWith('.bin')){msg.textContent='Please select a .bin firmware';return;}"
    "const x=new XMLHttpRequest();"
    "x.open('POST','/update');"
    "x.setRequestHeader('Content-Type','application/octet-stream');"
    "x.upload.onprogress=e=>{if(e.lengthComputable){"
    "p.value=e.loaded*100/e.total;"
    "msg.textContent='Uploading '+Math.round(e.loaded*100/e.total)+'%';}};"
    "x.onload=()=>{msg.textContent=x.responseText||('HTTP '+x.status);"
    "if(x.status==200){msg.textContent='Update OK, rebooting...';p.value=100;}};"
    "x.onerror=()=>{msg.textContent='Upload failed';};"
    "msg.textContent='Starting...';p.value=0;x.send(f);}"
    "</script></body></html>";

static const char *chip_name(esp_chip_model_t model)
{
    switch (model) {
        case CHIP_ESP32: return "ESP32";
        case CHIP_ESP32S2: return "ESP32-S2";
        case CHIP_ESP32S3: return "ESP32-S3";
        case CHIP_ESP32C3: return "ESP32-C3";
        case CHIP_ESP32C2: return "ESP32-C2";
        case CHIP_ESP32C6: return "ESP32-C6";
        case CHIP_ESP32H2: return "ESP32-H2";
        case CHIP_ESP32P4: return "ESP32-P4";
        case CHIP_ESP32C5: return "ESP32-C5";
        case CHIP_ESP32C61: return "ESP32-C61";
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 1, 0)
        case CHIP_ESP32S31: return "ESP32-S31";
#endif
        default: return "ESP32";
    }
}

static void send_info_row(httpd_req_t *req, const char *label, const char *fmt, ...)
{
    char row[256];
    int n = snprintf(row, sizeof(row), "<tr><td>%s</td><td>", label);
    if (n < 0 || n >= (int)sizeof(row)) return;

    va_list ap;
    va_start(ap, fmt);
    int m = vsnprintf(row + n, sizeof(row) - n, fmt, ap);
    va_end(ap);
    if (m < 0) return;

    n += m;
    if (n > (int)sizeof(row) - (int)sizeof("</td></tr>")) {
        n = sizeof(row) - sizeof("</td></tr>");
    }
    memcpy(row + n, "</td></tr>", sizeof("</td></tr>"));
    httpd_resp_send_chunk(req, row, HTTPD_RESP_USE_STRLEN);
}

static void send_hardware_info(httpd_req_t *req)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);

    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);

    uint32_t ip = network_hasip();
    uint32_t psram_total = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    uint32_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    int64_t uptime = esp_timer_get_time() / 1000000;

    send_info_row(req, "Board", "%s (%s)", FLAVOUR, CONFIG_IDF_TARGET);
    send_info_row(req, "Chip", "%s rev %d.%d, %d core(s)", chip_name(chip.model),
                  chip.revision / 100, chip.revision % 100, chip.cores);
    send_info_row(req, "Flash", "%u MB", (unsigned)(flash_size / (1024 * 1024)));
    if (psram_total) {
        send_info_row(req, "PSRAM", "%u MB (%u KB free)",
                      (unsigned)(psram_total / (1024 * 1024)),
                      (unsigned)(psram_free / 1024));
    } else {
        send_info_row(req, "PSRAM", "none");
    }
    send_info_row(req, "Firmware", "%s %s (%s %s)", app->project_name,
                  app->version, app->date, app->time);
    send_info_row(req, "ESP-IDF", "%s", esp_get_idf_version());
    send_info_row(req, "Hotspot", "%s", wifi_get_ap_ssid());
    send_info_row(req, "IP", "%u.%u.%u.%u", (unsigned)(ip & 0xff),
                  (unsigned)((ip >> 8) & 0xff), (unsigned)((ip >> 16) & 0xff),
                  (unsigned)((ip >> 24) & 0xff));
    send_info_row(req, "MAC", "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1],
                  mac[2], mac[3], mac[4], mac[5]);
    if (running) {
        send_info_row(req, "Running slot", "%s @0x%08x (%u KB)",
                      running->label, (unsigned)running->address,
                      (unsigned)(running->size / 1024));
    }
    if (next) {
        send_info_row(req, "Next OTA slot", "%s @0x%08x (%u KB)",
                      next->label, (unsigned)next->address,
                      (unsigned)(next->size / 1024));
    } else {
        send_info_row(req, "Next OTA slot", "none");
    }
    send_info_row(req, "Heap", "%u KB internal free",
                  (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024));
    send_info_row(req, "Uptime", "%lldh %lldm %llds",
                  (long long)(uptime / 3600), (long long)((uptime / 60) % 60),
                  (long long)(uptime % 60));
}

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_send_chunk(req, PAGE_HEAD, HTTPD_RESP_USE_STRLEN);
    send_hardware_info(req);
    httpd_resp_send_chunk(req, PAGE_TAIL, HTTPD_RESP_USE_STRLEN);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static void ack_and_reboot(void *)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "Restarting after OTA update");
    esp_restart();
}

static esp_err_t update_post_handler(httpd_req_t *req)
{
    if (req->content_len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty firmware body");
        return ESP_OK;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        ESP_LOGE(TAG, "No OTA partition available");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "No OTA partition - reflash partition table");
        return ESP_OK;
    }
    if ((size_t)req->content_len > part->size) {
        ESP_LOGE(TAG, "Firmware too large: %d > %u", req->content_len,
                 (unsigned)part->size);
        httpd_resp_send_err(req, HTTPD_413_CONTENT_TOO_LARGE,
                            "Firmware too large for OTA slot");
        return ESP_OK;
    }

    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(part, req->content_len, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            esp_err_to_name(err));
        return ESP_OK;
    }

    char *buf = (char *)malloc(4096);
    if (buf == NULL) {
        esp_ota_abort(handle);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "OTA upload to %s: %d bytes", part->label, req->content_len);

    size_t received = 0;
    bool header_checked = false;
    while (received < (size_t)req->content_len) {
        size_t want = (size_t)req->content_len - received;
        if (want > 4096) want = 4096;

        int r = httpd_req_recv(req, buf, want);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (r <= 0) {
            err = ESP_FAIL;
            break;
        }
        if (!header_checked) {
            header_checked = true;
            // Every ESP-IDF app image starts with the 0xE9 magic byte
            if ((uint8_t)buf[0] != 0xE9) {
                err = ESP_ERR_INVALID_ARG;
                break;
            }
        }
        err = esp_ota_write(handle, buf, r);
        if (err != ESP_OK) break;
        received += r;
    }
    free(buf);

    if (err == ESP_OK && received == (size_t)req->content_len) {
        err = esp_ota_end(handle);
        handle = 0;
        if (err == ESP_OK) err = esp_ota_set_boot_partition(part);
    } else {
        if (handle) esp_ota_abort(handle);
        if (err == ESP_OK) err = ESP_FAIL;
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "OTA image written to %s, rebooting", part->label);
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, "OK - update written, rebooting");
        xTaskCreate(ack_and_reboot, "ota_reboot", 2048, NULL,
                    tskIDLE_PRIORITY + 1, NULL);
    } else {
        ESP_LOGE(TAG, "OTA update failed: %s", esp_err_to_name(err));
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            esp_err_to_name(err));
    }
    return ESP_OK;
}

void web_server_start(void)
{
    if (s_httpd != NULL) return;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.max_uri_handlers = 8;
    config.lru_purge_enable = true;

    if (httpd_start(&s_httpd, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        s_httpd = NULL;
        return;
    }

    httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_get_handler,
        .user_ctx = NULL,
    };
    httpd_register_uri_handler(s_httpd, &root);

    httpd_uri_t update = {
        .uri = "/update",
        .method = HTTP_POST,
        .handler = update_post_handler,
        .user_ctx = NULL,
    };
    httpd_register_uri_handler(s_httpd, &update);

    ESP_LOGI(TAG, "HTTP server listening on port %d", config.server_port);
}

void web_server_stop(void)
{
    if (s_httpd != NULL) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        ESP_LOGI(TAG, "HTTP server stopped");
    }
}
