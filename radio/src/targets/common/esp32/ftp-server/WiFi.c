/*
 * Copyright (C) OpenTX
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

#include <string.h>
#include <stdio.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "ftp.h"
#include "network.h"
#include "WiFi.h"

#include <lwip/ip_addr.h>


#define DEFAULT_ESP_WIFI_SSID     "OpenX1"
#define DEFAULT_ESP_WIFI_PASS      ""
#define MAX_STA_CONN    4
#define ESP_MAXIMUM_RETRY 1


static const char *TAG = "WiFi.c";
esp_netif_t *tcpip_if[MAX_ACTIVE_INTERFACES];
volatile enum WifiState wifiState=WIFI_IDLE;
volatile uint32_t expireTimer_ms;
static int s_retry_num = 0;
static char softap_ssid[33] = DEFAULT_ESP_WIFI_SSID;

static void make_default_ap_ssid(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(softap_ssid, sizeof(softap_ssid), DEFAULT_ESP_WIFI_SSID "-%02X%02X",
             mac[4], mac[5]);
}

const char *wifi_get_ap_ssid(void)
{
    return softap_ssid;
}


int network_get_active_interfaces()
{
    int n_if = 0;

    wifi_mode_t mode;
    esp_err_t ret = esp_wifi_get_mode(&mode);
    if (ret == ESP_OK) {
        if (mode == WIFI_MODE_STA) {
            n_if = 1;
        } else if (mode == WIFI_MODE_AP) {
            n_if = 2;
        } else if (mode == WIFI_MODE_APSTA) {
            n_if = 2;
        }
    } else {
        ESP_LOGE(TAG,"esp_wifi_get_mode error: %x", ret);
    }
    return n_if;
}

uint32_t network_hasip()
{
    esp_netif_ip_info_t ip_info = {0};
    for (int i=0; i<MAX_ACTIVE_INTERFACES; i++) {
        esp_netif_get_ip_info(tcpip_if[i], &ip_info);
        if (ip_info.ip.addr > 0) {
            return ip_info.ip.addr;
        }
    }
    return 0;
}

static bool _check_network()
{
    uint32_t ip = network_hasip();
    if (ip == 0) {
        return false;
    }
    return true;
}


void ftpServerTask (void *pvParameters)
{
    uint64_t elapsed, time_ms = mp_hal_ticks_ms();
    ESP_LOGI(TAG,"Starting FTP server task ...");
    // Initialize ftp, create rx buffer and mutex
    if (!ftp_init()) {
        ESP_LOGE("[Ftp]", "Init Error");
        goto exit1;
    }

    while (!_check_network()) {
        vTaskDelay(100 / portTICK_PERIOD_MS);
        if (ftp_stop_requested()) goto exit;
    }

    // We have network connection, enable ftp
    ftp_enable();
    ESP_LOGI(TAG,"ftp server enabled.");
    time_ms = mp_hal_ticks_ms();
    while (1) {
        // Calculate time between two ftp_run() calls
        elapsed = mp_hal_ticks_ms() - time_ms;
        time_ms = mp_hal_ticks_ms();

        if(time_ms>expireTimer_ms) {
            ftp_terminate();
        }
        int res = ftp_run(elapsed);
        if (res < 0) {
            if (res == -1) {
                ESP_LOGD("[Ftp]", "\nRun Error");
            }
            // -2 is returned if Ftp stop was requested by user
            break;
        }

        vTaskDelay(10 / portTICK_PERIOD_MS);

        // ---- Check if network is still available ----
        if (!_check_network()) {
            bool was_enabled = ftp_isenabled();
            ftp_disable();
            while (!_check_network()) {
                vTaskDelay(200 / portTICK_PERIOD_MS);
                if(time_ms>expireTimer_ms) {
                    ftp_terminate();
                }
                if (ftp_stop_requested()) goto exit;
            }
            if (was_enabled) ftp_enable();
        }
        // ------------------------------------------
    }
exit:
    ftp_disable();
    ftp_deinit();
exit1:
    ESP_LOGI(TAG, "FTP terminated!");
    vSemaphoreDelete(ftp_mutex);
    ftp_mutex = NULL;
}

static void event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < ESP_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "retry to connect to the AP");
        } else {
//            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        ESP_LOGI(TAG,"connect to the AP fail");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        wifiState = WIFI_CONNECTED;
//        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    } else if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
        ESP_LOGI(TAG, "station "MACSTR" join, AID=%d", MAC2STR(event->mac), event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
        ESP_LOGI(TAG, "station "MACSTR" leave, AID=%d", MAC2STR(event->mac), event->aid);
    }
}

void wifi_init_sta(char *ssid, char *passwd)
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_stop());
    wifi_config_t wifi_config = {
        .sta = {
            .ssid = "",
            .password = ""
        },
    };
    strcpy((char *)wifi_config.sta.ssid, ssid);
    strcpy((char *)wifi_config.sta.password, passwd);
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &wifi_config) );
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_start() );
    ESP_LOGI(TAG, "wifi_init_sta finished.");
    ESP_LOGI(TAG, "connect to ap SSID:%s password:%s",
    ssid, passwd);
}


void wifi_init_apsta(const char *ssid, const char *passwd)
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_stop());

    wifi_config_t ap_config = {0};
    make_default_ap_ssid();
    snprintf((char *)ap_config.ap.ssid, sizeof(ap_config.ap.ssid), "%s", softap_ssid);
    ap_config.ap.ssid_len = strlen(softap_ssid);
    ap_config.ap.channel = 1;
    ap_config.ap.max_connection = MAX_STA_CONN;
    ap_config.ap.authmode = WIFI_AUTH_OPEN;

    bool have_sta = (ssid != NULL && ssid[0] != 0);
    wifi_config_t sta_config = {0};
    if (have_sta) {
        snprintf((char *)sta_config.sta.ssid, sizeof(sta_config.sta.ssid), "%s", ssid);
        if (passwd) {
            snprintf((char *)sta_config.sta.password, sizeof(sta_config.sta.password), "%s", passwd);
        }
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    if (have_sta) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_start());

    wifiState = WIFI_CONNECTED;
    if (have_sta) {
        s_retry_num = 0;
        esp_wifi_connect();
        ESP_LOGI(TAG, "hotspot '%s' up, joining '%s'", softap_ssid, ssid);
    } else {
        ESP_LOGI(TAG, "hotspot '%s' up", softap_ssid);
    }
}

void wifi_connect_sta(const char *ssid, const char *passwd)
{
    if (ssid == NULL || ssid[0] == 0) return;

    wifi_config_t sta_config = {0};
    snprintf((char *)sta_config.sta.ssid, sizeof(sta_config.sta.ssid), "%s", ssid);
    if (passwd) {
        snprintf((char *)sta_config.sta.password, sizeof(sta_config.sta.password), "%s", passwd);
    }

    esp_wifi_disconnect();
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
    s_retry_num = 0;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_connect());
    ESP_LOGI(TAG, "connecting to '%s'", ssid);
}

int wifi_scan_networks(wifi_ap_record_t *records, int max_records)
{
    if (records == NULL || max_records <= 0) return 0;

    wifi_scan_config_t scan_config = {0};
    scan_config.show_hidden = false;
    scan_config.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    scan_config.scan_time.active.min = 100;
    scan_config.scan_time.active.max = 300;

    esp_err_t err = esp_wifi_scan_start(&scan_config, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "scan failed: %s", esp_err_to_name(err));
        return -1;
    }

    uint16_t ap_count = 0;
    esp_wifi_scan_get_ap_num(&ap_count);
    if (ap_count == 0) return 0;
    if (ap_count > max_records) ap_count = max_records;
    if (esp_wifi_scan_get_ap_records(&ap_count, records) != ESP_OK) return -1;
    return (int)ap_count;
}

void init_wifi(){
    //Initialize NVS
#if 0
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(ret);
#endif
    esp_netif_init();
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_loop_create_default());
    tcpip_if[0] = esp_netif_create_default_wifi_sta();
    tcpip_if[1] = esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_init(&cfg));
    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, &instance_any_id));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, &instance_got_ip));
    make_default_ap_ssid();
}


bool stop_wifi()
{
    ESP_LOGI(TAG, "Stop FTP");
    if(ftp_terminate ()){
        return true;
    }
    return false;
}