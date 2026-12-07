/* wifi_link.c — Wi-Fi station tuned for video uplink from a moving drone.
 *
 * - Power save off: modem sleep adds up to a beacon interval (~100 ms) of
 *   latency and cuts throughput.
 * - Maximum TX power and 20 MHz channels: a 20 MHz channel holds up better
 *   than 40 MHz as range and orientation change in flight.
 * - Reconnects forever with no back-off: a camera that gives up after N
 *   retries is useless once the drone flies back into range.
 * - Config kept in RAM, so reconnects don't write to flash.
 */
#include "wifi_link.h"

#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/event_groups.h"

static const char *TAG = "wifi";

#define BIT_UP BIT0

static EventGroupHandle_t s_events;

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        xEventGroupClearBits(s_events, BIT_UP);
        ESP_LOGW(TAG, "disconnected (reason %d, rssi %d), reconnecting",
                 d->reason, d->rssi);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "up: ip " IPSTR " gw " IPSTR,
                 IP2STR(&e->ip_info.ip), IP2STR(&e->ip_info.gw));
        xEventGroupSetBits(s_events, BIT_UP);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
        xEventGroupClearBits(s_events, BIT_UP);
    }
}

void wifi_link_start(void)
{
    s_events = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();

    char hostname[32];
    snprintf(hostname, sizeof(hostname), "opossum-cam-%d", CONFIG_CAM_DEVICE_ID);
    esp_netif_set_hostname(netif, hostname);

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, on_event, NULL));

    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid, CONFIG_CAM_WIFI_SSID, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, CONFIG_CAM_WIFI_PASSWORD, sizeof(wc.sta.password));
    wc.sta.scan_method = WIFI_FAST_SCAN;          /* reconnect as soon as the AP is seen */
    wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    wc.sta.threshold.authmode = strlen(CONFIG_CAM_WIFI_PASSWORD) ? WIFI_AUTH_WPA2_PSK
                                                                 : WIFI_AUTH_OPEN;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA,
        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    esp_wifi_set_max_tx_power(84);                /* 21 dBm request; clamped to the chip limit */

    ESP_LOGI(TAG, "connecting to \"%s\" as %s", CONFIG_CAM_WIFI_SSID, hostname);
}

bool wifi_link_wait(TickType_t timeout)
{
    return xEventGroupWaitBits(s_events, BIT_UP, pdFALSE, pdTRUE, timeout) & BIT_UP;
}

bool wifi_link_up(void)
{
    return xEventGroupGetBits(s_events) & BIT_UP;
}

int8_t wifi_link_rssi(void)
{
    wifi_ap_record_t ap;
    if (!wifi_link_up() || esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return 0;
    return ap.rssi;
}
