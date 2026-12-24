// Network setup: choose a nearby WiFi or edit the board's hotspot, then save the choice.
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "lwip/ip4_addr.h"
#include "nvs.h"
#include "app.h"

static const char *TAG = "net";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static char s_phone_ip[16];
static char s_hotspot_ip[16];
static volatile bool s_sta_connected;
static int s_ap_clients;
static TaskHandle_t s_scan_task;

static void show_ip(void) {
    char ip[16] = "";
    net_phone_ip(ip, sizeof ip);
    strlcpy(g_app.phone_ip, ip, sizeof g_app.phone_ip);
}

bool net_phone_ip(char *out, int len) {
    portENTER_CRITICAL(&s_lock);
    const char *src = s_hotspot_ip[0] ? s_hotspot_ip : s_phone_ip;
    bool ok = src[0] != 0;
    if (ok) strlcpy(out, src, len);
    portEXIT_CRITICAL(&s_lock);
    return ok;
}

static bool load_config(void) {
    nvs_handle_t h;
    if (nvs_open("mavinav", NVS_READONLY, &h) != ESP_OK) return false;
    uint8_t mode = NET_MODE_NONE;
    bool ok = nvs_get_u8(h, "net_mode", &mode) == ESP_OK &&
              (mode == NET_MODE_WIFI || mode == NET_MODE_HOTSPOT);
    if (ok) {
        g_app.net_mode = mode;
        size_t len = sizeof g_app.wifi_ssid;
        if (nvs_get_str(h, "wifi_ssid", g_app.wifi_ssid, &len) != ESP_OK)
            strlcpy(g_app.wifi_ssid, CONFIG_AAM_HOTSPOT_SSID, sizeof g_app.wifi_ssid);
        len = sizeof g_app.wifi_password;
        if (nvs_get_str(h, "wifi_pass", g_app.wifi_password, &len) != ESP_OK)
            g_app.wifi_password[0] = 0;
        len = sizeof g_app.hotspot_ssid;
        bool have_ssid = nvs_get_str(h, "hotspot_ssid", g_app.hotspot_ssid, &len) == ESP_OK;
        if (!have_ssid)
            strlcpy(g_app.hotspot_ssid, CONFIG_AAM_AP_SSID, sizeof g_app.hotspot_ssid);
        len = sizeof g_app.hotspot_password;
        bool have_password = nvs_get_str(h, "hotspot_pass", g_app.hotspot_password, &len) == ESP_OK;
        if (!have_password)
            strlcpy(g_app.hotspot_password, CONFIG_AAM_AP_PASSWORD, sizeof g_app.hotspot_password);
        g_app.hotspot_saved = have_ssid && have_password;
    }
    nvs_close(h);
    return ok;
}

static void save_config(void) {
    nvs_handle_t h;
    esp_err_t err = nvs_open("mavinav", NVS_READWRITE, &h);
    if (err != ESP_OK) { ESP_LOGE(TAG, "could not save network config: %s", esp_err_to_name(err)); return; }
    err = nvs_set_u8(h, "net_mode", g_app.net_mode);
    if (err == ESP_OK) err = nvs_set_str(h, "wifi_ssid", g_app.wifi_ssid);
    if (err == ESP_OK) err = nvs_set_str(h, "wifi_pass", g_app.wifi_password);
    if (err == ESP_OK) err = nvs_set_str(h, "hotspot_ssid", g_app.hotspot_ssid);
    if (err == ESP_OK) err = nvs_set_str(h, "hotspot_pass", g_app.hotspot_password);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) ESP_LOGE(TAG, "could not save network config: %s", esp_err_to_name(err));
}

static void apply_mode(void) {
    if (g_app.net_mode == NET_MODE_WIFI) {
        wifi_config_t sta = {};
        strlcpy((char *)sta.sta.ssid, g_app.wifi_ssid, sizeof sta.sta.ssid);
        strlcpy((char *)sta.sta.password, g_app.wifi_password, sizeof sta.sta.password);
        sta.sta.threshold.authmode = g_app.wifi_password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        sta.sta.failure_retry_cnt = 1;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
        ESP_ERROR_CHECK(esp_wifi_connect());
        ESP_LOGI(TAG, "connecting to WiFi \"%s\"", g_app.wifi_ssid);
    } else if (g_app.net_mode == NET_MODE_HOTSPOT) {
        wifi_config_t ap = {};
        strlcpy((char *)ap.ap.ssid, g_app.hotspot_ssid, sizeof ap.ap.ssid);
        ap.ap.ssid_len = strlen(g_app.hotspot_ssid);
        strlcpy((char *)ap.ap.password, g_app.hotspot_password, sizeof ap.ap.password);
        ap.ap.channel = CONFIG_AAM_AP_CHANNEL;
        ap.ap.max_connection = 2;
        ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
        ap.ap.pmf_cfg.required = false;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
        ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW_HT20));
        ESP_LOGI(TAG, "hotspot \"%s\" up on channel %d", g_app.hotspot_ssid, CONFIG_AAM_AP_CHANNEL);
    } else {
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    }
}

static void on_event(void *, esp_event_base_t base, int32_t id, void *data) {
    if (base == IP_EVENT && id == IP_EVENT_AP_STAIPASSIGNED) {
        auto *e = (ip_event_ap_staipassigned_t *)data;
        char ip[16];
        snprintf(ip, sizeof ip, IPSTR, IP2STR(&e->ip));
        portENTER_CRITICAL(&s_lock);
        strlcpy(s_phone_ip, ip, sizeof s_phone_ip);
        portEXIT_CRITICAL(&s_lock);
        show_ip();
        if (g_app.net_ui == NET_UI_HOTSPOT_QR) g_app.net_ui = NET_UI_NONE;
        ESP_LOGI(TAG, "phone joined, IP %s", ip);
        if (g_app.stage < STAGE_PHONE) app_set_stage(STAGE_PHONE);
        else display_request_status();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_sta_list_t list;
        esp_wifi_ap_get_sta_list(&list);
        s_ap_clients = list.num;
        if (list.num == 0) {
            portENTER_CRITICAL(&s_lock);
            s_phone_ip[0] = 0;
            portEXIT_CRITICAL(&s_lock);
            show_ip();
            if (g_app.stage >= STAGE_PHONE && g_app.stage < STAGE_TCP) app_set_stage(STAGE_AP);
            else display_request_status();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        auto *e = (wifi_event_ap_staconnected_t *)data;
        ESP_LOGI(TAG, "station " MACSTR " associated", MAC2STR(e->mac));
        s_ap_clients++;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        auto *e = (ip_event_got_ip_t *)data;
        char ip[16];
        snprintf(ip, sizeof ip, IPSTR, IP2STR(&e->ip_info.gw));
        portENTER_CRITICAL(&s_lock);
        strlcpy(s_hotspot_ip, ip, sizeof s_hotspot_ip);
        portEXIT_CRITICAL(&s_lock);
        show_ip();
        ESP_LOGI(TAG, "joined WiFi \"%s\", phone at %s", g_app.wifi_ssid, ip);
        if (g_app.stage < STAGE_PHONE) app_set_stage(STAGE_PHONE);
        else display_request_status();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        s_sta_connected = true;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        bool had = s_hotspot_ip[0] != 0;
        s_sta_connected = false;
        portENTER_CRITICAL(&s_lock);
        s_hotspot_ip[0] = 0;
        portEXIT_CRITICAL(&s_lock);
        if (had) {
            show_ip();
            display_request_status();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        uint16_t count = NET_SCAN_MAX;
        wifi_ap_record_t records[NET_SCAN_MAX] = {};
        esp_err_t err = esp_wifi_scan_get_ap_records(&count, records);
        int scan_count = 0;
        if (err == ESP_OK) {
            for (uint16_t i = 0; i < count && scan_count < NET_SCAN_MAX; i++) {
                if (!records[i].ssid[0]) continue;
                bool duplicate = false;
                for (int j = 0; j < scan_count; j++)
                    if (!strcmp((char *)records[i].ssid, g_app.wifi_scan[j].ssid)) duplicate = true;
                if (duplicate) continue;
                strlcpy(g_app.wifi_scan[scan_count].ssid, (char *)records[i].ssid,
                        sizeof g_app.wifi_scan[scan_count].ssid);
                g_app.wifi_scan[scan_count].rssi = records[i].rssi;
                scan_count++;
            }
        } else {
            ESP_LOGW(TAG, "WiFi scan failed: %s", esp_err_to_name(err));
        }
        g_app.wifi_scan_count = scan_count;
        g_app.wifi_scan_done = true;
        display_request_status();
    }
}

static void hotspot_timer_cb(void *) {
    if (g_app.net_mode == NET_MODE_WIFI && !s_sta_connected && s_ap_clients == 0) esp_wifi_connect();
}

static void scan_task(void *) {
    vTaskDelay(pdMS_TO_TICKS(750));
    esp_err_t err = esp_wifi_scan_start(NULL, false);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not scan WiFi: %s", esp_err_to_name(err));
        g_app.wifi_scan_done = true;
        display_request_status();
    }
    s_scan_task = NULL;
    vTaskDelete(NULL);
}

void net_scan(void) {
    g_app.wifi_scan_count = 0;
    g_app.wifi_scan_done = false;
    g_app.wifi_selected = 0;
    display_request_status();
    esp_err_t err = esp_wifi_stop();
    if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_INIT)
        ESP_LOGW(TAG, "could not stop WiFi radio: %s", esp_err_to_name(err));
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not switch to WiFi mode: %s", esp_err_to_name(err));
        g_app.wifi_scan_done = true;
        display_request_status();
        return;
    }
    if (s_scan_task) vTaskDelete(s_scan_task);
    s_scan_task = NULL;
    xTaskCreate(scan_task, "wifi_scan", 3072, NULL, 5, &s_scan_task);
}

void net_scroll_wifi(int delta) {
    if (!g_app.wifi_scan_count) return;
    int selected = g_app.wifi_selected + delta;
    if (selected < 0) selected = g_app.wifi_scan_count - 1;
    if (selected >= g_app.wifi_scan_count) selected = 0;
    g_app.wifi_selected = selected;
    display_request_status();
}

void net_select_mode(int mode) {
    g_app.net_mode = mode;
    if (mode == NET_MODE_WIFI) {
        g_app.net_ui = NET_UI_WIFI_LIST;
        net_scan();
    } else if (mode == NET_MODE_HOTSPOT) {
        if (g_app.hotspot_saved) {
            g_app.net_ui = NET_UI_HOTSPOT_PROMPT;
            display_request_status();
        } else {
            net_edit_hotspot();
        }
    }
}

void net_edit_hotspot(void) {
    g_app.net_ui = NET_UI_HOTSPOT_EDIT;
    strlcpy(g_app.edit_buffer, g_app.hotspot_ssid, sizeof g_app.edit_buffer);
    g_app.edit_field = NET_EDIT_SSID;
    g_app.keyboard_upper = false;
    display_request_status();
}

void net_use_hotspot(void) {
    net_set_hotspot(g_app.hotspot_ssid, g_app.hotspot_password);
}

void net_select_wifi(const char *ssid) {
    strlcpy(g_app.selected_ssid, ssid, sizeof g_app.selected_ssid);
    strlcpy(g_app.edit_buffer,
            !strcmp(g_app.wifi_ssid, ssid) ? g_app.wifi_password : "",
            sizeof g_app.edit_buffer);
    g_app.net_ui = NET_UI_WIFI_PASSWORD;
    g_app.keyboard_upper = false;
    display_request_status();
}

void net_connect_wifi(const char *password) {
    strlcpy(g_app.wifi_ssid, g_app.selected_ssid, sizeof g_app.wifi_ssid);
    strlcpy(g_app.wifi_password, password, sizeof g_app.wifi_password);
    g_app.net_mode = NET_MODE_WIFI;
    g_app.net_ui = NET_UI_NONE;
    save_config();
    apply_mode();
    app_set_stage(STAGE_AP);
}

void net_set_hotspot(const char *ssid, const char *password) {
    strlcpy(g_app.hotspot_ssid, ssid, sizeof g_app.hotspot_ssid);
    strlcpy(g_app.hotspot_password, password, sizeof g_app.hotspot_password);
    g_app.hotspot_saved = true;
    g_app.net_mode = NET_MODE_HOTSPOT;
    g_app.net_ui = NET_UI_HOTSPOT_QR;
    save_config();
    apply_mode();
    app_set_stage(STAGE_AP);
}

void net_back_to_choose(void) {
    g_app.net_mode = NET_MODE_NONE;
    g_app.net_ui = NET_UI_CHOOSE;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    display_request_status();
}

void net_start(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    uint8_t offer = 0;
    esp_netif_dhcps_stop(ap_netif);
    esp_netif_ip_info_t ipi;
    esp_netif_get_ip_info(ap_netif, &ipi);
    ipi.gw.addr = 0;
    esp_netif_set_ip_info(ap_netif, &ipi);
    esp_netif_dhcps_option(ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offer, sizeof offer);
    esp_netif_dhcps_option(ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof offer);
    esp_netif_dhcps_start(ap_netif);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_AP_STAIPASSIGNED, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);

    strlcpy(g_app.hotspot_ssid, CONFIG_AAM_AP_SSID, sizeof g_app.hotspot_ssid);
    strlcpy(g_app.hotspot_password, CONFIG_AAM_AP_PASSWORD, sizeof g_app.hotspot_password);
    g_app.hotspot_saved = false;
    strlcpy(g_app.wifi_ssid, CONFIG_AAM_HOTSPOT_SSID, sizeof g_app.wifi_ssid);
    g_app.wifi_password[0] = 0;
    if (load_config()) {
        g_app.net_ui = NET_UI_NONE;
        apply_mode();
    } else {
        g_app.net_mode = NET_MODE_NONE;
        g_app.net_ui = NET_UI_CHOOSE;
    }

    esp_timer_create_args_t ta = {};
    ta.callback = hotspot_timer_cb;
    ta.name = "wifi_retry";
    esp_timer_handle_t t;
    esp_timer_create(&ta, &t);
    esp_timer_start_periodic(t, 10 * 1000000);
    app_set_stage(STAGE_AP);
}
