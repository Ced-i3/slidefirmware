#include "slide_network.h"
#include "slide_local_secret.h"
#include "slide_gsm.h"

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdlib.h>
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "slide_uploader.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#define TAG "SLIDE_NET"
#define NVS_NAMESPACE "slide_net"
#define SLIDE_SETUP_PASSWORD_LENGTH (sizeof(SLIDE_SETUP_PASSWORD) - 1)
#define SLIDE_DEVICE_TOKEN_LENGTH (sizeof(SLIDE_DEVICE_TOKEN) - 1)
_Static_assert(SLIDE_SETUP_PASSWORD_LENGTH >= 8 && SLIDE_SETUP_PASSWORD_LENGTH <= 16,
               "Setup password must be 8-16 characters to fit the LCD");
_Static_assert(SLIDE_DEVICE_TOKEN_LENGTH >= 32 && SLIDE_DEVICE_TOKEN_LENGTH <= 128,
               "Device token must contain 32-128 characters");
_Static_assert(sizeof(SLIDE_DEVICE_ID) > 1 && sizeof(SLIDE_DEVICE_ID) <= 65,
               "Device ID must contain 1-64 characters");
#define RETRY_LIMIT 3
#define RETRY_IDLE_MS 30000
#define AP_GRACE_MS 20000
#define SERVER_RETRY_LIMIT 3

typedef enum { CMD_CONNECTED, CMD_DISCONNECTED, CMD_SCAN_DONE, CMD_SETUP,
               CMD_SCAN, CMD_CREDENTIALS, CMD_SERVER_RESULT } command_type_t;
typedef struct {
    command_type_t type;
    bool verified;
    uint32_t generation;
    char ssid[33];
    char password[65];
    char ip[16];
    char endpoint[129];
    char message[80];
} command_t;

typedef struct {
    bool ready, connected, connecting, ap_active, saved, configured;
    bool server_verified, scanning;
    char ip[16], ap_ssid[33], ssid[33], message[80];
    uint8_t scan_count;
    wifi_ap_record_t scans[12];
} network_state_t;

static network_state_t s_state;
static SemaphoreHandle_t s_lock;
static QueueHandle_t s_commands;
static httpd_handle_t s_server;
static esp_netif_t *s_sta_netif;
static char s_saved_ssid[33], s_saved_password[65], s_saved_endpoint[129];
static char s_candidate_ssid[33], s_candidate_password[65], s_candidate_endpoint[129];
static bool s_candidate;
static bool s_ignore_next_disconnect;
static unsigned s_failures;
static TickType_t s_retry_at, s_ap_close_at;
static bool s_scan_running;
static uint32_t s_config_generation;
static unsigned s_server_failures;

extern const unsigned char setup_html_start[] asm("_binary_index_html_start");
extern const unsigned char setup_html_end[] asm("_binary_index_html_end");

static void start_setup_server(void);
static void stop_setup_server(void);

static void lock_state(void) { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock_state(void) { xSemaphoreGive(s_lock); }

static bool due(TickType_t when)
{
    return when != 0 && (int32_t)(xTaskGetTickCount() - when) >= 0;
}

static bool valid_endpoint(const char *endpoint)
{
    static const char trusted[] = "https://slide.akios.site/api/v1";
    if (!endpoint || strncmp(endpoint, trusted, sizeof(trusted) - 1) != 0) return false;
    const char *suffix = endpoint + sizeof(trusted) - 1;
    return *suffix == '\0' || (*suffix == '/' && suffix[1] == '\0');
}

static esp_err_t save_configuration(const char *ssid, const char *password,
                                    const char *endpoint)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;
    err = nvs_set_str(nvs, "sta_ssid", ssid);
    if (err == ESP_OK) err = nvs_set_str(nvs, "sta_pass", password);
    if (err == ESP_OK) err = nvs_set_str(nvs, "api_base", endpoint);
    if (err == ESP_OK) err = nvs_set_u8(nvs, "cfg_ver", 1);
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (!s_commands) return;
    command_t command = {0};
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        command.type = CMD_DISCONNECTED;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        command.type = CMD_SCAN_DONE;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        command.type = CMD_CONNECTED;
        ip_event_got_ip_t *event = data;
        esp_ip4addr_ntoa(&event->ip_info.ip, command.ip, sizeof(command.ip));
    } else return;
    if (xQueueSend(s_commands, &command, 0) != pdTRUE)
        ESP_LOGW(TAG, "Network event queue full; event dropped");
}

static bool set_ap(bool enable)
{
    wifi_mode_t mode;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK) return false;
    wifi_mode_t wanted = enable ? WIFI_MODE_APSTA : WIFI_MODE_STA;
    if (mode != wanted) err = esp_wifi_set_mode(wanted);
    if (err != ESP_OK) ESP_LOGE(TAG, "Cannot change setup hotspot: %s", esp_err_to_name(err));
    else {
        lock_state();
        s_state.ap_active = enable;
        unlock_state();
        ESP_LOGI(TAG, "Setup hotspot %s", enable ? "available" : "closed");
        if (enable) start_setup_server();
        else stop_setup_server();
    }
    return err == ESP_OK;
}

static esp_err_t connect_station(const char *ssid, const char *password)
{
    wifi_config_t config = {0};
    size_t ssid_len = strlen(ssid), password_len = strlen(password);
    if (ssid_len == 0 || ssid_len > 32 || password_len > 63) return ESP_ERR_INVALID_ARG;
    memcpy(config.sta.ssid, ssid, ssid_len);
    memcpy(config.sta.password, password, password_len);
    config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    config.sta.threshold.authmode = password_len ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
    if (err == ESP_OK) err = esp_wifi_connect();
    if (err == ESP_OK) {
        lock_state();
        s_state.connecting = true;
        snprintf(s_state.ssid, sizeof(s_state.ssid), "%s", ssid);
        snprintf(s_state.message, sizeof(s_state.message), "Connecting to Wi-Fi");
        unlock_state();
        ESP_LOGI(TAG, "Connecting to SSID %.32s", ssid);
    } else ESP_LOGW(TAG, "Station connect start failed: %s", esp_err_to_name(err));
    return err;
}

static void start_scan(void)
{
    if (s_scan_running) return;
    wifi_scan_config_t config = { .show_hidden = false };
    esp_err_t err = esp_wifi_scan_start(&config, false);
    if (err == ESP_OK) {
        s_scan_running = true;
        lock_state(); s_state.scanning = true; unlock_state();
    } else ESP_LOGW(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
}

static void finish_scan(void)
{
    wifi_ap_record_t records[12] = {0};
    uint16_t count = 12;
    esp_err_t err = esp_wifi_scan_get_ap_records(&count, records);
    s_scan_running = false;
    lock_state();
    s_state.scanning = false;
    if (err == ESP_OK) {
        s_state.scan_count = (uint8_t)count;
        memcpy(s_state.scans, records, count * sizeof(records[0]));
    }
    unlock_state();
    if (err != ESP_OK) ESP_LOGW(TAG, "Wi-Fi scan result failed: %s", esp_err_to_name(err));
}

static void network_task(void *arg)
{
    (void)arg;
    command_t cmd;
    while (true) {
        if (xQueueReceive(s_commands, &cmd, pdMS_TO_TICKS(500)) == pdTRUE) {
            switch (cmd.type) {
            case CMD_CONNECTED: {
                lock_state();
                s_state.connected = true;
                s_state.connecting = false;
                s_state.server_verified = false;
                snprintf(s_state.ip, sizeof(s_state.ip), "%s", cmd.ip);
                snprintf(s_state.message, sizeof(s_state.message), "Wi-Fi connected; checking secure server");
                unlock_state();
                ESP_LOGI(TAG, "Wi-Fi connected with address %s; checking configured HTTPS service", cmd.ip);
                s_failures = 0;
                s_retry_at = 0;
                s_server_failures = 0;
                s_ap_close_at = 0;
                break;
            }
            case CMD_DISCONNECTED: {
                if (s_ignore_next_disconnect) {
                    s_ignore_next_disconnect = false;
                    s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(250);
                    break;
                }
                lock_state();
                bool was_connected = s_state.connected;
                s_state.connected = false;
                s_state.connecting = false;
                s_state.server_verified = false;
                s_state.ip[0] = '\0';
                s_state.ssid[0] = '\0';
                snprintf(s_state.message, sizeof(s_state.message), "Wi-Fi offline; retrying");
                unlock_state();
                if (was_connected) ESP_LOGW(TAG, "Wi-Fi disconnected");
                if (++s_failures >= RETRY_LIMIT) {
                    s_failures = 0;
                    set_ap(true);
                    lock_state();
                    bool candidate = s_candidate;
                    unlock_state();
                    if (candidate) {
                        ESP_LOGW(TAG, "New network unavailable; saved credentials unchanged");
                        lock_state();
                        s_candidate = false;
                        s_candidate_ssid[0] = '\0';
                        memset(s_candidate_password, 0, sizeof(s_candidate_password));
                        memset(s_candidate_endpoint, 0, sizeof(s_candidate_endpoint));
                        snprintf(s_state.message, sizeof(s_state.message), "New network failed; credentials unchanged");
                        unlock_state();
                    } else ESP_LOGW(TAG, "Saved network unavailable; setup hotspot enabled");
                    s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(RETRY_IDLE_MS);
                } else s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(1000U << (s_failures - 1));
                s_ap_close_at = 0;
                break;
            }
            case CMD_SETUP:
                set_ap(true);
                s_ap_close_at = 0;
                lock_state(); snprintf(s_state.message, sizeof(s_state.message), "Setup mode ready"); unlock_state();
                break;
            case CMD_CREDENTIALS: {
                lock_state();
                snprintf(s_candidate_ssid, sizeof(s_candidate_ssid), "%s", cmd.ssid);
                snprintf(s_candidate_password, sizeof(s_candidate_password), "%s", cmd.password);
                snprintf(s_candidate_endpoint, sizeof(s_candidate_endpoint), "%s", cmd.endpoint);
                s_candidate = true;
                ++s_config_generation;
                s_state.server_verified = false;
                snprintf(s_state.ssid, sizeof(s_state.ssid), "%s", cmd.ssid);
                snprintf(s_state.message, sizeof(s_state.message), "Connecting to configured Wi-Fi");
                unlock_state();
                s_failures = 0;
                s_server_failures = 0;
                s_retry_at = 0;
                s_ap_close_at = 0;
                set_ap(true);
                lock_state();
                bool was_connected = s_state.connected;
                s_state.connected = false;
                s_state.connecting = true;
                s_state.server_verified = false;
                s_state.ip[0] = '\0';
                unlock_state();
                esp_err_t disconnect_err = esp_wifi_disconnect();
                s_ignore_next_disconnect = was_connected && disconnect_err == ESP_OK;
                s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(500);
                memset(cmd.password, 0, sizeof(cmd.password));
                break;
            }
            case CMD_SERVER_RESULT: {
                bool stale = false;
                lock_state();
                stale = cmd.generation != s_config_generation || !s_state.connected;
                if (!stale) {
                    s_state.server_verified = cmd.verified;
                    snprintf(s_state.message, sizeof(s_state.message), "%s", cmd.message);
                }
                unlock_state();
                if (stale) break;
                if (!cmd.verified) {
                    ++s_server_failures;
                    s_ap_close_at = 0;
                    ESP_LOGW(TAG, "Configured service check failed: %s", cmd.message);
                    if (s_server_failures >= SERVER_RETRY_LIMIT) {
                        s_server_failures = 0;
                        set_ap(true);
                    }
                    break;
                }
                s_server_failures = 0;
                lock_state();
                bool candidate = s_candidate;
                char candidate_ssid[33], candidate_password[65], candidate_endpoint[129];
                snprintf(candidate_ssid, sizeof(candidate_ssid), "%s", s_candidate_ssid);
                snprintf(candidate_password, sizeof(candidate_password), "%s", s_candidate_password);
                snprintf(candidate_endpoint, sizeof(candidate_endpoint), "%s", s_candidate_endpoint);
                unlock_state();
                if (candidate) {
                    esp_err_t err = save_configuration(candidate_ssid,
                        candidate_password, candidate_endpoint);
                    if (err != ESP_OK) {
                        ESP_LOGE(TAG, "Verified service, but NVS configuration save failed: %s",
                                 esp_err_to_name(err));
                        lock_state();
                        s_state.server_verified = false;
                        snprintf(s_state.message, sizeof(s_state.message), "Connected; configuration save failed");
                        unlock_state();
                        break;
                    }
                    lock_state();
                    if (s_candidate && cmd.generation == s_config_generation) {
                        snprintf(s_saved_ssid, sizeof(s_saved_ssid), "%s", candidate_ssid);
                        snprintf(s_saved_password, sizeof(s_saved_password), "%s", candidate_password);
                        snprintf(s_saved_endpoint, sizeof(s_saved_endpoint), "%s", candidate_endpoint);
                        s_candidate = false;
                        s_candidate_ssid[0] = '\0';
                        memset(s_candidate_password, 0, sizeof(s_candidate_password));
                        memset(s_candidate_endpoint, 0, sizeof(s_candidate_endpoint));
                        s_state.saved = true;
                        s_state.configured = true;
                        s_state.server_verified = true;
                        snprintf(s_state.message, sizeof(s_state.message), "Connected; reopen your internet network for the dashboard");
                    }
                    unlock_state();
                    memset(candidate_password, 0, sizeof(candidate_password));
                    ESP_LOGI(TAG, "Server-verified Wi-Fi configuration saved to NVS");
                }
                lock_state();
                bool setup_active = s_state.ap_active;
                unlock_state();
                s_ap_close_at = setup_active
                    ? xTaskGetTickCount() + pdMS_TO_TICKS(AP_GRACE_MS) : 0;
                break;
            }
            case CMD_SCAN: start_scan(); break;
            case CMD_SCAN_DONE: finish_scan(); break;
            }
        }
        if (due(s_ap_close_at)) {
            s_ap_close_at = 0;
            lock_state(); bool connected = s_state.connected; unlock_state();
            lock_state(); bool verified = s_state.server_verified; unlock_state();
            if (connected && verified) set_ap(false);
        }
        if (due(s_retry_at)) {
            s_retry_at = 0;
            s_ignore_next_disconnect = false;
            char retry_ssid[33], retry_password[65];
            lock_state();
            bool candidate = s_candidate;
            snprintf(retry_ssid, sizeof(retry_ssid), "%s", candidate ? s_candidate_ssid : s_saved_ssid);
            snprintf(retry_password, sizeof(retry_password), "%s", candidate ? s_candidate_password : s_saved_password);
            unlock_state();
            if (retry_ssid[0]) {
                esp_err_t err = connect_station(retry_ssid, retry_password);
                if (err != ESP_OK) {
                    lock_state();
                    s_state.connecting = false;
                    snprintf(s_state.message, sizeof(s_state.message), "Wi-Fi connect start failed");
                    unlock_state();
                    s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(RETRY_IDLE_MS);
                }
            }
            memset(retry_password, 0, sizeof(retry_password));
        }
    }
}

static void json_escape(char *dest, size_t capacity, const uint8_t *source)
{
    size_t n = 0;
    for (size_t i = 0; i < 32 && source[i] && n + 7 < capacity; ++i) {
        unsigned char c = source[i];
        if (c == '"' || c == '\\') { dest[n++] = '\\'; dest[n++] = (char)c; }
        else if (c >= 32 && c < 127) dest[n++] = (char)c;
        else if (c >= 128) {
            size_t bytes = c >= 0xF0 && c <= 0xF4 ? 4 :
                           c >= 0xE0 && c <= 0xEF ? 3 :
                           c >= 0xC2 && c <= 0xDF ? 2 : 0;
            bool valid = bytes > 0 && i + bytes <= 32;
            for (size_t j = 1; valid && j < bytes; j++)
                valid = (source[i + j] & 0xC0) == 0x80;
            if (valid) {
                for (size_t j = 0; j < bytes; j++) dest[n++] = (char)source[i + j];
                i += bytes - 1;
            } else dest[n++] = '?';
        } else n += (size_t)snprintf(dest + n, capacity - n, "\\u%04x", c);
    }
    dest[n] = '\0';
}

static esp_err_t send_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Content-Type-Options", "nosniff");
    httpd_resp_set_hdr(req, "Content-Security-Policy", "default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; base-uri 'none'; form-action 'self'; frame-ancestors 'none'");
    return httpd_resp_send(req, (const char *)setup_html_start,
                           setup_html_end - setup_html_start - 1);
}

static esp_err_t status_handler(httpd_req_t *req)
{
    network_state_t state;
    lock_state(); state = s_state; unlock_state();
    char response[704], escaped_ssid[240], escaped_message[240];
    json_escape(escaped_ssid, sizeof(escaped_ssid), (const uint8_t *)state.ssid);
    json_escape(escaped_message, sizeof(escaped_message), (const uint8_t *)state.message);
    snprintf(response, sizeof(response),
        "{\"connected\":%s,\"connecting\":%s,\"configured\":%s,"
        "\"server_verified\":%s,\"setup_active\":%s,\"saved_network\":%s,"
        "\"ip\":\"%.15s\",\"setup_ssid\":\"%.32s\",\"ssid\":\"%s\","
        "\"message\":\"%s\"}",
        state.connected ? "true" : "false", state.connecting ? "true" : "false",
        state.configured ? "true" : "false", state.server_verified ? "true" : "false",
        state.ap_active ? "true" : "false", state.saved ? "true" : "false",
        state.ip, state.ap_ssid, escaped_ssid, escaped_message);
    return send_json(req, response);
}

static esp_err_t scan_result_handler(httpd_req_t *req)
{
    network_state_t state;
    lock_state(); state = s_state; unlock_state();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char header[64];
    snprintf(header, sizeof(header), "{\"scanning\":%s,\"networks\":[", state.scanning ? "true" : "false");
    httpd_resp_send_chunk(req, header, HTTPD_RESP_USE_STRLEN);
    for (unsigned i = 0; i < state.scan_count; i++) {
        char escaped[200], item[256];
        json_escape(escaped, sizeof(escaped), state.scans[i].ssid);
        snprintf(item, sizeof(item), "%s{\"ssid\":\"%s\",\"rssi\":%d,\"secure\":%s}",
                 i ? "," : "", escaped, state.scans[i].rssi,
                 state.scans[i].authmode == WIFI_AUTH_OPEN ? "false" : "true");
        httpd_resp_send_chunk(req, item, HTTPD_RESP_USE_STRLEN);
    }
    httpd_resp_send_chunk(req, "]}", HTTPD_RESP_USE_STRLEN);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static bool authorized(httpd_req_t *req)
{
    size_t length = httpd_req_get_hdr_value_len(req, "X-SLIDE-Key");
    if (length != SLIDE_SETUP_PASSWORD_LENGTH) return false;
    char provided[sizeof(SLIDE_SETUP_PASSWORD)] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-SLIDE-Key", provided, sizeof(provided)) != ESP_OK)
        return false;
    unsigned difference = 0;
    for (size_t i = 0; i < SLIDE_SETUP_PASSWORD_LENGTH; i++)
        difference |= (unsigned)(provided[i] ^ SLIDE_SETUP_PASSWORD[i]);
    memset(provided, 0, sizeof(provided));
    return difference == 0;
}

static int from_hex(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool form_value(const char *body, const char *key, char *out, size_t capacity)
{
    const size_t key_len = strlen(key);
    for (const char *part = body; *part; ) {
        if (strncmp(part, key, key_len) == 0 && part[key_len] == '=') {
            const char *src = part + key_len + 1;
            size_t used = 0;
            while (*src && *src != '&') {
                unsigned char c = (unsigned char)*src++;
                if (c == '+') c = ' ';
                else if (c == '%') {
                    int hi = from_hex(src[0]), lo = src[0] && src[1] ? from_hex(src[1]) : -1;
                    if (hi < 0 || lo < 0) return false;
                    c = (unsigned char)((hi << 4) | lo);
                    src += 2;
                }
                if (c == 0 || c < 32 || used + 1 >= capacity) return false;
                out[used++] = (char)c;
            }
            out[used] = '\0';
            return true;
        }
        const char *next = strchr(part, '&');
        if (!next) break;
        part = next + 1;
    }
    return false;
}

static esp_err_t management_handler(httpd_req_t *req)
{
    if (!authorized(req)) return httpd_resp_send_err(req, HTTPD_401_UNAUTHORIZED, "Setup key required");
    if (strcmp(req->uri, "/api/gsm/test") == 0) {
        if (!slide_gsm_test_sms()) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "GSM disabled or queue full");
        }
        return send_json(req, "{\"queued\":true}");
    }
    command_t command = {0};
    if (strcmp(req->uri, "/api/setup") == 0) command.type = CMD_SETUP;
    else if (strcmp(req->uri, "/api/scan") == 0) command.type = CMD_SCAN;
    else if (strcmp(req->uri, "/api/wifi") == 0) {
        command.type = CMD_CREDENTIALS;
        if (req->content_len <= 0 || req->content_len > 512)
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid form size");
        char body[513] = {0};
        int remaining = req->content_len, position = 0;
        while (remaining > 0) {
            int got = httpd_req_recv(req, body + position, remaining);
            if (got <= 0) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Incomplete form");
            remaining -= got; position += got;
        }
        if (!form_value(body, "ssid", command.ssid, sizeof(command.ssid)) ||
            !form_value(body, "password", command.password, sizeof(command.password)) ||
            !form_value(body, "endpoint", command.endpoint, sizeof(command.endpoint)) ||
            !command.ssid[0] ||
            (command.password[0] && (strlen(command.password) < 8 || strlen(command.password) > 63)) ||
            !valid_endpoint(command.endpoint)) {
            memset(body, 0, sizeof(body));
            memset(command.password, 0, sizeof(command.password));
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid SSID, Wi-Fi password, or HTTPS endpoint");
        }
        memset(body, 0, sizeof(body));
    } else return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Unknown setup action");
    bool queued = xQueueSend(s_commands, &command, 0) == pdTRUE;
    memset(command.password, 0, sizeof(command.password));
    if (!queued) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "Network manager busy");
    }
    return send_json(req, "{\"accepted\":true}");
}

static void register_get(const char *uri, esp_err_t (*handler)(httpd_req_t *))
{
    httpd_uri_t route = { .uri = uri, .method = HTTP_GET, .handler = handler };
    esp_err_t err = httpd_register_uri_handler(s_server, &route);
    if (err != ESP_OK) ESP_LOGE(TAG, "HTTP route %s: %s", uri, esp_err_to_name(err));
}
static void register_post(const char *uri)
{
    httpd_uri_t route = { .uri = uri, .method = HTTP_POST, .handler = management_handler };
    esp_err_t err = httpd_register_uri_handler(s_server, &route);
    if (err != ESP_OK) ESP_LOGE(TAG, "HTTP route %s: %s", uri, esp_err_to_name(err));
}

static void start_setup_server(void)
{
    if (s_server) return;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 7;
    config.stack_size = 6144;
    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        s_server = NULL;
        ESP_LOGE(TAG, "Setup HTTP server start failed: %s", esp_err_to_name(err));
        return;
    }
    register_get("/", index_handler);
    register_get("/api/status", status_handler);
    register_get("/api/scan", scan_result_handler);
    register_post("/api/setup");
    register_post("/api/scan");
    register_post("/api/wifi");
    register_post("/api/gsm/test");
}

static void stop_setup_server(void)
{
    if (!s_server) return;
    esp_err_t err = httpd_stop(s_server);
    if (err == ESP_OK) s_server = NULL;
    else ESP_LOGW(TAG, "Setup HTTP server stop failed: %s", esp_err_to_name(err));
}

void slide_network_lcd_snapshot(slide_network_lcd_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    lock_state();
    out->ready = s_state.ready;
    out->connected = s_state.connected;
    out->connecting = s_state.connecting;
    out->setup_active = s_state.ap_active;
    snprintf(out->ip, sizeof(out->ip), "%s", s_state.ip);
    snprintf(out->setup_ssid, sizeof(out->setup_ssid), "%s", s_state.ap_ssid);
    snprintf(out->setup_key, sizeof(out->setup_key), "%s", SLIDE_SETUP_PASSWORD);
    unlock_state();
}

void slide_network_upload_snapshot(slide_network_upload_config_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_lock) return;
    lock_state();
    const bool candidate = s_candidate;
    const char *endpoint = candidate ? s_candidate_endpoint : s_saved_endpoint;
    out->ready = s_state.ready && s_state.connected && endpoint[0] != '\0';
    out->server_verified = s_state.server_verified;
    out->candidate = candidate;
    out->generation = s_config_generation;
    snprintf(out->api_base, sizeof(out->api_base), "%s", endpoint);
    snprintf(out->device_id, sizeof(out->device_id), "%s", SLIDE_DEVICE_ID);
    snprintf(out->device_token, sizeof(out->device_token), "%s", SLIDE_DEVICE_TOKEN);
    unlock_state();
}

void slide_network_server_verification_result(uint32_t generation, bool verified,
                                              const char *message)
{
    if (!s_commands) return;
    command_t command = {0};
    command.type = CMD_SERVER_RESULT;
    command.verified = verified;
    command.generation = generation;
    snprintf(command.message, sizeof(command.message), "%s",
             message ? message : (verified ? "Server verified" : "Server verification failed"));
    if (xQueueSend(s_commands, &command, 0) != pdTRUE)
        ESP_LOGW(TAG, "Server verification result queue full");
}

void slide_network_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) { ESP_LOGE(TAG, "NVS unavailable: %s", esp_err_to_name(err)); return; }
    s_lock = xSemaphoreCreateMutex();
    s_commands = xQueueCreate(16, sizeof(command_t));
    if (!s_lock || !s_commands) { ESP_LOGE(TAG, "Network allocation failed"); return; }
    nvs_handle_t nvs;
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err != ESP_OK) { ESP_LOGE(TAG, "NVS open failed: %s", esp_err_to_name(err)); return; }
    size_t length = sizeof(s_saved_ssid);
    if (nvs_get_str(nvs, "sta_ssid", s_saved_ssid, &length) == ESP_OK && s_saved_ssid[0]) {
        length = sizeof(s_saved_password);
        if (nvs_get_str(nvs, "sta_pass", s_saved_password, &length) == ESP_OK) s_state.saved = true;
    }
    length = sizeof(s_saved_endpoint);
    if (nvs_get_str(nvs, "api_base", s_saved_endpoint, &length) != ESP_OK ||
        !valid_endpoint(s_saved_endpoint)) s_saved_endpoint[0] = '\0';
    nvs_close(nvs);
    s_state.configured = s_state.saved && s_saved_endpoint[0] != '\0';
    s_config_generation = 1;

    err = esp_netif_init();
    if (err == ESP_OK) err = esp_event_loop_create_default();
    if (err != ESP_OK) { ESP_LOGE(TAG, "Network core initialization: %s", esp_err_to_name(err)); return; }
    s_sta_netif = esp_netif_create_default_wifi_sta();
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    if (!s_sta_netif || !ap_netif) { ESP_LOGE(TAG, "Network interface allocation failed"); return; }
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init);
    if (err == ESP_OK) err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    // Configure the AP interface while AP mode is enabled, even on a saved
    // configuration. A configured device then starts in STA-only mode; the
    // stored AP config is available if recovery mode is needed later.
    if (err == ESP_OK) err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Wi-Fi init: %s", esp_err_to_name(err)); return; }
    uint8_t mac[6];
    err = esp_wifi_get_mac(WIFI_IF_AP, mac);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Wi-Fi MAC unavailable"); return; }
    snprintf(s_state.ap_ssid, sizeof(s_state.ap_ssid), "SLIDE-SETUP-%02X%02X", mac[4], mac[5]);
    wifi_config_t ap = {0};
    const size_t ap_ssid_len = strlen(s_state.ap_ssid);
    if (ap_ssid_len == 0 || ap_ssid_len > sizeof(ap.ap.ssid)) {
        ESP_LOGE(TAG, "Generated setup SSID has invalid length");
        return;
    }
    memcpy(ap.ap.ssid, s_state.ap_ssid, ap_ssid_len);
    ap.ap.ssid_len = (uint8_t)ap_ssid_len;
    memcpy(ap.ap.password, SLIDE_SETUP_PASSWORD, sizeof(SLIDE_SETUP_PASSWORD));
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.max_connection = 2;
    ap.ap.channel = 1;
    err = esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (err != ESP_OK) { ESP_LOGE(TAG, "Protected AP configuration: %s", esp_err_to_name(err)); return; }
    if (s_state.configured) {
        err = esp_wifi_set_mode(WIFI_MODE_STA);
        if (err != ESP_OK) { ESP_LOGE(TAG, "Configured station mode: %s", esp_err_to_name(err)); return; }
    }
    esp_event_handler_instance_t wifi_handler, ip_handler;
    err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, event_handler, NULL, &wifi_handler);
    if (err == ESP_OK) err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event_handler, NULL, &ip_handler);
    if (err == ESP_OK) err = esp_wifi_start();
    if (err != ESP_OK) { ESP_LOGE(TAG, "Wi-Fi start: %s", esp_err_to_name(err)); return; }
    s_state.ready = true;
    s_state.ap_active = !s_state.configured;
    snprintf(s_state.message, sizeof(s_state.message), "%s", s_state.saved ? "Connecting to saved network" : "Setup mode ready");
    if (s_state.saved) {
        err = connect_station(s_saved_ssid, s_saved_password);
        if (err != ESP_OK) { set_ap(true); s_retry_at = xTaskGetTickCount() + pdMS_TO_TICKS(RETRY_IDLE_MS); }
    } else ESP_LOGI(TAG, "First boot setup: connect to %s, then open http://192.168.4.1", s_state.ap_ssid);
    if (s_state.ap_active) start_setup_server();
    if (xTaskCreate(network_task, "network_task", 6144, NULL, 3, NULL) != pdPASS)
        ESP_LOGE(TAG, "Network manager task allocation failed");
}
