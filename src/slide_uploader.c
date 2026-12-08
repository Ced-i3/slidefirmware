#include "slide_uploader.h"

#include "slide_alerts.h"
#include "slide_local_secret.h"
#include "slide_network.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_sntp.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "SLIDE_UPLOAD"
#define HTTP_TIMEOUT_MS 8000
#define UPLOAD_PERIOD_MS 2500
#define COMMAND_PERIOD_MS 5000
#define VERIFY_RETRY_MS 30000
#define EVENT_RETRY_MAX_MS 60000

typedef struct {
    char body[512];
    size_t length;
} response_capture_t;

typedef struct {
    bool active;
    char id[40];
    char kind[32];
    char final_result[12];
    char message[120];
} command_state_t;

static TaskHandle_t s_task;
static char s_boot_id[25];
static uint32_t s_sequence;
static uint32_t s_event_retry_count;
static bool s_has_upload_success;
static int64_t s_last_upload_success_uptime_ms;
static bool s_sntp_started;
static command_state_t s_command;

static void notify_upload_task(void)
{
    if (s_task) xTaskNotifyGive(s_task);
}

static esp_err_t capture_http_event(esp_http_client_event_t *event)
{
    response_capture_t *capture = event->user_data;
    if (capture && event->event_id == HTTP_EVENT_ON_DATA && event->data && event->data_len > 0) {
        size_t available = sizeof(capture->body) - 1 - capture->length;
        size_t copy = (size_t)event->data_len < available ? (size_t)event->data_len : available;
        if (copy) {
            memcpy(capture->body + capture->length, event->data, copy);
            capture->length += copy;
            capture->body[capture->length] = '\0';
        }
    }
    return ESP_OK;
}

static bool time_ready(void)
{
    time_t now = time(NULL);
    if (now >= 1760000000) return true;
    if (!s_sntp_started) {
        esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
        esp_sntp_setservername(0, "pool.ntp.org");
        esp_sntp_init();
        s_sntp_started = true;
        ESP_LOGI(TAG, "Waiting for network time before authenticated TLS");
    }
    return false;
}

static bool format_time(char *out, size_t capacity, int64_t epoch_seconds)
{
    if (epoch_seconds < 1760000000 || epoch_seconds > 4102444800LL) return false;
    time_t value = (time_t)epoch_seconds;
    struct tm utc;
    if (!gmtime_r(&value, &utc)) return false;
    return strftime(out, capacity, "%Y-%m-%dT%H:%M:%SZ", &utc) > 0;
}

static bool endpoint_url(const char *base, const char *path, char *out, size_t capacity)
{
    if (!base || !path || strncmp(base, "https://", 8) != 0) return false;
    size_t length = strlen(base);
    const bool slash = length > 0 && base[length - 1] == '/';
    int written = snprintf(out, capacity, "%s%s%s", base, slash ? "" : "/",
                           path[0] == '/' ? path + 1 : path);
    return written > 0 && (size_t)written < capacity;
}

static int request(const slide_network_upload_config_t *config, const char *path,
                   esp_http_client_method_t method, const char *body,
                   response_capture_t *capture)
{
    char url[220], authorization[140];
    if (!endpoint_url(config->api_base, path, url, sizeof(url))) return -1;
    snprintf(authorization, sizeof(authorization), "Bearer %s", config->device_token);
    esp_http_client_config_t http_config = {
        .url = url,
        .timeout_ms = HTTP_TIMEOUT_MS,
        .event_handler = capture_http_event,
        .user_data = capture,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .disable_auto_redirect = true,
        .keep_alive_enable = false,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_config);
    if (!client) { memset(authorization, 0, sizeof(authorization)); return -1; }
    esp_http_client_set_method(client, method);
    esp_http_client_set_header(client, "Authorization", authorization);
    esp_http_client_set_header(client, "X-SLIDE-Device", config->device_id);
    if (method == HTTP_METHOD_POST) {
        esp_http_client_set_header(client, "Content-Type", "application/json");
        esp_http_client_set_post_field(client, body ? body : "", body ? (int)strlen(body) : 0);
    }
    esp_err_t err = esp_http_client_perform(client);
    int status = err == ESP_OK ? esp_http_client_get_status_code(client) : -1;
    esp_http_client_cleanup(client);
    memset(authorization, 0, sizeof(authorization));
    memset(url, 0, sizeof(url));
    return status;
}

static cJSON *parse_section(const char *section, char *buffer, size_t capacity)
{
    size_t length = slide_dashboard_json(buffer, capacity, section);
    if (!length) return NULL;
    buffer[length] = '\0';
    return cJSON_Parse(buffer);
}

static void add_optional_number(cJSON *object, const char *name, double value, bool valid)
{
    if (valid && isfinite(value)) cJSON_AddNumberToObject(object, name, value);
    else cJSON_AddNullToObject(object, name);
}

static char *make_telemetry(uint32_t sequence)
{
    char readings_text[1200], sensors_text[320];
    cJSON *readings = parse_section("telemetry_readings", readings_text, sizeof(readings_text));
    cJSON *sensors = parse_section("sensors", sensors_text, sizeof(sensors_text));
    if (!readings || !sensors) { cJSON_Delete(readings); cJSON_Delete(sensors); return NULL; }

    slide_alerts_data_snapshot_t state;
    slide_alerts_data_snapshot(&state);
    cJSON *root = cJSON_CreateObject();
    cJSON *health = cJSON_CreateObject();
    cJSON *gps = cJSON_CreateObject();
    cJSON *calibration = cJSON_CreateObject();
    cJSON *settings = cJSON_CreateObject();
    cJSON *delivery = cJSON_CreateObject();
    if (!root || !health || !gps || !calibration || !settings || !delivery) goto fail;

    cJSON_AddNumberToObject(root, "schema_version", 1);
    cJSON_AddStringToObject(root, "device_id", SLIDE_DEVICE_ID);
    cJSON_AddStringToObject(root, "boot_id", s_boot_id);
    cJSON_AddNumberToObject(root, "sequence", sequence);
    int64_t uptime_ms = esp_timer_get_time() / 1000;
    cJSON_AddNumberToObject(root, "observed_uptime_ms", (double)uptime_ms);
    char observed_at[32];
    if (format_time(observed_at, sizeof(observed_at), time(NULL)))
        cJSON_AddStringToObject(root, "observed_at", observed_at);
    else cJSON_AddNullToObject(root, "observed_at");
    cJSON_AddItemToObject(root, "readings", readings); readings = NULL;

    const char *mpu = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(sensors, "mpu"));
    const char *soil = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(sensors, "soil"));
    const char *rain = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(sensors, "rain"));
    const char *dht = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(sensors, "dht11"));
    cJSON_AddStringToObject(health, "mpu", mpu ? mpu : "INITIALIZING");
    cJSON_AddStringToObject(health, "soil", soil ? soil : "INITIALIZING");
    cJSON_AddStringToObject(health, "rain", rain ? rain : "INITIALIZING");
    cJSON_AddStringToObject(health, "dht11", dht ? dht : "INITIALIZING");
    cJSON_AddBoolToObject(health, "baseline_calibrated", state.baseline_valid);
    cJSON_AddBoolToObject(health, "test_mode", state.test_mode);
    cJSON_AddItemToObject(root, "health", health); health = NULL;

    cJSON_AddStringToObject(gps, "status", state.gps_status);
    add_optional_number(gps, "latitude", state.latitude, state.fix_age_s >= 0 && strcmp(state.gps_status, "UNAVAILABLE") != 0);
    add_optional_number(gps, "longitude", state.longitude, state.fix_age_s >= 0 && strcmp(state.gps_status, "UNAVAILABLE") != 0);
    cJSON_AddNumberToObject(gps, "satellites", state.satellites);
    add_optional_number(gps, "fix_age_s", (double)state.fix_age_s, state.fix_age_s >= 0);
    cJSON_AddItemToObject(root, "gps", gps); gps = NULL;

    cJSON_AddNumberToObject(delivery, "event_queue_depth", state.event_queue_depth);
    cJSON_AddNumberToObject(delivery, "event_queue_discarded", state.event_queue_discarded);
    cJSON_AddNumberToObject(delivery, "event_retry_count", s_event_retry_count);
    if (s_has_upload_success)
        cJSON_AddNumberToObject(delivery, "last_success_uptime_ms", (double)s_last_upload_success_uptime_ms);
    else cJSON_AddNullToObject(delivery, "last_success_uptime_ms");
    cJSON_AddItemToObject(root, "delivery", delivery); delivery = NULL;

    cJSON_AddBoolToObject(calibration, "baseline_valid", state.baseline_valid);
    cJSON_AddBoolToObject(calibration, "calibrating", state.calibrating);
    cJSON_AddNumberToObject(calibration, "samples", state.calibration_samples);
    cJSON_AddStringToObject(calibration, "reason", state.calibration_reason);
    cJSON *bias = cJSON_CreateArray();
    for (int i = 0; i < 3; ++i) cJSON_AddItemToArray(bias, cJSON_CreateNumber(state.gyro_bias[i]));
    cJSON_AddItemToObject(calibration, "gyro_bias_dps", bias);
    for (int i = 0; i < 2; ++i) {
        cJSON *adc = cJSON_CreateObject();
        if (!adc) goto fail;
        cJSON_AddBoolToObject(adc, "valid", state.adc_valid[i]);
        cJSON_AddNumberToObject(adc, "dry", state.adc_dry[i]);
        cJSON_AddNumberToObject(adc, "wet", state.adc_wet[i]);
        cJSON_AddItemToObject(calibration, i == 0 ? "soil" : "rain", adc);
    }
    cJSON_AddItemToObject(root, "calibration", calibration); calibration = NULL;

    cJSON_AddBoolToObject(settings, "test_mode", state.test_mode);
    cJSON *tilt_threshold = cJSON_CreateArray(), *tilt_duration = cJSON_CreateArray();
    cJSON *adc_threshold = cJSON_CreateArray(), *adc_duration = cJSON_CreateArray();
    cJSON *adc_enabled = cJSON_CreateArray();
    for (int i = 0; i < 3; ++i) {
        cJSON_AddItemToArray(tilt_threshold, cJSON_CreateNumber(state.tilt_threshold[i]));
        cJSON_AddItemToArray(tilt_duration, cJSON_CreateNumber(state.tilt_duration_s[i]));
    }
    for (int i = 0; i < 2; ++i) {
        cJSON_AddItemToArray(adc_threshold, cJSON_CreateNumber(state.adc_threshold[i]));
        cJSON_AddItemToArray(adc_duration, cJSON_CreateNumber(state.adc_duration_s[i]));
        cJSON_AddItemToArray(adc_enabled, cJSON_CreateBool(state.adc_enabled[i]));
    }
    cJSON_AddItemToObject(settings, "tilt_threshold", tilt_threshold);
    cJSON_AddItemToObject(settings, "tilt_duration_s", tilt_duration);
    cJSON_AddItemToObject(settings, "adc_threshold", adc_threshold);
    cJSON_AddItemToObject(settings, "adc_duration_s", adc_duration);
    cJSON_AddItemToObject(settings, "adc_enabled", adc_enabled);
    cJSON_AddItemToObject(root, "settings", settings); settings = NULL;

    cJSON_Delete(sensors);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return json;
fail:
    cJSON_Delete(readings); cJSON_Delete(sensors); cJSON_Delete(root);
    cJSON_Delete(health); cJSON_Delete(gps); cJSON_Delete(calibration); cJSON_Delete(settings); cJSON_Delete(delivery);
    return NULL;
}

static void record_upload_success(void)
{
    s_has_upload_success = true;
    s_last_upload_success_uptime_ms = esp_timer_get_time() / 1000;
}

static char *make_event(const slide_alert_event_t *event, const char *event_id)
{
    int64_t uptime = esp_timer_get_time() / 1000000;
    int64_t observed_uptime = uptime;
    int64_t age = uptime >= event->created_s ? uptime - event->created_s : 0;
    char occurred_at[32];
    bool occurred_valid = format_time(occurred_at, sizeof(occurred_at), time(NULL) - age);
    cJSON *root = cJSON_CreateObject();
    cJSON *payload = cJSON_CreateObject();
    if (!root || !payload) { cJSON_Delete(root); cJSON_Delete(payload); return NULL; }
    cJSON_AddNumberToObject(root, "schema_version", 1);
    cJSON_AddStringToObject(root, "device_id", SLIDE_DEVICE_ID);
    cJSON_AddStringToObject(root, "boot_id", s_boot_id);
    cJSON_AddStringToObject(root, "event_id", event_id);
    cJSON_AddNumberToObject(root, "revision", event->revision);
    cJSON_AddNumberToObject(root, "observed_uptime_s", observed_uptime);
    if (occurred_valid) cJSON_AddStringToObject(root, "occurred_at", occurred_at);
    else cJSON_AddNullToObject(root, "occurred_at");
    cJSON_AddStringToObject(payload, "severity", event->severity);
    cJSON_AddStringToObject(payload, "sensor", event->sensor);
    cJSON_AddNumberToObject(payload, "value", event->value);
    cJSON_AddNumberToObject(payload, "threshold", event->threshold);
    cJSON_AddNumberToObject(payload, "duration_s", event->duration_s);
    cJSON_AddBoolToObject(payload, "resolved", event->resolved);
    cJSON_AddBoolToObject(payload, "simulated", event->simulated);
    cJSON_AddStringToObject(payload, "gps_status", event->gps_status);
    bool gps = strcmp(event->gps_status, "UNAVAILABLE") != 0 && event->fix_age_s >= 0;
    add_optional_number(payload, "latitude", event->latitude, gps);
    add_optional_number(payload, "longitude", event->longitude, gps);
    cJSON_AddNumberToObject(payload, "satellites", event->satellites);
    add_optional_number(payload, "fix_age_s", (double)event->fix_age_s, event->fix_age_s >= 0);
    cJSON_AddItemToObject(root, "event", payload);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return json;
}

static bool send_verification(const slide_network_upload_config_t *config)
{
    cJSON *body = cJSON_CreateObject();
    if (!body) return false;
    cJSON_AddNumberToObject(body, "schema_version", 1);
    cJSON_AddStringToObject(body, "device_id", config->device_id);
    cJSON_AddStringToObject(body, "boot_id", s_boot_id);
    char *json = cJSON_PrintUnformatted(body);
    cJSON_Delete(body);
    if (!json) return false;
    response_capture_t response = {0};
    int status = request(config, "/device/verify", HTTP_METHOD_POST, json, &response);
    cJSON_free(json);
    bool verified = status == 200 && strstr(response.body, "\"verified\":true") != NULL;
    slide_network_server_verification_result(config->generation, verified,
        verified ? "HTTPS server verified" : status < 0 ? "HTTPS server is unreachable" : "HTTPS authentication or endpoint check failed");
    if (verified) ESP_LOGI(TAG, "Authenticated HTTPS service verified");
    else ESP_LOGW(TAG, "HTTPS verification did not succeed (HTTP status %d)", status);
    return verified;
}

static bool send_telemetry(const slide_network_upload_config_t *config)
{
    char *json = make_telemetry(++s_sequence);
    if (!json) { ESP_LOGW(TAG, "Telemetry snapshot could not be serialized"); return false; }
    int status = request(config, "/device/telemetry", HTTP_METHOD_POST, json, NULL);
    cJSON_free(json);
    if (status == 202) { record_upload_success(); return true; }
    ESP_LOGW(TAG, "Telemetry upload failed (HTTP status %d)", status);
    return false;
}

static bool send_event(const slide_network_upload_config_t *config,
                       const slide_alert_event_t *event, const char *id)
{
    char *json = make_event(event, id);
    if (!json) {
        if (s_event_retry_count < UINT32_MAX) ++s_event_retry_count;
        return false;
    }
    int status = request(config, "/device/alerts", HTTP_METHOD_POST, json, NULL);
    cJSON_free(json);
    if (status == 202) { record_upload_success(); return true; }
    if (s_event_retry_count < UINT32_MAX) ++s_event_retry_count;
    ESP_LOGW(TAG, "Alert event upload failed (HTTP status %d)", status);
    return false;
}

static bool field_integer(cJSON *object, const char *key, int min, int max, int *value)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble) ||
        floor(item->valuedouble) != item->valuedouble || item->valuedouble < min || item->valuedouble > max)
        return false;
    *value = item->valueint;
    return true;
}

static bool command_body(const char *kind, cJSON *payload, char *path, size_t path_cap,
                         char *form, size_t form_cap)
{
    cJSON *route = cJSON_GetObjectItemCaseSensitive(payload, "path");
    cJSON *data = cJSON_GetObjectItemCaseSensitive(payload, "body");
    if (!cJSON_IsString(route) || !cJSON_IsObject(data)) return false;
    int a, b, c, d, e, f;
    if (!strcmp(kind, "calibrate_mpu") && !strcmp(route->valuestring, "/api/calibrate/mpu")) {
        snprintf(path, path_cap, "%s", route->valuestring); form[0] = '\0'; return true;
    }
    if (!strcmp(kind, "set_test_mode") && !strcmp(route->valuestring, "/api/test-mode") &&
        field_integer(data, "enabled", 0, 1, &a)) {
        snprintf(path, path_cap, "%s", route->valuestring);
        snprintf(form, form_cap, "enabled=%d", a); return true;
    }
    if (!strcmp(kind, "record_adc_endpoint") && !strcmp(route->valuestring, "/api/calibrate/adc") &&
        field_integer(data, "sensor", 0, 1, &a) && field_integer(data, "wet", 0, 1, &b)) {
        snprintf(path, path_cap, "%s", route->valuestring);
        snprintf(form, form_cap, "sensor=%d&wet=%d", a, b); return true;
    }
    if (!strcmp(kind, "set_tilt_thresholds") && !strcmp(route->valuestring, "/api/settings/tilt") &&
        field_integer(data, "caution", 3, 89, &a) && field_integer(data, "warning", 4, 90, &b) &&
        field_integer(data, "critical", 5, 90, &c) && field_integer(data, "caution_s", 1, 3600, &d) &&
        field_integer(data, "warning_s", 1, 3600, &e) && field_integer(data, "critical_s", 1, 3600, &f)) {
        snprintf(path, path_cap, "%s", route->valuestring);
        snprintf(form, form_cap, "caution=%d&warning=%d&critical=%d&caution_s=%d&warning_s=%d&critical_s=%d", a,b,c,d,e,f);
        return true;
    }
    if (!strcmp(kind, "set_adc_settings") && !strcmp(route->valuestring, "/api/settings/adc") &&
        field_integer(data, "sensor", 0, 1, &a) && field_integer(data, "threshold", 1, 100, &b) &&
        field_integer(data, "seconds", 1, 3600, &c) && field_integer(data, "enabled", 0, 1, &d)) {
        snprintf(path, path_cap, "%s", route->valuestring);
        snprintf(form, form_cap, "sensor=%d&threshold=%d&seconds=%d&enabled=%d", a,b,c,d); return true;
    }
    return false;
}

static bool send_command_result(const slide_network_upload_config_t *config,
                                const char *result, const char *message)
{
    cJSON *body = cJSON_CreateObject();
    if (!body) return false;
    cJSON_AddStringToObject(body, "command_id", s_command.id);
    cJSON_AddStringToObject(body, "boot_id", s_boot_id);
    cJSON_AddStringToObject(body, "result", result);
    cJSON_AddStringToObject(body, "message", message);
    char *json = cJSON_PrintUnformatted(body);
    cJSON_Delete(body);
    if (!json) return false;
    int status = request(config, "/device/commands/result", HTTP_METHOD_POST, json, NULL);
    cJSON_free(json);
    if (status == 200) { memset(&s_command, 0, sizeof(s_command)); return true; }
    ESP_LOGW(TAG, "Maintenance result upload failed (HTTP status %d)", status);
    return false;
}

static bool process_command(const slide_network_upload_config_t *config, cJSON *command)
{
    cJSON *id = cJSON_GetObjectItemCaseSensitive(command, "id");
    cJSON *kind = cJSON_GetObjectItemCaseSensitive(command, "kind");
    cJSON *payload = cJSON_GetObjectItemCaseSensitive(command, "payload");
    if (!cJSON_IsString(id) || !cJSON_IsString(kind) || !cJSON_IsObject(payload)) return false;
    if (s_command.active && !strcmp(s_command.id, id->valuestring)) return true;
    if (s_command.active) return true;

    char path[48], form[256], answer[128];
    bool valid = command_body(kind->valuestring, payload, path, sizeof(path), form, sizeof(form));
    bool accepted = valid && slide_alerts_command(path, form, answer, sizeof(answer));
    snprintf(s_command.id, sizeof(s_command.id), "%s", id->valuestring);
    snprintf(s_command.kind, sizeof(s_command.kind), "%s", kind->valuestring);
    s_command.active = true;
    if (!accepted) {
        snprintf(s_command.final_result, sizeof(s_command.final_result), "failed");
        snprintf(s_command.message, sizeof(s_command.message), "%s", valid ? "Device rejected command" : "Unsupported command");
        return send_command_result(config, s_command.final_result, s_command.message);
    }
    if (strcmp(kind->valuestring, "calibrate_mpu") != 0) {
        snprintf(s_command.final_result, sizeof(s_command.final_result), "succeeded");
        snprintf(s_command.message, sizeof(s_command.message), "Applied on device");
        return send_command_result(config, s_command.final_result, s_command.message);
    }
    snprintf(s_command.message, sizeof(s_command.message), "MPU baseline calibration started");
    return true;
}

static void finish_pending_command(const slide_network_upload_config_t *config)
{
    if (!s_command.active) return;
    if (!s_command.final_result[0]) {
        slide_alerts_data_snapshot_t snapshot;
        slide_alerts_data_snapshot(&snapshot);
        if (snapshot.calibrating) return;
        const bool success = snapshot.baseline_valid &&
            !strcmp(snapshot.calibration_reason, "Stable baseline saved");
        snprintf(s_command.final_result, sizeof(s_command.final_result), "%s", success ? "succeeded" : "failed");
        snprintf(s_command.message, sizeof(s_command.message), "%s", snapshot.calibration_reason);
    }
    (void)send_command_result(config, s_command.final_result, s_command.message);
}

static void poll_commands(const slide_network_upload_config_t *config)
{
    if (s_command.active) { finish_pending_command(config); return; }
    char path[96];
    snprintf(path, sizeof(path), "/device/commands?boot_id=%s", s_boot_id);
    response_capture_t response = {0};
    int status = request(config, path, HTTP_METHOD_GET, NULL, &response);
    if (status != 200) { if (status >= 0) ESP_LOGW(TAG, "Command poll failed (HTTP status %d)", status); return; }
    cJSON *root = cJSON_Parse(response.body);
    cJSON *commands = root ? cJSON_GetObjectItemCaseSensitive(root, "commands") : NULL;
    if (cJSON_IsArray(commands) && cJSON_GetArraySize(commands) > 0)
        (void)process_command(config, cJSON_GetArrayItem(commands, 0));
    cJSON_Delete(root);
}

static bool upload_one_event(const slide_network_upload_config_t *config)
{
    slide_alert_event_t event;
    if (!slide_alerts_delivery_peek(&event)) return true;
    char event_id[40];
    snprintf(event_id, sizeof(event_id), "%s-%lu", s_boot_id, (unsigned long)event.id);
    if (!send_event(config, &event, event_id)) return false;
    // If the event changed during the HTTPS request, ack leaves the newer revision queued.
    (void)slide_alerts_delivery_ack(event.id, event.revision);
    return true;
}

static uint32_t event_retry_delay(uint32_t backoff_ms)
{
    const uint32_t jitter = backoff_ms / 10;
    const uint32_t span = 2 * jitter + 1;
    return backoff_ms - jitter + (span ? esp_random() % span : 0);
}

static TickType_t next_deadline(TickType_t started_at, uint32_t interval_ms)
{
    const TickType_t interval = pdMS_TO_TICKS(interval_ms);
    const TickType_t scheduled = started_at + interval;
    const TickType_t completed = xTaskGetTickCount();
    return (int32_t)(completed - scheduled) >= 0 ? completed + interval : scheduled;
}

static void upload_task(void *arg)
{
    (void)arg;
    TickType_t verify_at = 0, telemetry_at = 0, command_at = 0, event_at = 0;
    uint32_t event_backoff_ms = UPLOAD_PERIOD_MS;
    uint32_t verify_generation = 0;
    slide_alerts_set_event_notify(notify_upload_task);
    while (true) {
        slide_network_upload_config_t config;
        slide_network_upload_snapshot(&config);
        if (!config.ready) {
            verify_at = 0; telemetry_at = 0; command_at = 0; event_at = 0;
            memset(config.device_token, 0, sizeof(config.device_token));
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
            continue;
        }
        if (verify_generation != config.generation) {
            verify_generation = config.generation;
            verify_at = 0;
        }
        if (!time_ready()) {
            memset(config.device_token, 0, sizeof(config.device_token));
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
            continue;
        }
        TickType_t now = xTaskGetTickCount();
        if (verify_at == 0 || (int32_t)(now - verify_at) >= 0) {
            bool verified = send_verification(&config);
            TickType_t completed = xTaskGetTickCount();
            config.server_verified = verified;
            verify_at = completed + pdMS_TO_TICKS(verified ? 60000 : VERIFY_RETRY_MS);
            telemetry_at = completed;
            command_at = completed + pdMS_TO_TICKS(COMMAND_PERIOD_MS);
        }
        if (config.server_verified) {
            if (telemetry_at == 0 || (int32_t)(now - telemetry_at) >= 0) {
                (void)send_telemetry(&config);
                telemetry_at = next_deadline(now, UPLOAD_PERIOD_MS);
            }
            if (event_at == 0 || (int32_t)(now - event_at) >= 0) {
                bool delivered = upload_one_event(&config);
                event_at = next_deadline(now, delivered ? UPLOAD_PERIOD_MS : event_retry_delay(event_backoff_ms));
                if (delivered) event_backoff_ms = UPLOAD_PERIOD_MS;
                else event_backoff_ms = event_backoff_ms < EVENT_RETRY_MAX_MS / 2
                    ? event_backoff_ms * 2 : EVENT_RETRY_MAX_MS;
            }
            if (command_at == 0 || (int32_t)(now - command_at) >= 0) {
                poll_commands(&config);
                command_at = next_deadline(now, COMMAND_PERIOD_MS);
            } else finish_pending_command(&config);
        }
        memset(config.device_token, 0, sizeof(config.device_token));
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) && event_backoff_ms == UPLOAD_PERIOD_MS)
            event_at = 0;
    }
}

void slide_uploader_start(void)
{
    if (s_task) return;
    uint8_t random[12];
    esp_fill_random(random, sizeof(random));
    for (size_t i = 0; i < sizeof(random); ++i)
        snprintf(s_boot_id + i * 2, sizeof(s_boot_id) - i * 2, "%02x", random[i]);
    s_boot_id[sizeof(s_boot_id) - 1] = '\0';
    if (xTaskCreate(upload_task, "slide_upload", 9216, NULL, 2, &s_task) != pdPASS) {
        s_task = NULL;
        ESP_LOGE(TAG, "Uploader task allocation failed");
        return;
    }
    ESP_LOGI(TAG, "Remote uploader task started");
}
