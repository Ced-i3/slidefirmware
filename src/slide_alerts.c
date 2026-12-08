#include "slide_alerts.h"
#include "slide_gsm.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"

#define TAG "SLIDE_ALERT"
#define HISTORY_SIZE 12
#define DELIVERY_QUEUE_SIZE 24
#define GPS_FRESH_US 15000000LL
#define MOTION_FRESH_US 1000000LL
#define CALIBRATE_US 10000000LL
#define CLEAR_US 30000000LL
#define CONFIG_MAGIC 0x534c4432UL

typedef struct {
    uint32_t magic;
    float baseline[3];
    float gyro_bias[3];
    float tilt_threshold[3];
    uint16_t tilt_seconds[3];
    int adc_dry[2], adc_wet[2];
    float adc_threshold[2];
    uint16_t adc_seconds[2];
    bool baseline_valid;
    bool adc_valid[2];
    bool adc_enabled[2];
    bool adc_dry_seen[2], adc_wet_seen[2];
} config_t;

typedef struct {
    uint32_t id;
    uint32_t revision;
    char severity[12];
    char sensor[12];
    float value, threshold;
    unsigned duration_s;
    int64_t created_s, resolved_s;
    bool acknowledged, simulated, resolved;
    double latitude, longitude;
    int satellites;
    int64_t fix_age_s;
    char gps_status[12];
} event_t;

typedef struct {
    SemaphoreHandle_t lock;
    config_t config;
    bool test_mode;
    slide_motion_t motion;
    slide_adc_t adc[2];
    int64_t adc_at_us;
    bool gps_fix;
    double latitude, longitude;
    int satellites;
    int64_t fix_us, nmea_us;
    bool calibrating, tilt_valid;
    float tilt_deg, filtered[3];
    bool filter_valid;
    int64_t calibration_start, calibration_last;
    unsigned calibration_count;
    double accel_sum[3], gyro_sum[3], gyro_sq_sum[3], magnitude_sum;
    float first_direction[3], max_direction_deg;
    char calibration_reason[80];
    int64_t tilt_since[3], clear_since;
    int64_t adc_since[2], adc_clear_since[2];
    event_t events[HISTORY_SIZE];
    unsigned event_count;
    slide_alert_event_t delivery_queue[DELIVERY_QUEUE_SIZE];
    unsigned delivery_head, delivery_count;
    uint32_t delivery_discarded;
    uint32_t next_id, active_tilt_id, active_adc_id[2], active_mpu_health_id;
} alerts_t;

static alerts_t s;
static SemaphoreHandle_t s_nvs_lock;
static slide_alert_event_notify_fn s_event_notify;
static event_t *find_event(uint32_t id);
static event_t *new_event(const char *sensor, const char *severity, float value,
                          float threshold, unsigned duration, bool simulated, int64_t now);
static void resolve(uint32_t *id, int64_t now);

static void copy_event(const event_t *source, slide_alert_event_t *destination)
{
    memset(destination, 0, sizeof(*destination));
    destination->id = source->id;
    destination->revision = source->revision;
    snprintf(destination->severity, sizeof(destination->severity), "%s", source->severity);
    snprintf(destination->sensor, sizeof(destination->sensor), "%s", source->sensor);
    destination->value = source->value;
    destination->threshold = source->threshold;
    destination->duration_s = source->duration_s;
    destination->created_s = source->created_s;
    destination->resolved_s = source->resolved_s;
    destination->simulated = source->simulated;
    destination->resolved = source->resolved;
    destination->latitude = source->latitude;
    destination->longitude = source->longitude;
    destination->satellites = source->satellites;
    destination->fix_age_s = source->fix_age_s;
    snprintf(destination->gps_status, sizeof(destination->gps_status), "%s", source->gps_status);
}

static void event_changed(event_t *event)
{
    slide_alert_event_t snapshot;
    copy_event(event, &snapshot);
    slide_gsm_alert(&snapshot);
    for (unsigned i = 0; i < s.delivery_count; ++i) {
        unsigned index = (s.delivery_head + i) % DELIVERY_QUEUE_SIZE;
        if (s.delivery_queue[index].id == snapshot.id) {
            s.delivery_queue[index] = snapshot;
            if (s_event_notify) s_event_notify();
            return;
        }
    }
    if (s.delivery_count == DELIVERY_QUEUE_SIZE) {
        s.delivery_head = (s.delivery_head + 1) % DELIVERY_QUEUE_SIZE;
        --s.delivery_count;
        if (s.delivery_discarded < UINT32_MAX) ++s.delivery_discarded;
        ESP_LOGE(TAG, "Event delivery queue full; oldest undelivered event discarded (total %lu)",
                 (unsigned long)s.delivery_discarded);
    }
    unsigned tail = (s.delivery_head + s.delivery_count) % DELIVERY_QUEUE_SIZE;
    s.delivery_queue[tail] = snapshot;
    ++s.delivery_count;
    if (s_event_notify) s_event_notify();
}

static float clampf(float x, float low, float high)
{
    return x < low ? low : x > high ? high : x;
}

static bool normalize(const float input[3], float output[3])
{
    float magnitude = sqrtf(input[0] * input[0] + input[1] * input[1] + input[2] * input[2]);
    if (!isfinite(magnitude) || magnitude < 0.01f) return false;
    for (int i = 0; i < 3; ++i) output[i] = input[i] / magnitude;
    return true;
}

static float angle(const float a[3], const float b[3])
{
    return acosf(clampf(a[0] * b[0] + a[1] * b[1] + a[2] * b[2], -1, 1)) * 57.2957795f;
}

static bool valid_config(const config_t *c)
{
    if (c->magic != CONFIG_MAGIC || !isfinite(c->tilt_threshold[0]) ||
        !isfinite(c->tilt_threshold[1]) || !isfinite(c->tilt_threshold[2]) ||
        c->tilt_threshold[0] < 2.1f ||
        c->tilt_threshold[0] >= c->tilt_threshold[1] ||
        c->tilt_threshold[1] >= c->tilt_threshold[2] || c->tilt_threshold[2] > 90) return false;
    for (int i = 0; i < 3; ++i)
        if (c->tilt_seconds[i] == 0 || c->tilt_seconds[i] > 3600) return false;
    for (int i = 0; i < 2; ++i) {
        if (!isfinite(c->adc_threshold[i]) || c->adc_threshold[i] < 1 || c->adc_threshold[i] > 100 ||
            c->adc_seconds[i] == 0 || c->adc_seconds[i] > 3600) return false;
        if (c->adc_valid[i] && (!c->adc_dry_seen[i] || !c->adc_wet_seen[i] ||
            c->adc_dry[i] < 0 || c->adc_dry[i] > 4095 ||
            c->adc_wet[i] < 0 || c->adc_wet[i] > 4095 ||
            abs(c->adc_dry[i] - c->adc_wet[i]) < 200)) return false;
    }
    if (c->baseline_valid) {
        float norm[3];
        if (!normalize(c->baseline, norm)) return false;
        for (int i = 0; i < 3; ++i)
            if (!isfinite(c->gyro_bias[i]) || fabsf(c->gyro_bias[i]) > 5) return false;
    }
    return true;
}

static bool save_config(const config_t *config)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("slide_alerts", NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, "config", config, sizeof(*config));
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err != ESP_OK) ESP_LOGE(TAG, "Calibration/settings could not be saved: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

static bool save_current_config(void)
{
    if (!s_nvs_lock) return false;
    xSemaphoreTake(s_nvs_lock, portMAX_DELAY);
    xSemaphoreTake(s.lock, portMAX_DELAY);
    config_t current = s.config;
    xSemaphoreGive(s.lock);
    bool saved = save_config(&current);
    xSemaphoreGive(s_nvs_lock);
    return saved;
}

bool slide_alerts_init(void)
{
    memset(&s, 0, sizeof(s));
    s.satellites = -1;
    s.lock = xSemaphoreCreateMutex();
    s_nvs_lock = xSemaphoreCreateMutex();
    if (!s.lock || !s_nvs_lock) {
        if (s.lock) vSemaphoreDelete(s.lock);
        if (s_nvs_lock) vSemaphoreDelete(s_nvs_lock);
        s.lock = s_nvs_lock = NULL;
        return false;
    }
    s.config = (config_t){
        .magic = CONFIG_MAGIC,
        .tilt_threshold = {3, 5, 10},
        .tilt_seconds = {10, 5, 5},
        .adc_threshold = {80, 80},
        .adc_seconds = {10, 10},
    };
    nvs_handle_t handle;
    if (nvs_open("slide_alerts", NVS_READONLY, &handle) == ESP_OK) {
        config_t saved;
        size_t size = sizeof(saved);
        if (nvs_get_blob(handle, "config", &saved, &size) == ESP_OK &&
            size == sizeof(saved) && valid_config(&saved)) s.config = saved;
        nvs_close(handle);
    }
    strcpy(s.calibration_reason, s.config.baseline_valid ? "Saved stable baseline" : "Baseline required");
    ESP_LOGI(TAG, "Experimental TEST MODE OFF at boot; baseline %s",
             s.config.baseline_valid ? "loaded" : "not calibrated");
    return true;
}

void slide_alerts_motion(const slide_motion_t *sample)
{
    if (!s.lock || !sample) return;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    s.motion = *sample;
    xSemaphoreGive(s.lock);
}

void slide_alerts_adc(slide_adc_t soil, slide_adc_t rain)
{
    if (!s.lock) return;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    s.adc[0] = soil; s.adc[1] = rain;
    s.adc_at_us = esp_timer_get_time();
    xSemaphoreGive(s.lock);
}

void slide_alerts_mpu_health(bool offline, bool unsupported)
{
    if (!s.lock) return;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    if ((offline || unsupported) && !s.active_mpu_health_id) {
        event_t *event = new_event(unsupported ? "MPU_ID" : "MPU_OFFLINE",
                                    "EQUIPMENT", 0, 0, 0, false, esp_timer_get_time());
        s.active_mpu_health_id = event->id;
        ESP_LOGW(TAG, "MPU equipment event: %s", unsupported ? "unsupported identity" : "disconnected");
    } else if ((offline || unsupported) && s.active_mpu_health_id) {
        event_t *event = find_event(s.active_mpu_health_id);
        const char *sensor = unsupported ? "MPU_ID" : "MPU_OFFLINE";
        if (event && strcmp(event->sensor, sensor) != 0) {
            snprintf(event->sensor, sizeof(event->sensor), "%s", sensor);
            ++event->revision;
            event_changed(event);
        }
    } else if (!offline && !unsupported && s.active_mpu_health_id) {
        resolve(&s.active_mpu_health_id, esp_timer_get_time());
    }
    xSemaphoreGive(s.lock);
}

void slide_alerts_gps(bool fix, double latitude, double longitude, int satellites,
                      int64_t last_fix_us, int64_t last_nmea_us)
{
    if (!s.lock) return;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    s.gps_fix = fix;
    if (last_fix_us > s.fix_us && isfinite(latitude) && isfinite(longitude) &&
        fabs(latitude) <= 90 && fabs(longitude) <= 180) {
        s.latitude = latitude; s.longitude = longitude;
        s.satellites = satellites; s.fix_us = last_fix_us;
    }
    s.nmea_us = last_nmea_us;
    xSemaphoreGive(s.lock);
}

static event_t *find_event(uint32_t id)
{
    for (unsigned i = 0; i < s.event_count; ++i)
        if (s.events[i].id == id) return &s.events[i];
    return NULL;
}

static event_t *new_event(const char *sensor, const char *severity, float value,
                          float threshold, unsigned duration, bool simulated, int64_t now)
{
    if (s.event_count == HISTORY_SIZE) {
        unsigned drop = 0;
        while (drop < HISTORY_SIZE && !s.events[drop].resolved) ++drop;
        if (drop == HISTORY_SIZE) drop = 0; // At most three live automatic alerts exist.
        memmove(&s.events[drop], &s.events[drop + 1],
                (HISTORY_SIZE - drop - 1) * sizeof(s.events[0]));
        --s.event_count;
    }
    event_t *event = &s.events[s.event_count++];
    memset(event, 0, sizeof(*event));
    event->id = ++s.next_id;
    event->revision = 1;
    snprintf(event->sensor, sizeof(event->sensor), "%s", sensor);
    snprintf(event->severity, sizeof(event->severity), "%s", severity);
    event->value = value; event->threshold = threshold;
    event->duration_s = duration; event->simulated = simulated;
    event->created_s = now / 1000000;
    event->satellites = s.satellites;
    event->fix_age_s = s.fix_us ? (now - s.fix_us) / 1000000 : -1;
    if (!s.fix_us) strcpy(event->gps_status, "UNAVAILABLE");
    else {
        event->latitude = s.latitude; event->longitude = s.longitude;
        strcpy(event->gps_status,
               s.gps_fix && now - s.fix_us <= GPS_FRESH_US ? "FRESH" : "LAST_KNOWN");
    }
    ESP_LOGW(TAG, "%s%s event #%lu: %s %.2f threshold %.2f for %us; GPS %s age %llds",
             simulated ? "SIMULATED " : "", severity, (unsigned long)event->id,
             sensor, value, threshold, duration, event->gps_status,
             (long long)event->fix_age_s);
    event_changed(event);
    return event;
}

static void resolve(uint32_t *id, int64_t now)
{
    event_t *event = find_event(*id);
    if (event && !event->resolved) {
        event->resolved = true;
        event->resolved_s = now / 1000000;
        ++event->revision;
        event_changed(event);
        ESP_LOGI(TAG, "Event #%lu resolved", (unsigned long)event->id);
    }
    *id = 0;
}

static void calibration_fail(const char *reason)
{
    s.calibrating = false;
    snprintf(s.calibration_reason, sizeof(s.calibration_reason), "%s", reason);
    ESP_LOGW(TAG, "MPU calibration failed: %s", reason);
}

static void calibration_step(int64_t now)
{
    if (!s.calibrating) return;
    if (!s.motion.valid || now - s.motion.at_us > MOTION_FRESH_US ||
        s.motion.at_us <= s.calibration_last) {
        if (now - s.calibration_last > MOTION_FRESH_US) calibration_fail("MPU sample missing or stale");
        return;
    }
    s.calibration_last = s.motion.at_us;
    float direction[3];
    if (!normalize(s.motion.accel, direction)) {
        calibration_fail("Invalid acceleration magnitude"); return;
    }
    const float mag = sqrtf(s.motion.accel[0] * s.motion.accel[0] +
                            s.motion.accel[1] * s.motion.accel[1] +
                            s.motion.accel[2] * s.motion.accel[2]);
    if (mag < 0.75f || mag > 1.25f) {
        calibration_fail("Acceleration outside 0.75-1.25 g"); return;
    }
    if (s.calibration_count == 0) memcpy(s.first_direction, direction, sizeof(direction));
    float deviation = angle(direction, s.first_direction);
    if (deviation > s.max_direction_deg) s.max_direction_deg = deviation;
    for (int i = 0; i < 3; ++i) {
        s.accel_sum[i] += direction[i];
        s.gyro_sum[i] += s.motion.gyro[i];
        s.gyro_sq_sum[i] += (double)s.motion.gyro[i] * s.motion.gyro[i];
    }
    s.magnitude_sum += mag;
    ++s.calibration_count;
    if (now - s.calibration_start < CALIBRATE_US) return;
    if (s.calibration_count < 40 || s.max_direction_deg > 2.0f) {
        calibration_fail("Motion detected or fewer than 40 fresh samples"); return;
    }
    float baseline[3], bias[3];
    for (int i = 0; i < 3; ++i) {
        baseline[i] = (float)(s.accel_sum[i] / s.calibration_count);
        bias[i] = (float)(s.gyro_sum[i] / s.calibration_count);
    }
    for (int i = 0; i < 3; ++i) {
        double variance = s.gyro_sq_sum[i] / s.calibration_count - (double)bias[i] * bias[i];
        if (variance > 1.0 || fabsf(bias[i]) > 5.0f) {
            calibration_fail(fabsf(bias[i]) > 5.0f ?
                             "Gyro zero-rate offset exceeds 5 deg/s; check sensor" :
                             "Gyro noise exceeds 1 deg/s RMS");
            ESP_LOGW(TAG, "Gyro bias candidate XYZ: %.2f %.2f %.2f deg/s", bias[0], bias[1], bias[2]);
            return;
        }
    }
    if (!normalize(baseline, s.config.baseline)) {
        calibration_fail("Mean gravity vector invalid"); return;
    }
    memcpy(s.config.gyro_bias, bias, sizeof(bias));
    s.config.baseline_valid = true;
    s.calibrating = false; s.filter_valid = false;
    strcpy(s.calibration_reason, "Stable baseline calculated; saving");
    ESP_LOGI(TAG, "MPU stable baseline %.3f %.3f %.3f, gyro bias %.2f %.2f %.2f deg/s, mean magnitude %.3f g",
             s.config.baseline[0], s.config.baseline[1], s.config.baseline[2],
             bias[0], bias[1], bias[2], s.magnitude_sum / s.calibration_count);
    // The evaluator commits after releasing the state mutex.
}

static float wetness(int index)
{
    int span = s.config.adc_wet[index] - s.config.adc_dry[index];
    if (!s.config.adc_valid[index] || !s.adc[index].valid ||
        esp_timer_get_time() - s.adc_at_us > 12000000LL || abs(span) < 200) return -1;
    return clampf(100.0f * (s.adc[index].raw - s.config.adc_dry[index]) / span, 0, 100);
}

void slide_alerts_evaluate(void)
{
    if (!s.lock) return;
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s.lock, portMAX_DELAY);
    bool was_calibrating = s.calibrating;
    calibration_step(now);
    bool save_baseline = was_calibrating && !s.calibrating && s.config.baseline_valid &&
                         strcmp(s.calibration_reason, "Stable baseline calculated; saving") == 0;
    bool fresh = s.motion.valid && s.motion.at_us > 0 &&
                 now - s.motion.at_us <= MOTION_FRESH_US;
    float direction[3];
    if (fresh) fresh = normalize(s.motion.accel, direction);
    s.tilt_valid = fresh && s.config.baseline_valid && !s.calibrating;
    if (s.tilt_valid) {
        if (!s.filter_valid) memcpy(s.filtered, direction, sizeof(direction));
        else for (int i = 0; i < 3; ++i) s.filtered[i] = 0.75f * s.filtered[i] + 0.25f * direction[i];
        s.filter_valid = normalize(s.filtered, s.filtered);
        s.tilt_deg = angle(s.filtered, s.config.baseline);
    } else s.filter_valid = false;
    if (!s.test_mode || !s.tilt_valid) {
        memset(s.tilt_since, 0, sizeof(s.tilt_since));
        s.clear_since = 0;
    } else {
        int qualified = -1;
        for (int i = 0; i < 3; ++i) {
            if (s.tilt_deg >= s.config.tilt_threshold[i]) {
                if (!s.tilt_since[i]) s.tilt_since[i] = now;
                if (now - s.tilt_since[i] >= (int64_t)s.config.tilt_seconds[i] * 1000000) qualified = i;
            } else s.tilt_since[i] = 0;
        }
        if (qualified >= 0) {
            const char *levels[] = {"CAUTION", "WARNING", "CRITICAL"};
            event_t *active = find_event(s.active_tilt_id);
            if (!active) s.active_tilt_id = new_event("TILT", levels[qualified], s.tilt_deg,
                        s.config.tilt_threshold[qualified], s.config.tilt_seconds[qualified], false, now)->id;
            else if (strcmp(active->severity, levels[qualified]) != 0 &&
                     (qualified == 2 || (qualified == 1 && strcmp(active->severity, "CAUTION") == 0))) {
                ESP_LOGW(TAG, "Event #%lu escalated from %s to %s", (unsigned long)active->id,
                         active->severity, levels[qualified]);
                snprintf(active->severity, sizeof(active->severity), "%s", levels[qualified]);
                active->value = s.tilt_deg; active->threshold = s.config.tilt_threshold[qualified];
                active->duration_s = s.config.tilt_seconds[qualified];
                ++active->revision;
                event_changed(active);
            }
        }
        if (s.active_tilt_id && s.tilt_deg < 2.0f) {
            if (!s.clear_since) s.clear_since = now;
            if (now - s.clear_since >= CLEAR_US) resolve(&s.active_tilt_id, now);
        } else s.clear_since = 0;
    }
    for (int i = 0; i < 2; ++i) {
        float value = wetness(i);
        if (!s.test_mode || !s.config.adc_enabled[i] || value < 0) {
            s.adc_since[i] = s.adc_clear_since[i] = 0;
            continue;
        }
        if (value >= s.config.adc_threshold[i]) {
            if (!s.adc_since[i]) s.adc_since[i] = now;
            if (!s.active_adc_id[i] && now - s.adc_since[i] >= (int64_t)s.config.adc_seconds[i] * 1000000)
                s.active_adc_id[i] = new_event(i ? "RAIN" : "SOIL", "CAUTION", value,
                    s.config.adc_threshold[i], s.config.adc_seconds[i], false, now)->id;
        } else s.adc_since[i] = 0;
        if (s.active_adc_id[i] && value < s.config.adc_threshold[i] - 5) {
            if (!s.adc_clear_since[i]) s.adc_clear_since[i] = now;
            if (now - s.adc_clear_since[i] >= CLEAR_US) resolve(&s.active_adc_id[i], now);
        } else s.adc_clear_since[i] = 0;
    }
    xSemaphoreGive(s.lock);
    if (save_baseline && save_current_config()) {
        xSemaphoreTake(s.lock, portMAX_DELAY);
        strcpy(s.calibration_reason, "Stable baseline saved");
        xSemaphoreGive(s.lock);
        ESP_LOGI(TAG, "MPU baseline persisted to NVS");
    } else if (save_baseline) {
        xSemaphoreTake(s.lock, portMAX_DELAY);
        strcpy(s.calibration_reason, "Baseline active in RAM; NVS save failed");
        xSemaphoreGive(s.lock);
    }
}

void slide_alerts_snapshot(slide_alert_snapshot_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!s.lock) return;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    out->baseline_valid = s.config.baseline_valid;
    out->calibrating = s.calibrating;
    out->calibration_samples = s.calibration_count;
    out->test_mode = s.test_mode;
    out->tilt_valid = s.tilt_valid;
    out->tilt_deg = s.tilt_deg;
    memcpy(out->gyro_bias, s.config.gyro_bias, sizeof(out->gyro_bias));
    snprintf(out->calibration_reason, sizeof(out->calibration_reason), "%s", s.calibration_reason);
    event_t *active = find_event(s.active_tilt_id);
    if (!active) for (int i = 0; i < 2; ++i) if ((active = find_event(s.active_adc_id[i]))) break;
    if (active) {
        snprintf(out->active_level, sizeof(out->active_level), "%s", active->severity);
        snprintf(out->active_sensor, sizeof(out->active_sensor), "%s", active->sensor);
        out->active_id = active->id;
        out->active_value = active->value;
    }
    int64_t now = esp_timer_get_time();
    snprintf(out->gps_status, sizeof(out->gps_status), "%s",
             !s.fix_us ? (s.nmea_us && now - s.nmea_us <= GPS_FRESH_US ? "INITIALIZING" : "OFFLINE") :
             s.gps_fix && now - s.fix_us <= GPS_FRESH_US ? "ONLINE" : "STALE");
    xSemaphoreGive(s.lock);
}

void slide_alerts_set_event_notify(slide_alert_event_notify_fn notify)
{
    s_event_notify = notify;
}

void slide_alerts_data_snapshot(slide_alerts_data_snapshot_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->satellites = -1;
    out->fix_age_s = -1;
    if (!s.lock) return;
    const int64_t now = esp_timer_get_time();
    xSemaphoreTake(s.lock, portMAX_DELAY);
    out->baseline_valid = s.config.baseline_valid;
    out->calibrating = s.calibrating;
    out->test_mode = s.test_mode;
    out->tilt_valid = s.tilt_valid;
    out->tilt_deg = s.tilt_deg;
    memcpy(out->gyro_bias, s.config.gyro_bias, sizeof(out->gyro_bias));
    out->calibration_samples = s.calibration_count;
    snprintf(out->calibration_reason, sizeof(out->calibration_reason), "%s", s.calibration_reason);
    memcpy(out->adc_valid, s.config.adc_valid, sizeof(out->adc_valid));
    memcpy(out->adc_enabled, s.config.adc_enabled, sizeof(out->adc_enabled));
    memcpy(out->adc_dry, s.config.adc_dry, sizeof(out->adc_dry));
    memcpy(out->adc_wet, s.config.adc_wet, sizeof(out->adc_wet));
    memcpy(out->adc_threshold, s.config.adc_threshold, sizeof(out->adc_threshold));
    for (int i = 0; i < 2; ++i) out->adc_duration_s[i] = s.config.adc_seconds[i];
    memcpy(out->tilt_threshold, s.config.tilt_threshold, sizeof(out->tilt_threshold));
    for (int i = 0; i < 3; ++i) out->tilt_duration_s[i] = s.config.tilt_seconds[i];
    for (int i = 0; i < 2; ++i) out->adc_wetness[i] = wetness(i);
    snprintf(out->gps_status, sizeof(out->gps_status), "%s",
        !s.fix_us ? "UNAVAILABLE" :
        s.gps_fix && now - s.fix_us <= GPS_FRESH_US ? "FRESH" : "LAST_KNOWN");
    out->satellites = s.satellites;
    if (s.fix_us) {
        out->latitude = s.latitude;
        out->longitude = s.longitude;
        out->fix_age_s = now >= s.fix_us ? (now - s.fix_us) / 1000000 : -1;
    }
    out->event_queue_depth = s.delivery_count;
    out->event_queue_discarded = s.delivery_discarded;
    xSemaphoreGive(s.lock);
}

size_t slide_alerts_copy_events(slide_alert_event_t *out, size_t capacity)
{
    if (!out || !capacity || !s.lock) return 0;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    const size_t count = s.event_count < capacity ? s.event_count : capacity;
    for (size_t i = 0; i < count; ++i) {
        const event_t *source = &s.events[i];
        copy_event(source, &out[i]);
    }
    xSemaphoreGive(s.lock);
    return count;
}

bool slide_alerts_delivery_peek(slide_alert_event_t *out)
{
    if (!out || !s.lock) return false;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    const bool available = s.delivery_count > 0;
    if (available) *out = s.delivery_queue[s.delivery_head];
    xSemaphoreGive(s.lock);
    return available;
}

bool slide_alerts_delivery_ack(uint32_t id, uint32_t revision)
{
    if (!s.lock) return false;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    bool acknowledged = false;
    if (s.delivery_count > 0) {
        const slide_alert_event_t *head = &s.delivery_queue[s.delivery_head];
        if (head->id == id && head->revision == revision) {
            memset(&s.delivery_queue[s.delivery_head], 0, sizeof(s.delivery_queue[s.delivery_head]));
            s.delivery_head = (s.delivery_head + 1) % DELIVERY_QUEUE_SIZE;
            --s.delivery_count;
            acknowledged = true;
        }
    }
    xSemaphoreGive(s.lock);
    return acknowledged;
}

static bool append(char *out, size_t cap, size_t *used, const char *format, ...)
{
    if (*used >= cap) return false;
    va_list args;
    va_start(args, format);
    int written = vsnprintf(out + *used, cap - *used, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= cap - *used) return false;
    *used += (size_t)written;
    return true;
}

size_t slide_alerts_json(char *out, size_t cap, const char *section)
{
    if (!out || cap < 2 || !section || !s.lock) return 0;
    size_t used = 0;
    bool ok = true;
    const int64_t now = esp_timer_get_time();
    xSemaphoreTake(s.lock, portMAX_DELAY);
    if (!strcmp(section, "alerts")) {
        event_t *active = find_event(s.active_tilt_id);
        if (!active) for (int i = 0; i < 2; ++i) if ((active = find_event(s.active_adc_id[i]))) break;
        ok = append(out, cap, &used, "{\"state\":\"EXPERIMENTAL\",\"automatic_warning\":%s,\"message\":\"%s\",\"test_mode\":%s,\"active_id\":%lu,\"active_level\":\"%s\",\"history_persistence\":\"RAM_ONLY\",\"events\":[",
                    active ? "true" : "false",
                    active ? "Experimental sensor condition active" :
                    s.test_mode ? "Experimental TEST MODE enabled" : "Experimental TEST MODE disabled",
                    s.test_mode ? "true" : "false", (unsigned long)(active ? active->id : 0), active ? active->severity : "NORMAL");
        for (unsigned i = 0; ok && i < s.event_count; ++i) {
            unsigned index = s.event_count - 1 - i;
            event_t *e = &s.events[index];
            char latitude[32], longitude[32];
            if (!strcmp(e->gps_status, "UNAVAILABLE")) {
                strcpy(latitude, "null"); strcpy(longitude, "null");
            } else {
                snprintf(latitude, sizeof(latitude), "%.6f", e->latitude);
                snprintf(longitude, sizeof(longitude), "%.6f", e->longitude);
            }
            ok = append(out, cap, &used, "%s{\"id\":%lu,\"revision\":%lu,\"severity\":\"%s\",\"sensor\":\"%s\",\"value\":%.2f,\"threshold\":%.2f,\"duration_s\":%u,\"created_uptime_s\":%lld,\"resolved_uptime_s\":%lld,\"resolved\":%s,\"acknowledged\":%s,\"simulated\":%s,\"gps_status\":\"%s\",\"latitude\":%s,\"longitude\":%s,\"satellites\":%d,\"fix_age_s\":%lld}",
                i ? "," : "", (unsigned long)e->id, (unsigned long)e->revision, e->severity, e->sensor,
                e->value, e->threshold, e->duration_s, (long long)e->created_s,
                (long long)e->resolved_s, e->resolved ? "true" : "false",
                e->acknowledged ? "true" : "false",
                e->simulated ? "true" : "false", e->gps_status,
                latitude, longitude, e->satellites, (long long)e->fix_age_s);
        }
        if (ok) ok = append(out, cap, &used, "]}");
    } else if (!strcmp(section, "calibration")) {
        ok = append(out, cap, &used,
            "{\"baseline_valid\":%s,\"calibrating\":%s,\"samples\":%u,\"reason\":\"%s\",\"baseline\":[%.4f,%.4f,%.4f],\"gyro_bias_dps\":[%.2f,%.2f,%.2f],\"soil\":{\"valid\":%s,\"dry\":%d,\"wet\":%d},\"rain\":{\"valid\":%s,\"dry\":%d,\"wet\":%d}}",
            s.config.baseline_valid ? "true" : "false", s.calibrating ? "true" : "false",
            s.calibration_count, s.calibration_reason,
            s.config.baseline[0], s.config.baseline[1], s.config.baseline[2],
            s.config.gyro_bias[0], s.config.gyro_bias[1], s.config.gyro_bias[2],
            s.config.adc_valid[0] ? "true" : "false", s.config.adc_dry[0], s.config.adc_wet[0],
            s.config.adc_valid[1] ? "true" : "false", s.config.adc_dry[1], s.config.adc_wet[1]);
    } else if (!strcmp(section, "settings")) {
        ok = append(out, cap, &used,
            "{\"test_mode\":%s,\"tilt_threshold\":[%.1f,%.1f,%.1f],\"tilt_duration_s\":[%u,%u,%u],\"adc_threshold\":[%.1f,%.1f],\"adc_duration_s\":[%u,%u],\"adc_enabled\":[%s,%s],\"soil_threshold\":%.1f,\"rain_threshold\":%.1f,\"soil_enabled\":%s,\"rain_enabled\":%s}",
            s.test_mode ? "true" : "false", s.config.tilt_threshold[0], s.config.tilt_threshold[1], s.config.tilt_threshold[2],
            s.config.tilt_seconds[0], s.config.tilt_seconds[1], s.config.tilt_seconds[2],
            s.config.adc_threshold[0], s.config.adc_threshold[1],
            s.config.adc_seconds[0], s.config.adc_seconds[1],
            s.config.adc_enabled[0] ? "true" : "false", s.config.adc_enabled[1] ? "true" : "false",
            s.config.adc_threshold[0], s.config.adc_threshold[1],
            s.config.adc_enabled[0] ? "true" : "false", s.config.adc_enabled[1] ? "true" : "false");
    } else if (!strcmp(section, "gps")) {
        const int64_t age = s.fix_us ? (now - s.fix_us) / 1000000 : -1;
        const char *status = !s.fix_us ? "UNAVAILABLE" :
             s.gps_fix && now - s.fix_us <= GPS_FRESH_US ? "FRESH" : "LAST_KNOWN";
        char latitude[32], longitude[32];
        if (!s.fix_us) { strcpy(latitude, "null"); strcpy(longitude, "null"); }
        else {
            snprintf(latitude, sizeof(latitude), "%.6f", s.latitude);
            snprintf(longitude, sizeof(longitude), "%.6f", s.longitude);
        }
        ok = append(out, cap, &used,
            "{\"status\":\"%s\",\"nmea_receiving\":%s,\"latitude\":%s,\"longitude\":%s,\"satellites\":%d,\"fix_age_s\":%lld,\"last_update_uptime_s\":%lld,\"time_source\":\"DEVICE_UPTIME\"}",
            status, s.nmea_us && now - s.nmea_us <= GPS_FRESH_US ? "true" : "false",
            latitude, longitude, s.satellites, (long long)age,
            (long long)(s.fix_us / 1000000));
    } else if (!strcmp(section, "warning_readings")) {
        float soil = wetness(0), rain = wetness(1);
        char soil_text[24], rain_text[24], tilt_text[24];
        if (soil < 0) strcpy(soil_text, "null");
        else snprintf(soil_text, sizeof(soil_text), "%.1f", soil);
        if (rain < 0) strcpy(rain_text, "null");
        else snprintf(rain_text, sizeof(rain_text), "%.1f", rain);
        if (!s.tilt_valid) strcpy(tilt_text, "null");
        else snprintf(tilt_text, sizeof(tilt_text), "%.2f", s.tilt_deg);
        ok = append(out, cap, &used,
            "{\"relative_tilt_deg\":%s,\"tilt_valid\":%s,\"soil_wetness_pct\":%s,\"rain_wetness_pct\":%s}",
            tilt_text, s.tilt_valid ? "true" : "false", soil_text, rain_text);
    } else ok = false;
    xSemaphoreGive(s.lock);
    return ok ? used : 0;
}

static bool integer(const char *body, const char *key, int min, int max, int *out)
{
    const size_t length = strlen(key);
    for (const char *part = body; *part; ) {
        if (strncmp(part, key, length) == 0 && part[length] == '=') {
            const char *at = part + length + 1;
            char *end;
            long value = strtol(at, &end, 10);
            if (end == at || (*end && *end != '&') || value < min || value > max) return false;
            *out = (int)value;
            return true;
        }
        const char *next = strchr(part, '&');
        if (!next) break;
        part = next + 1;
    }
    return false;
}

bool slide_alerts_command(const char *uri, const char *body, char *answer, size_t capacity)
{
    if (!s.lock || !uri || !body || !answer || capacity < 64) return false;
    const int64_t now = esp_timer_get_time();
    bool ok = false, save = false;
    const char *message = "Invalid request or unavailable sensor";
    xSemaphoreTake(s.lock, portMAX_DELAY);
    if (!strcmp(uri, "/api/calibrate/mpu")) {
        if (!s.motion.valid || now - s.motion.at_us > MOTION_FRESH_US) message = "MPU data unavailable or stale";
        else if (s.active_tilt_id || s.active_adc_id[0] || s.active_adc_id[1]) message = "Resolve active alerts before calibration";
        else {
            s.calibrating = true; s.calibration_start = now; s.calibration_last = 0;
            s.calibration_count = 0; s.max_direction_deg = 0;
            memset(s.accel_sum, 0, sizeof(s.accel_sum));
            memset(s.gyro_sum, 0, sizeof(s.gyro_sum));
            memset(s.gyro_sq_sum, 0, sizeof(s.gyro_sq_sum));
            s.magnitude_sum = 0;
            strcpy(s.calibration_reason, "Collecting stable samples for 10 seconds");
            ESP_LOGI(TAG, "MPU baseline calibration started"); ok = true;
        }
    } else if (!strcmp(uri, "/api/test-mode")) {
        int enabled;
        if (!integer(body, "enabled", 0, 1, &enabled)) message = "Specify enabled=0 or 1";
        else if (enabled && !s.config.baseline_valid) message = "Calibrate a stable MPU baseline first";
        else if (enabled && s.calibrating) message = "Wait for MPU calibration to finish";
        else {
            s.test_mode = enabled;
            memset(s.tilt_since, 0, sizeof(s.tilt_since));
            memset(s.adc_since, 0, sizeof(s.adc_since));
            if (!enabled) {
                resolve(&s.active_tilt_id, now);
                for (int i = 0; i < 2; ++i) resolve(&s.active_adc_id[i], now);
            }
            ESP_LOGW(TAG, "Experimental TEST MODE %s", enabled ? "ON" : "OFF"); ok = true;
        }
    } else if (!strcmp(uri, "/api/settings/tilt")) {
        int t[3], d[3];
        if (integer(body,"caution",3,89,&t[0]) && integer(body,"warning",4,90,&t[1]) &&
            integer(body,"critical",5,90,&t[2]) &&
            integer(body,"caution_s",1,3600,&d[0]) && integer(body,"warning_s",1,3600,&d[1]) &&
            integer(body,"critical_s",1,3600,&d[2]) && t[0] < t[1] && t[1] < t[2]) {
            for (int i = 0; i < 3; ++i) { s.config.tilt_threshold[i] = t[i]; s.config.tilt_seconds[i] = d[i]; }
            memset(s.tilt_since, 0, sizeof(s.tilt_since));
            save = ok = true;
        } else message = "Tilt thresholds must ascend from 3 to 90 degrees; durations 1-3600 seconds";
    } else if (!strcmp(uri, "/api/calibrate/adc")) {
        int sensor, wet;
        if (integer(body,"sensor",0,1,&sensor) && integer(body,"wet",0,1,&wet) &&
            s.adc[sensor].valid && now - s.adc_at_us <= 12000000LL) {
            if (wet) { s.config.adc_wet[sensor] = s.adc[sensor].raw; s.config.adc_wet_seen[sensor] = true; }
            else { s.config.adc_dry[sensor] = s.adc[sensor].raw; s.config.adc_dry_seen[sensor] = true; }
            s.config.adc_valid[sensor] = s.config.adc_dry_seen[sensor] &&
                s.config.adc_wet_seen[sensor] &&
                abs(s.config.adc_wet[sensor] - s.config.adc_dry[sensor]) >= 200;
            save = ok = true;
        } else message = "Sensor must be 0=soil or 1=rain with a valid ADC reading";
    } else if (!strcmp(uri, "/api/settings/adc")) {
        int sensor, threshold, seconds, enabled;
        if (integer(body,"sensor",0,1,&sensor) && integer(body,"threshold",1,100,&threshold) &&
            integer(body,"seconds",1,3600,&seconds) && integer(body,"enabled",0,1,&enabled) &&
            (!enabled || s.config.adc_valid[sensor])) {
            s.config.adc_threshold[sensor] = threshold;
            s.config.adc_seconds[sensor] = seconds;
            s.config.adc_enabled[sensor] = enabled;
            s.adc_since[sensor] = 0;
            if (!enabled) resolve(&s.active_adc_id[sensor], now);
            save = ok = true;
        } else message = "Invalid ADC setting or dry/wet calibration unavailable";
    } else if (!strcmp(uri, "/api/alerts/ack")) {
        int id;
        if (integer(body,"id",1,2147483647,&id) && find_event((uint32_t)id)) {
            find_event((uint32_t)id)->acknowledged = true;
            ESP_LOGI(TAG, "Event #%d acknowledged", id); ok = true;
        } else message = "Event ID not in history";
    } else if (!strcmp(uri, "/api/alerts/test")) {
        event_t *event = new_event("SIMULATED", "CAUTION", 0, 0, 0, true, now);
        event->resolved = true;
        event->resolved_s = event->created_s;
        ok = true;
    }
    xSemaphoreGive(s.lock);
    if (save && !save_current_config()) {
        ok = false;
        message = "NVS save failed; setting is active in RAM only";
    }
    snprintf(answer, capacity, ok ? "{\"accepted\":true}" : "{\"error\":\"%s\"}", ok ? "" : message);
    return ok;
}
