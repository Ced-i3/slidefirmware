#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    bool valid;
    float accel[3];
    float gyro[3];
    int64_t at_us;
} slide_motion_t;

typedef struct {
    bool valid;
    int raw;
} slide_adc_t;

typedef struct {
    bool baseline_valid;
    bool calibrating;
    bool test_mode;
    bool tilt_valid;
    float tilt_deg;
    float gyro_bias[3];
    unsigned calibration_samples;
    char calibration_reason[80];
    char active_level[12];
    char active_sensor[12];
    uint32_t active_id;
    float active_value;
    char gps_status[16];
} slide_alert_snapshot_t;

typedef struct {
    bool baseline_valid;
    bool calibrating;
    bool test_mode;
    bool tilt_valid;
    float tilt_deg;
    float gyro_bias[3];
    unsigned calibration_samples;
    char calibration_reason[80];
    bool adc_valid[2];
    bool adc_enabled[2];
    int adc_dry[2];
    int adc_wet[2];
    float adc_wetness[2];
    float adc_threshold[2];
    unsigned adc_duration_s[2];
    float tilt_threshold[3];
    unsigned tilt_duration_s[3];
    char gps_status[16];
    double latitude;
    double longitude;
    int satellites;
    int64_t fix_age_s;
    unsigned event_queue_depth;
    uint32_t event_queue_discarded;
} slide_alerts_data_snapshot_t;

typedef struct {
    uint32_t id;
    uint32_t revision;
    char severity[12];
    char sensor[12];
    float value;
    float threshold;
    unsigned duration_s;
    int64_t created_s;
    int64_t resolved_s;
    bool simulated;
    bool resolved;
    double latitude;
    double longitude;
    int satellites;
    int64_t fix_age_s;
    char gps_status[12];
} slide_alert_event_t;

typedef void (*slide_alert_event_notify_fn)(void);

bool slide_alerts_init(void);
void slide_alerts_motion(const slide_motion_t *sample);
void slide_alerts_mpu_health(bool offline, bool unsupported);
void slide_alerts_adc(slide_adc_t soil, slide_adc_t rain);
void slide_alerts_gps(bool fix, double latitude, double longitude, int satellites,
                      int64_t last_fix_us, int64_t last_nmea_us);
void slide_alerts_evaluate(void);
void slide_alerts_snapshot(slide_alert_snapshot_t *out);
void slide_alerts_data_snapshot(slide_alerts_data_snapshot_t *out);
size_t slide_alerts_copy_events(slide_alert_event_t *out, size_t capacity);
bool slide_alerts_delivery_peek(slide_alert_event_t *out);
bool slide_alerts_delivery_ack(uint32_t id, uint32_t revision);
void slide_alerts_set_event_notify(slide_alert_event_notify_fn notify);
size_t slide_alerts_json(char *out, size_t capacity, const char *section);
bool slide_alerts_command(const char *uri, const char *body, char *answer, size_t capacity);
