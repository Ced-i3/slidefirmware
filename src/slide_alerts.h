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

bool slide_alerts_init(void);
void slide_alerts_motion(const slide_motion_t *sample);
void slide_alerts_mpu_health(bool offline, bool unsupported);
void slide_alerts_adc(slide_adc_t soil, slide_adc_t rain);
void slide_alerts_gps(bool fix, double latitude, double longitude, int satellites,
                      int64_t last_fix_us, int64_t last_nmea_us);
void slide_alerts_evaluate(void);
void slide_alerts_snapshot(slide_alert_snapshot_t *out);
size_t slide_alerts_json(char *out, size_t capacity, const char *section);
bool slide_alerts_command(const char *uri, const char *body, char *answer, size_t capacity);
