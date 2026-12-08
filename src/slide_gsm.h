#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "slide_alerts.h"

typedef struct {
    char status[24];
    int signal;
    unsigned queued;
    uint32_t dropped;
    uint32_t accepted;
    uint32_t failed;
    uint32_t uncertain;
} slide_gsm_health_t;

void slide_gsm_start(void);
void slide_gsm_alert(const slide_alert_event_t *event);
bool slide_gsm_test_sms(void);
void slide_gsm_health(slide_gsm_health_t *out);
/* Current sensor snapshot for SMS; implemented by the application. */
void slide_gsm_sensor_summary(char *out, unsigned capacity);
