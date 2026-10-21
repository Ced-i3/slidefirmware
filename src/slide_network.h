#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef struct {
    bool ready;
    bool connected;
    bool connecting;
    bool setup_active;
    char ip[16];
    char setup_ssid[33];
    char setup_key[17]; // Display locally on the LCD; never return through HTTP.
} slide_network_lcd_t;

// Start local Wi-Fi provisioning without blocking the sensor tasks.
void slide_network_start(void);
void slide_network_lcd_snapshot(slide_network_lcd_t *out);

// Provided by main.c. Each call copies the sensor state under its mutex.
size_t slide_dashboard_json(char *buffer, size_t capacity, const char *section);
