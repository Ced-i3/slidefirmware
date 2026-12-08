#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    bool ready;
    bool connected;
    bool connecting;
    bool setup_active;
    char ip[16];
    char setup_ssid[33];
    char setup_key[17]; // Display locally on the LCD; never return through HTTP.
} slide_network_lcd_t;

typedef struct {
    bool ready;
    bool server_verified;
    bool candidate;
    uint32_t generation;
    char api_base[129];
    char device_id[65];
    char device_token[129];
} slide_network_upload_config_t;

// Start protected Wi-Fi and server provisioning without blocking sensor tasks.
void slide_network_start(void);
void slide_network_lcd_snapshot(slide_network_lcd_t *out);
void slide_network_upload_snapshot(slide_network_upload_config_t *out);
void slide_network_server_verification_result(uint32_t generation, bool verified,
                                              const char *message);

// Provided by main.c for the uploader; copies a bounded JSON snapshot.
size_t slide_dashboard_json(char *buffer, size_t capacity, const char *section);
