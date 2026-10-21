#include "slide_gps.h"
#include "slide_alerts.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define TAG "SLIDE_GPS"
#define GPS_UART UART_NUM_2
#define GPS_RX_PIN GPIO_NUM_16
#define GPS_BAUD_RATE 9600
#define GPS_REPORT_US 5000000LL
#define GPS_STALE_US 10000000LL
#define GPS_LINE_CAPACITY 128

typedef struct {
    char line[GPS_LINE_CAPACITY];
    size_t line_length;
    bool collecting;
    bool fix_valid;
    double latitude;
    double longitude;
    int satellites; // -1 until a valid GGA sentence supplies this field.
    int64_t last_byte_us;
    int64_t last_nmea_us;
    int64_t last_fix_us;
    int64_t last_gga_us;
    uint32_t checksum_errors;
    uint32_t malformed_sentences;
    uint32_t uart_errors;
} gps_state_t;

static int hex_digit(char value)
{
    if (value >= '0' && value <= '9') return value - '0';
    if (value >= 'A' && value <= 'F') return value - 'A' + 10;
    if (value >= 'a' && value <= 'f') return value - 'a' + 10;
    return -1;
}

static bool parse_uint(const char *text, unsigned max, unsigned *out)
{
    if (*text == '\0') return false;
    unsigned value = 0;
    for (const char *cursor = text; *cursor != '\0'; cursor++) {
        if (*cursor < '0' || *cursor > '9') return false;
        value = value * 10U + (unsigned)(*cursor - '0');
        if (value > max) return false;
    }
    *out = value;
    return true;
}

// NMEA latitude is ddmm.mmmm; longitude is dddmm.mmmm.
static bool parse_coordinate(const char *text, const char *hemisphere,
                             unsigned degree_digits, double *out)
{
    if (strlen(hemisphere) != 1) return false;
    const char direction = hemisphere[0];
    if (degree_digits == 2 ? (direction != 'N' && direction != 'S') :
                             (direction != 'E' && direction != 'W')) return false;
    if (strlen(text) < degree_digits + 2) return false;

    unsigned degrees = 0;
    for (unsigned i = 0; i < degree_digits; i++) {
        if (text[i] < '0' || text[i] > '9') return false;
        degrees = degrees * 10U + (unsigned)(text[i] - '0');
    }
    unsigned minutes = 0;
    for (unsigned i = degree_digits; i < degree_digits + 2; i++) {
        if (text[i] < '0' || text[i] > '9') return false;
        minutes = minutes * 10U + (unsigned)(text[i] - '0');
    }
    double fractional_minutes = 0.0;
    const char *cursor = text + degree_digits + 2;
    if (*cursor == '.') {
        cursor++;
        if (*cursor == '\0') return false;
        double place = 0.1;
        while (*cursor != '\0') {
            if (*cursor < '0' || *cursor > '9') return false;
            fractional_minutes += (double)(*cursor - '0') * place;
            place *= 0.1;
            cursor++;
        }
    } else if (*cursor != '\0') return false;

    const unsigned limit = degree_digits == 2 ? 90 : 180;
    if (minutes >= 60 || degrees > limit ||
        (degrees == limit && (minutes != 0 || fractional_minutes != 0.0))) return false;
    double result = (double)degrees + ((double)minutes + fractional_minutes) / 60.0;
    if (direction == 'S' || direction == 'W') result = -result;
    *out = result;
    return true;
}

static void process_sentence(gps_state_t *gps, char *line)
{
    if (line[0] != '$') return;
    char *star = strchr(line, '*');
    if (star == NULL || star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
        gps->malformed_sentences++;
        return;
    }
    const int high = hex_digit(star[1]);
    const int low = hex_digit(star[2]);
    if (high < 0 || low < 0) {
        gps->malformed_sentences++;
        return;
    }
    uint8_t checksum = 0;
    for (char *cursor = line + 1; cursor < star; cursor++) checksum ^= (uint8_t)*cursor;
    if (checksum != (uint8_t)((high << 4) | low)) {
        gps->checksum_errors++;
        return;
    }
    gps->last_nmea_us = esp_timer_get_time();
    *star = '\0';
    if (strlen(line) < 7 || line[6] != ',' ||
        line[1] < 'A' || line[1] > 'Z' || line[2] < 'A' || line[2] > 'Z') return;
    const bool is_rmc = strncmp(line + 3, "RMC", 3) == 0;
    const bool is_gga = strncmp(line + 3, "GGA", 3) == 0;
    if (!is_rmc && !is_gga) return;

    char *fields[20];
    size_t count = 0;
    fields[count++] = line + 1;
    for (char *cursor = line + 1; *cursor != '\0'; cursor++) {
        if (*cursor == ',') {
            *cursor = '\0';
            if (count >= sizeof(fields) / sizeof(fields[0])) {
                gps->malformed_sentences++;
                return;
            }
            fields[count++] = cursor + 1;
        }
    }
    if ((is_rmc && count < 7) || (is_gga && count < 8)) {
        gps->malformed_sentences++;
        gps->fix_valid = false;
        return;
    }

    const int64_t now = esp_timer_get_time();
    if (is_gga) {
        unsigned quality, satellites;
        if (!parse_uint(fields[6], 8, &quality) ||
            (fields[7][0] != '\0' && !parse_uint(fields[7], 99, &satellites))) {
            gps->malformed_sentences++;
            gps->fix_valid = false;
            return;
        }
        gps->satellites = fields[7][0] == '\0' ? -1 : (int)satellites;
        gps->last_gga_us = now;
        if (quality == 0) {
            gps->fix_valid = false;
            return;
        }
        // NEO-6 uses quality 1 or 2 for a satellite fix; other qualities
        // must not be presented as a verified satellite position.
        if ((quality != 1 && quality != 2) || gps->satellites < 1) {
            gps->fix_valid = false;
            return;
        }
    } else if (strcmp(fields[2], "V") == 0) {
        gps->fix_valid = false;
        return;
    } else if (strcmp(fields[2], "A") != 0) {
        gps->malformed_sentences++;
        gps->fix_valid = false;
        return;
    }

    const char *latitude_text = fields[is_gga ? 2 : 3];
    const char *latitude_hemi = fields[is_gga ? 3 : 4];
    const char *longitude_text = fields[is_gga ? 4 : 5];
    const char *longitude_hemi = fields[is_gga ? 5 : 6];
    double latitude, longitude;
    if (!parse_coordinate(latitude_text, latitude_hemi, 2, &latitude) ||
        !parse_coordinate(longitude_text, longitude_hemi, 3, &longitude)) {
        gps->malformed_sentences++;
        gps->fix_valid = false;
        return;
    }
    gps->latitude = latitude;
    gps->longitude = longitude;
    gps->fix_valid = true;
    gps->last_fix_us = now;
}

static void process_byte(gps_state_t *gps, uint8_t byte)
{
    if (byte == '$') {
        gps->collecting = true;
        gps->line_length = 0;
        gps->line[gps->line_length++] = '$';
        return;
    }
    if (!gps->collecting) return;
    if (byte == '\r') return;
    if (byte == '\n') {
        gps->line[gps->line_length] = '\0';
        process_sentence(gps, gps->line);
        const int satellites = gps->last_gga_us &&
            esp_timer_get_time() - gps->last_gga_us <= GPS_STALE_US ? gps->satellites : -1;
        slide_alerts_gps(gps->fix_valid, gps->latitude, gps->longitude,
                         satellites, gps->last_fix_us, gps->last_nmea_us);
        gps->collecting = false;
        return;
    }
    if (byte < 32 || byte > 126 || gps->line_length >= sizeof(gps->line) - 1) {
        gps->malformed_sentences++;
        gps->collecting = false;
        return;
    }
    gps->line[gps->line_length++] = (char)byte;
}

static void report_gps(const gps_state_t *gps)
{
    const int64_t now = esp_timer_get_time();
    if (!gps->last_byte_us || now - gps->last_byte_us > GPS_STALE_US) {
        ESP_LOGW(TAG, "GPS UART2: no recent data on GPIO16; check power, TX wire, and baud rate");
    } else if (!gps->last_nmea_us || now - gps->last_nmea_us > GPS_STALE_US) {
        ESP_LOGW(TAG, "GPS UART2: receiving bytes, but no recent checksum-valid NMEA sentences");
    } else {
        ESP_LOGI(TAG, "GPS UART2: checksum-valid NMEA data received");
        const bool satellites_fresh = gps->last_gga_us && now - gps->last_gga_us <= GPS_STALE_US;
        if (gps->fix_valid && gps->last_fix_us && now - gps->last_fix_us <= GPS_STALE_US) {
            if (satellites_fresh && gps->satellites >= 0) {
                ESP_LOGI(TAG, "GPS FIX: latitude=%.6f, longitude=%.6f, satellites=%d, age=%llds",
                         gps->latitude, gps->longitude, gps->satellites,
                         (long long)((now - gps->last_fix_us) / 1000000));
            } else {
                ESP_LOGI(TAG, "GPS FIX: latitude=%.6f, longitude=%.6f, satellites=unknown, age=%llds",
                         gps->latitude, gps->longitude,
                         (long long)((now - gps->last_fix_us) / 1000000));
            }
        } else if (satellites_fresh && gps->satellites >= 0) {
            ESP_LOGW(TAG, "GPS: NMEA active; acquiring satellite fix (satellites=%d)", gps->satellites);
        } else {
            ESP_LOGW(TAG, "GPS: NMEA active; acquiring satellite fix (satellites=unknown)");
        }
    }
    if (gps->checksum_errors || gps->malformed_sentences || gps->uart_errors) {
        ESP_LOGW(TAG, "GPS errors: checksum=%lu malformed=%lu UART=%lu",
                 (unsigned long)gps->checksum_errors, (unsigned long)gps->malformed_sentences,
                 (unsigned long)gps->uart_errors);
    }
}

static void gps_task(void *arg)
{
    (void)arg;
    QueueHandle_t events = NULL;
    const uart_config_t uart_config = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(GPS_UART, 2048, 0, 16, &events, 0);
    if (err == ESP_OK) err = uart_param_config(GPS_UART, &uart_config);
    if (err == ESP_OK) err = uart_set_pin(GPS_UART, UART_PIN_NO_CHANGE, GPS_RX_PIN,
                                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] GPS UART2: %s; GPS task stopping", esp_err_to_name(err));
        if (events != NULL) uart_driver_delete(GPS_UART);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "[INIT] GPS UART2 RX GPIO16: 9600 baud, 8N1; module RX left unconnected");
    gps_state_t gps = {.satellites = -1};
    int64_t next_report_us = esp_timer_get_time() + GPS_REPORT_US;
    uart_event_t event;
    uint8_t bytes[128];
    while (true) {
        if (xQueueReceive(events, &event, pdMS_TO_TICKS(200)) == pdTRUE) {
            if (event.type == UART_DATA) {
                size_t remaining = event.size;
                while (remaining > 0) {
                    const size_t length = remaining < sizeof(bytes) ? remaining : sizeof(bytes);
                    int received = uart_read_bytes(GPS_UART, bytes, length, pdMS_TO_TICKS(20));
                    if (received <= 0) {
                        gps.uart_errors++;
                        break;
                    }
                    gps.last_byte_us = esp_timer_get_time();
                    for (int i = 0; i < received; i++) process_byte(&gps, bytes[i]);
                    remaining -= (size_t)received;
                }
            } else if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                gps.uart_errors++;
                gps.collecting = false;
                if (gps.uart_errors == 1) {
                    ESP_LOGW(TAG, "GPS UART2 receive overflow; discarding incomplete sentence");
                }
                uart_flush_input(GPS_UART);
                xQueueReset(events);
            } else if (event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR ||
                       event.type == UART_BREAK) {
                gps.uart_errors++;
                gps.collecting = false;
                if (gps.uart_errors == 1) {
                    ESP_LOGW(TAG, "GPS UART2 frame/parity/break error; check wiring and baud rate");
                }
            }
        }
        const int64_t now = esp_timer_get_time();
        if (now >= next_report_us) {
            report_gps(&gps);
            next_report_us = now + GPS_REPORT_US;
        }
    }
}

void slide_gps_start(void)
{
    if (xTaskCreate(gps_task, "gps_task", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "[INIT] GPS task creation failed; other sensors continue");
    }
}
