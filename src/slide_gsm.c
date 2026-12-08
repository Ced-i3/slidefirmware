#include "slide_gsm.h"
#ifdef SLIDE_GSM_HOST_TEST
#include "gsm_test_platform.h"
#else
#include "slide_local_secret.h"
#endif

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#ifndef SLIDE_GSM_HOST_TEST
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#endif

#ifndef SLIDE_GSM_HARDWARE_TEST
#define SLIDE_GSM_HARDWARE_TEST 0
#endif
#ifndef SLIDE_GSM_BAUD
#define SLIDE_GSM_BAUD 115200
#endif
#ifndef SLIDE_GSM_RECIPIENT_1
#define SLIDE_GSM_RECIPIENT_1 ""
#endif
#ifndef SLIDE_GSM_RECIPIENT_2
#define SLIDE_GSM_RECIPIENT_2 ""
#endif

#define TAG "SLIDE_GSM"
#define GSM_UART UART_NUM_1
#define GSM_QUEUE_SIZE 8
#define RATE_US (60LL * 1000000)
#define GPS_FRESH_S 15

typedef struct { slide_alert_event_t event; bool manual; } sms_job_t;
typedef enum { REPLY_TIMEOUT, REPLY_OK, REPLY_ERROR, REPLY_PROMPT, REPLY_OVERFLOW } reply_t;
static QueueHandle_t s_queue;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static slide_gsm_health_t s_health = { .status = "GSM DISABLED", .signal = -1 };
/* Event IDs increase under the alert-engine lock and reset on reboot. */
static uint32_t s_last_alert_id;
static const char *const s_recipients[] = { SLIDE_GSM_RECIPIENT_1, SLIDE_GSM_RECIPIENT_2 };

static void set_status(const char *status)
{
    bool changed;
    portENTER_CRITICAL(&s_mux);
    changed = strcmp(s_health.status, status) != 0;
    snprintf(s_health.status, sizeof(s_health.status), "%s", status);
    portEXIT_CRITICAL(&s_mux);
    if (changed) ESP_LOGI(TAG, "%s", status);
}

void slide_gsm_health(slide_gsm_health_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_mux);
    *out = s_health;
    portEXIT_CRITICAL(&s_mux);
    out->queued = s_queue ? uxQueueMessagesWaiting(s_queue) : 0;
}

static bool valid_number(const char *number)
{
    size_t n = strlen(number);
    if (n < 8 || n > 16 || number[0] != '+') return false;
    for (size_t i = 1; i < n; ++i) if (!isdigit((unsigned char)number[i])) return false;
    return true;
}

static void dropped(void)
{
    portENTER_CRITICAL(&s_mux);
    ++s_health.dropped;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGW(TAG, "SMS queue full; event dropped");
}

static bool unsolicited(const char *line)
{
    int state = -1; char tail;
    /* CEREG query responses contain mode,state; one-field lines are URCs. */
    if (sscanf(line, "+CEREG: %d %c", &state, &tail) == 1) {
        if (state != 1 && state != 5) set_status("SEARCHING NETWORK");
        return true;
    }
    if (!strcmp(line, "+CPIN: NOT READY") || !strcmp(line, "+SIM: NOT AVAILABLE")) {
        set_status("NO SIM"); return true;
    }
    if (!strncmp(line, "+CMTI:", 6)) {
        ESP_LOGI(TAG, "Modem reports an incoming SMS; message not read"); return true;
    }
    return false;
}

void slide_gsm_alert(const slide_alert_event_t *event)
{
    if (!s_queue || !event || !event->id || event->resolved || event->simulated ||
        (strcmp(event->sensor, "TILT") && strcmp(event->sensor, "SOIL") && strcmp(event->sensor, "RAIN"))) return;
    /* Called under the alert lock: no waiting, allocation, UART or reverse lock acquisition. */
    if (event->id <= s_last_alert_id) return;
    sms_job_t job = { .event = *event };
    BaseType_t queued = xQueueSend(s_queue, &job, 0);
    if (queued == pdTRUE) {
        s_last_alert_id = event->id;
    }
    if (queued != pdTRUE) dropped();
}

bool slide_gsm_test_sms(void)
{
    if (!s_queue) return false;
    sms_job_t job = { .manual = true };
    if (xQueueSend(s_queue, &job, 0) == pdTRUE) return true;
    dropped();
    return false;
}

/* Read complete CR/LF lines and the un-terminated CMGS prompt. Ignore URCs and
 * echoes; a command succeeds only on a standalone final OK. */
static reply_t read_reply(char *response, size_t capacity, unsigned timeout_ms, bool prompt)
{
    char line[192]; size_t used = 0, written = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    if (capacity) response[0] = '\0';
    while (esp_timer_get_time() < deadline) {
        uint8_t c;
        if (uart_read_bytes(GSM_UART, &c, 1, pdMS_TO_TICKS(50)) != 1) continue;
        if (prompt && c == '>' && used == 0) return REPLY_PROMPT;
        if (c == '\r' || c == '\n') {
            if (!used) continue;
            line[used] = 0; used = 0;
            if (!strcmp(line, "OK")) return REPLY_OK;
            if (!strcmp(line, "ERROR") || !strncmp(line, "+CME ERROR", 10) ||
                !strncmp(line, "+CMS ERROR", 10)) return REPLY_ERROR;
            if (unsolicited(line)) continue;
            size_t n = strlen(line);
            if (written + n + 2 >= capacity) return REPLY_OVERFLOW;
            memcpy(response + written, line, n); written += n;
            response[written++] = '\n'; response[written] = 0;
        } else if (used + 1 < sizeof(line)) line[used++] = (char)c;
        else return REPLY_OVERFLOW;
    }
    return REPLY_TIMEOUT;
}

static reply_t command(const char *cmd, char *response, size_t cap, unsigned timeout)
{
    /* Only this task accesses UART; stale data/URCs cannot satisfy a new command. */
    uart_flush_input(GSM_UART);
    if (uart_write_bytes(GSM_UART, cmd, strlen(cmd)) < 0 || uart_write_bytes(GSM_UART, "\r", 1) != 1)
        return REPLY_ERROR;
    return read_reply(response, cap, timeout, false);
}

static bool registered(const char *response)
{
    const char *p = strstr(response, "+CEREG:");
    int mode, state;
    return p && sscanf(p, "+CEREG: %d,%d", &mode, &state) == 2 && (state == 1 || state == 5);
}

static bool modem_ready(void)
{
    char response[512]; int signal = -1;
    if (command("AT", response, sizeof(response), 2000) != REPLY_OK) {
        set_status("MODEM NOT FOUND"); return false;
    }
    if (command("ATE0", response, sizeof(response), 2000) != REPLY_OK) return false;
    if (command("ATI", response, sizeof(response), 3000) == REPLY_OK)
        ESP_LOGI(TAG, "Modem identification: %.180s", response);
    if (command("AT+CPIN?", response, sizeof(response), 3000) != REPLY_OK ||
        !strstr(response, "+CPIN: READY")) { set_status("NO SIM"); return false; }
    if (command("AT+CEREG?", response, sizeof(response), 3000) != REPLY_OK || !registered(response)) {
        set_status("SEARCHING NETWORK"); return false;
    }
    if (command("AT+CSQ", response, sizeof(response), 3000) == REPLY_OK) {
        const char *p = strstr(response, "+CSQ:");
        if (p) (void)sscanf(p, "+CSQ: %d", &signal);
    }
    portENTER_CRITICAL(&s_mux); s_health.signal = signal; portEXIT_CRITICAL(&s_mux);
    if (command("AT+CMGF=1", response, sizeof(response), 3000) != REPLY_OK) {
        set_status("SMS FAILED"); return false;
    }
    set_status("GSM READY"); return true;
}

/* Returns 1 accepted by modem, 0 failed before submission or explicit error,
 * -1 unknown after Ctrl+Z. Unknown is never retried automatically. */
static int send_sms(const char *number, const char *message)
{
    char response[512], cmd[40];
    snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"\r", number);
    uart_flush_input(GSM_UART);
    if (uart_write_bytes(GSM_UART, cmd, strlen(cmd)) < 0) return 0;
    if (read_reply(response, sizeof(response), 10000, true) != REPLY_PROMPT) {
        const char esc = 27; (void)uart_write_bytes(GSM_UART, &esc, 1);
        return 0;
    }
    size_t len = strlen(message);
    if (uart_write_bytes(GSM_UART, message, len) != (int)len) {
        const char esc = 27; (void)uart_write_bytes(GSM_UART, &esc, 1); return 0;
    }
    const char ctrl_z = 26;
    if (uart_write_bytes(GSM_UART, &ctrl_z, 1) != 1) return -1;
    reply_t result = read_reply(response, sizeof(response), 60000, false);
    if (result == REPLY_ERROR) return 0;
    int reference = -1; const char *p = strstr(response, "+CMGS:");
    if (result == REPLY_OK && p && sscanf(p, "+CMGS: %d", &reference) == 1 && reference >= 0) {
        ESP_LOGI(TAG, "SMS accepted by modem, reference %d; delivery not confirmed", reference);
        return 1;
    }
    return -1;
}

static void format_sms(const sms_job_t *job, char *out, size_t cap)
{
    if (job->manual) { snprintf(out, cap, "S.L.I.D.E. EXPERIMENTAL test message; prototype only."); return; }
    const slide_alert_event_t *e = &job->event;
    char gps[48], sensors[48];
    int64_t age = e->fix_age_s + esp_timer_get_time() / 1000000 - e->created_s;
    if (!strcmp(e->gps_status, "FRESH") && e->fix_age_s >= 0 && age >= 0 && age <= GPS_FRESH_S)
        snprintf(gps, sizeof(gps), "GPS %.5f,%.5f", e->latitude, e->longitude);
    else snprintf(gps, sizeof(gps), "GPS unavailable/stale");
    slide_gsm_sensor_summary(sensors, sizeof(sensors));
    snprintf(out, cap, "EXPERIMENTAL S.L.I.D.E. %s %s %.1f limit %.1f; %s; %.40s", e->severity, e->sensor, e->value, e->threshold, gps, sensors);
}

static void gsm_task(void *arg)
{
    (void)arg;
    uart_config_t cfg = { .baud_rate = SLIDE_GSM_BAUD, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT };
    esp_err_t err = uart_driver_install(GSM_UART, 2048, 0, 0, NULL, 0);
    if (err == ESP_OK) err = uart_param_config(GSM_UART, &cfg);
    if (err == ESP_OK) err = uart_set_pin(GSM_UART, 25, 26, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) { ESP_LOGE(TAG, "UART initialization failed: %s", esp_err_to_name(err)); set_status("SMS FAILED"); vTaskDelete(NULL); return; }
    int64_t last_submit = 0; unsigned backoff = 2;
    for (;;) {
        if (!modem_ready()) {
            vTaskDelay(pdMS_TO_TICKS(backoff * 1000));
            if (backoff < 60) backoff = backoff > 30 ? 60 : backoff * 2;
            continue;
        }
        backoff = 2;
        sms_job_t job;
        if (xQueueReceive(s_queue, &job, pdMS_TO_TICKS(10000)) != pdTRUE) continue;
        char message[160]; format_sms(&job, message, sizeof(message));
        for (unsigned i = 0; i < sizeof(s_recipients)/sizeof(s_recipients[0]); ++i) {
            if (!valid_number(s_recipients[i])) continue;
            int64_t delay_us = RATE_US - (esp_timer_get_time() - last_submit);
            if (last_submit && delay_us > 0) vTaskDelay(pdMS_TO_TICKS((delay_us + 999) / 1000));
            int result = 0;
            for (unsigned attempt = 0; attempt < 3; ++attempt) {
                if (!modem_ready()) { vTaskDelay(pdMS_TO_TICKS((2U << attempt) * 1000)); continue; }
                result = send_sms(s_recipients[i], message);
                last_submit = esp_timer_get_time();
                /* Never retry after submission: even explicit modem failures may be ambiguous. */
                break;
            }
            portENTER_CRITICAL(&s_mux);
            if (result > 0) ++s_health.accepted;
            else if (result < 0) ++s_health.uncertain;
            else ++s_health.failed;
            portEXIT_CRITICAL(&s_mux);
            set_status(result > 0 ? "SMS ACCEPTED" : "SMS FAILED");
            if (result < 0) ESP_LOGW(TAG, "SMS outcome unknown; not retried");
        }
    }
}

void slide_gsm_start(void)
{
    if (!SLIDE_GSM_HARDWARE_TEST) { ESP_LOGI(TAG, "GSM DISABLED"); return; }
    bool any = false;
    for (unsigned i = 0; i < sizeof(s_recipients)/sizeof(s_recipients[0]); ++i) {
        if (!s_recipients[i][0]) continue;
        if (!valid_number(s_recipients[i])) { ESP_LOGE(TAG, "Invalid recipient configuration"); set_status("SMS FAILED"); return; }
        any = true;
    }
    if (!any) { ESP_LOGE(TAG, "No SMS recipient configured"); set_status("SMS FAILED"); return; }
    s_queue = xQueueCreate(GSM_QUEUE_SIZE, sizeof(sms_job_t));
    if (!s_queue) { set_status("SMS FAILED"); return; }
    set_status("GSM INITIALIZING");
    if (xTaskCreate(gsm_task, "gsm_task", 6144, NULL, 2, NULL) != pdPASS) {
        vQueueDelete(s_queue); s_queue = NULL; set_status("SMS FAILED");
    }
}
