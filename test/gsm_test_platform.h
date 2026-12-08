#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#define SLIDE_GSM_HARDWARE_TEST 1
#define SLIDE_GSM_RECIPIENT_1 "+10000000000"
#define SLIDE_GSM_RECIPIENT_2 ""
#define UART_NUM_1 1
#define UART_DATA_8_BITS 8
#define UART_PARITY_DISABLE 0
#define UART_STOP_BITS_1 1
#define UART_HW_FLOWCTRL_DISABLE 0
#define UART_SCLK_DEFAULT 0
#define UART_PIN_NO_CHANGE -1
#define ESP_OK 0
#define pdTRUE 1
#define pdPASS 1
#define pdMS_TO_TICKS(x) (x)
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)(x))
#define portEXIT_CRITICAL(x) ((void)(x))
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
typedef int esp_err_t;
typedef int BaseType_t;
typedef int portMUX_TYPE;
typedef struct { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; } uart_config_t;
typedef struct test_queue *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned n, unsigned size);
BaseType_t xQueueSend(QueueHandle_t q, const void *item, unsigned ticks);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, unsigned ticks);
unsigned uxQueueMessagesWaiting(QueueHandle_t q);
void vQueueDelete(QueueHandle_t q);
void vTaskDelay(unsigned ticks);
void vTaskDelete(void *p);
int xTaskCreate(void (*fn)(void *), const char *name, unsigned stack, void *arg, unsigned priority, void *handle);
int64_t esp_timer_get_time(void);
const char *esp_err_to_name(int e);
int uart_read_bytes(int port, void *out, unsigned n, unsigned timeout);
int uart_write_bytes(int port, const void *data, size_t n);
int uart_flush_input(int port);
int uart_driver_install(int port, int a, int b, int c, void *d, int e);
int uart_param_config(int port, const uart_config_t *cfg);
int uart_set_pin(int port, int tx, int rx, int rts, int cts);
