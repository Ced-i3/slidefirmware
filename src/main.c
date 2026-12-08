#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/rmt_rx.h"
#include "driver/sdspi_host.h"
#include "driver/spi_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "slide_alerts.h"
#include "slide_gsm.h"
#include "slide_gps.h"
#include "slide_network.h"
#include "slide_uploader.h"

// ----------------------------- Pin map ------------------------------------

#define SOIL_ADC_GPIO              GPIO_NUM_34
#define SOIL_ADC_CHANNEL           ADC_CHANNEL_6
#define RAIN_ADC_GPIO              GPIO_NUM_35
#define RAIN_ADC_CHANNEL           ADC_CHANNEL_7
#define ADC_SAMPLE_COUNT           16
#define ADC_RAW_MAX                4095  // ESP32 ADC1 default bit width is 12 bits.

#define DHT11_GPIO                 GPIO_NUM_27
#define DHT11_START_LOW_MS         20
#define DHT11_RX_WAIT_MS           80
#define DHT11_RMT_RESOLUTION_HZ    1000000U  // One RMT tick is one microsecond.
#define DHT11_RMT_SYMBOL_COUNT     64
#define DHT11_RMT_MIN_PULSE_NS     1000U
#define DHT11_RMT_MAX_PULSE_NS     32000000U

#define LCD_I2C_PORT               I2C_NUM_0
#define LCD_SDA_GPIO               GPIO_NUM_21
#define LCD_SCL_GPIO               GPIO_NUM_22
#define LCD_I2C_HZ                 100000U
#define LCD_I2C_TIMEOUT_MS         50
#define I2C_MUTEX_WAIT_MS          100
#define MPU_I2C_TIMEOUT_MS         50
#define MPU_PERIOD_MS              200
#define MPU_RETRY_MS               2000
#define LCD_PERIOD_MS              500
#define LCD_PAGE_MS                2000
#define MPU_FAILURE_LIMIT          3
#define MPU_REG_CONFIG             0x1A
#define MPU_REG_GYRO_CONFIG        0x1B
#define MPU_REG_ACCEL_CONFIG       0x1C
#define MPU_REG_ACCEL_CONFIG_2     0x1D  // MPU-6500 only.
#define MPU_REG_ACCEL_XOUT_H       0x3B
#define MPU_REG_PWR_MGMT_1         0x6B
#define MPU_REG_PWR_MGMT_2         0x6C
#define MPU_REG_WHO_AM_I           0x75
#define MPU6050_ID                 0x68
#define MPU6500_ID                 0x70

// Common PCF8574 backpack mapping. Override these compile-time definitions if
// the backpack uses different expander outputs.
#ifndef LCD_PCF8574_RS_BIT
#define LCD_PCF8574_RS_BIT         0
#endif
#ifndef LCD_PCF8574_ENABLE_BIT
#define LCD_PCF8574_ENABLE_BIT     2
#endif
#ifndef LCD_PCF8574_BACKLIGHT_BIT
#define LCD_PCF8574_BACKLIGHT_BIT  3
#endif
#ifndef LCD_PCF8574_D4_BIT
#define LCD_PCF8574_D4_BIT         4
#endif
#ifndef LCD_PCF8574_D5_BIT
#define LCD_PCF8574_D5_BIT         5
#endif
#ifndef LCD_PCF8574_D6_BIT
#define LCD_PCF8574_D6_BIT         6
#endif
#ifndef LCD_PCF8574_D7_BIT
#define LCD_PCF8574_D7_BIT         7
#endif
#ifndef LCD_BACKLIGHT_ACTIVE_LOW
#define LCD_BACKLIGHT_ACTIVE_LOW   0
#endif

#define SD_SCK_GPIO                GPIO_NUM_18
#define SD_MISO_GPIO               GPIO_NUM_19
#define SD_MOSI_GPIO               GPIO_NUM_23
#define SD_CS_GPIO                 GPIO_NUM_13
#define SD_MOUNT_POINT             "/sdcard"
#define SD_SPI_FREQUENCY_KHZ       4000U

#define SAMPLE_PERIOD_MS           2500
#define SLIDE_ENABLE_SD_LOGGING    0  // Deferred for this firmware phase.
#define TAG                        "SLIDE"

// -------------------------- Shared state ----------------------------------

typedef struct {
    bool soil_valid;
    bool rain_valid;
    bool dht_valid;
    int soil_adc;
    int rain_adc;
    int temperature_c;
    int humidity_pct;
    int64_t uptime_s;
} sensor_sample_t;

typedef enum {
    MPU_STARTING,
    MPU_ONLINE,
    MPU_OFFLINE,
    MPU_UNSUPPORTED,
} mpu_status_t;

typedef struct {
    bool valid;
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float accel_g[3];
    float gyro_dps[3];
    bool angles_valid;
    float pitch_deg;
    float roll_deg;
} mpu_sample_t;

typedef struct {
    sensor_sample_t environment;
    mpu_sample_t mpu;
    mpu_status_t mpu_status;
    uint8_t mpu_address;
    uint8_t mpu_identity;
    bool lcd_online;
    bool environment_sampled;
    int64_t environment_last_success_us;
    int64_t mpu_last_success_us;
} system_state_t;

static system_state_t s_state;
static SemaphoreHandle_t s_state_mutex;
static SemaphoreHandle_t s_i2c_mutex;

static adc_oneshot_unit_handle_t s_adc1;
static bool s_soil_adc_ready;
static bool s_rain_adc_ready;

static rmt_channel_handle_t s_dht_rmt_channel;
static SemaphoreHandle_t s_dht_rx_done;
static volatile size_t s_dht_received_symbol_count;
static rmt_symbol_word_t s_dht_rmt_symbols[DHT11_RMT_SYMBOL_COUNT];

typedef struct {
    uint8_t level;
    uint32_t duration_us;
} dht_pulse_t;

static dht_pulse_t s_dht_pulses[DHT11_RMT_SYMBOL_COUNT * 2];

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_lcd_i2c_device;
static uint8_t s_lcd_address;
static bool s_lcd_ready;
static i2c_master_dev_handle_t s_mpu_i2c_device;
static uint8_t s_mpu_address;
static uint8_t s_mpu_last_identity;
static uint8_t s_mpu_model;

#if SLIDE_ENABLE_SD_LOGGING
static sdmmc_card_t *s_sd_card;
static bool s_sd_ready;
#endif

// --------------------------- ADC sensors ----------------------------------

static void init_adc(void)
{
    const adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&unit_config, &s_adc1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC1 initialization failed: %s", esp_err_to_name(err));
        ESP_LOGE(TAG, "[INIT] Soil ADC GPIO34: unavailable");
        ESP_LOGE(TAG, "[INIT] Rain ADC GPIO35: unavailable");
        return;
    }

    const adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };

    err = adc_oneshot_config_channel(s_adc1, SOIL_ADC_CHANNEL, &channel_config);
    s_soil_adc_ready = (err == ESP_OK);
    if (s_soil_adc_ready) {
        ESP_LOGI(TAG, "[INIT] Soil ADC GPIO34 (ADC1 channel 6): OK");
    } else {
        ESP_LOGE(TAG, "[INIT] Soil ADC GPIO34 configuration failed: %s", esp_err_to_name(err));
    }

    err = adc_oneshot_config_channel(s_adc1, RAIN_ADC_CHANNEL, &channel_config);
    s_rain_adc_ready = (err == ESP_OK);
    if (s_rain_adc_ready) {
        ESP_LOGI(TAG, "[INIT] Rain ADC GPIO35 (ADC1 channel 7): OK");
    } else {
        ESP_LOGE(TAG, "[INIT] Rain ADC GPIO35 configuration failed: %s", esp_err_to_name(err));
    }
}

static bool read_adc_average(adc_channel_t channel, bool channel_ready,
                             const char *sensor_name, int *average)
{
    if (!channel_ready || s_adc1 == NULL || average == NULL) {
        ESP_LOGW(TAG, "%s ADC is unavailable", sensor_name);
        return false;
    }

    int64_t total = 0;
    for (int sample = 0; sample < ADC_SAMPLE_COUNT; ++sample) {
        int raw = 0;
        esp_err_t err = adc_oneshot_read(s_adc1, channel, &raw);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "%s ADC read failed: %s", sensor_name, esp_err_to_name(err));
            return false;
        }
        if (raw < 0 || raw > ADC_RAW_MAX) {
            ESP_LOGW(TAG, "%s ADC returned out-of-range raw value: %d", sensor_name, raw);
            return false;
        }
        total += raw;
    }

    *average = (int)(total / ADC_SAMPLE_COUNT);
    return true;
}

// ------------------------------ DHT11 -------------------------------------

static bool IRAM_ATTR dht11_rx_done_callback(rmt_channel_handle_t channel,
                                             const rmt_rx_done_event_data_t *event_data,
                                             void *user_context)
{
    (void)channel;
    SemaphoreHandle_t completion = (SemaphoreHandle_t)user_context;
    s_dht_received_symbol_count = event_data->num_symbols;

    BaseType_t higher_priority_task_woken = pdFALSE;
    xSemaphoreGiveFromISR(completion, &higher_priority_task_woken);
    return higher_priority_task_woken == pdTRUE;
}

static void dht11_release_resources(void)
{
    if (s_dht_rmt_channel != NULL) {
        esp_err_t err = rmt_del_channel(s_dht_rmt_channel);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "DHT11 RMT cleanup failed: %s", esp_err_to_name(err));
        }
        s_dht_rmt_channel = NULL;
    }
    if (s_dht_rx_done != NULL) {
        vSemaphoreDelete(s_dht_rx_done);
        s_dht_rx_done = NULL;
    }
}

static bool init_dht11(void)
{
    const gpio_config_t gpio_cfg = {
        .pin_bit_mask = 1ULL << DHT11_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&gpio_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] DHT11 GPIO27 setup failed: %s", esp_err_to_name(err));
        return false;
    }

    s_dht_rx_done = xSemaphoreCreateBinary();
    if (s_dht_rx_done == NULL) {
        ESP_LOGE(TAG, "[INIT] DHT11 completion semaphore allocation failed");
        return false;
    }

    const rmt_rx_channel_config_t rx_config = {
        .gpio_num = DHT11_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = DHT11_RMT_RESOLUTION_HZ,
        .mem_block_symbols = DHT11_RMT_SYMBOL_COUNT,
    };
    err = rmt_new_rx_channel(&rx_config, &s_dht_rmt_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] DHT11 RMT receiver setup failed: %s", esp_err_to_name(err));
        dht11_release_resources();
        return false;
    }

    const rmt_rx_event_callbacks_t callbacks = {
        .on_recv_done = dht11_rx_done_callback,
    };
    err = rmt_rx_register_event_callbacks(s_dht_rmt_channel, &callbacks, s_dht_rx_done);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] DHT11 RMT callback setup failed: %s", esp_err_to_name(err));
        dht11_release_resources();
        return false;
    }

    err = rmt_enable(s_dht_rmt_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] DHT11 RMT receiver enable failed: %s", esp_err_to_name(err));
        dht11_release_resources();
        return false;
    }

    ESP_LOGI(TAG, "[INIT] DHT11 GPIO27: ready (RMT timing capture)");
    return true;
}

static bool dht_duration_between(uint32_t duration, uint32_t minimum, uint32_t maximum)
{
    return duration >= minimum && duration <= maximum;
}

static bool decode_dht11_frame(const rmt_symbol_word_t *symbols, size_t symbol_count,
                               int *temperature_c, int *humidity_pct)
{
    size_t pulse_count = 0;
    for (size_t i = 0; i < symbol_count; ++i) {
        if (symbols[i].duration0 != 0 && pulse_count < (sizeof(s_dht_pulses) / sizeof(s_dht_pulses[0]))) {
            s_dht_pulses[pulse_count++] = (dht_pulse_t) {
                .level = (uint8_t)symbols[i].level0,
                .duration_us = symbols[i].duration0,
            };
        }
        if (symbols[i].duration1 != 0 && pulse_count < (sizeof(s_dht_pulses) / sizeof(s_dht_pulses[0]))) {
            s_dht_pulses[pulse_count++] = (dht_pulse_t) {
                .level = (uint8_t)symbols[i].level1,
                .duration_us = symbols[i].duration1,
            };
        }
    }

    // Capture includes the host's long start-low signal. Find the sensor's
    // response pair (about 80 us low, then about 80 us high) after it.
    size_t data_pulse_start = SIZE_MAX;
    for (size_t i = 0; i + 1 < pulse_count; ++i) {
        if (s_dht_pulses[i].level == 0 && s_dht_pulses[i + 1].level == 1 &&
            dht_duration_between(s_dht_pulses[i].duration_us, 55, 110) &&
            dht_duration_between(s_dht_pulses[i + 1].duration_us, 55, 120)) {
            data_pulse_start = i + 2;
            break;
        }
    }

    if (data_pulse_start == SIZE_MAX || data_pulse_start + 80 > pulse_count) {
        ESP_LOGW(TAG, "DHT11 timeout or incomplete frame (%u pulses)", (unsigned)pulse_count);
        return false;
    }

    uint8_t frame[5] = {0};
    for (size_t bit = 0; bit < 40; ++bit) {
        const dht_pulse_t *low = &s_dht_pulses[data_pulse_start + (bit * 2)];
        const dht_pulse_t *high = &s_dht_pulses[data_pulse_start + (bit * 2) + 1];
        if (low->level != 0 || high->level != 1 ||
            !dht_duration_between(low->duration_us, 25, 85) ||
            !dht_duration_between(high->duration_us, 10, 100)) {
            ESP_LOGW(TAG, "DHT11 invalid pulse timing at data bit %u", (unsigned)bit);
            return false;
        }

        frame[bit / 8] = (uint8_t)((frame[bit / 8] << 1) | (high->duration_us >= 45 ? 1 : 0));
    }

    const uint8_t checksum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    if (frame[4] != checksum) {
        ESP_LOGW(TAG, "DHT11 checksum mismatch (received 0x%02X, expected 0x%02X)",
                 (unsigned)frame[4], (unsigned)checksum);
        return false;
    }

    // Newer Aosong DHT11 revisions can report fractional bytes. Temperature
    // byte 3 uses bit 7 as its sign and bits 0-6 as decimal digits.
    const unsigned humidity_fraction = frame[1];
    const unsigned temperature_fraction = frame[3] & 0x7fU;
    const bool negative_temperature = (frame[3] & 0x80U) != 0;
    const int temperature_whole = negative_temperature ? -(int)frame[2] : (int)frame[2];

    // Check the complete measurement against Aosong's 5-95% RH and -20 to
    // 60 C limits, including fractional parts at the range endpoints.
    if (humidity_fraction > 99 || temperature_fraction > 99 ||
        frame[0] < 5 || frame[0] > 95 ||
        (frame[0] == 95 && humidity_fraction != 0) ||
        temperature_whole < -20 || temperature_whole > 60 ||
        (temperature_whole == -20 && temperature_fraction != 0) ||
        (temperature_whole == 60 && temperature_fraction != 0)) {
        ESP_LOGW(TAG, "DHT11 out-of-range frame: RH=%u.%u, T=%s%u.%u C",
                 (unsigned)frame[0], humidity_fraction,
                 negative_temperature ? "-" : "", (unsigned)frame[2], temperature_fraction);
        return false;
    }

    // The existing LCD, serial, and CSV fields store whole units. Preserve
    // their format while accepting valid fractional measurements.
    *humidity_pct = frame[0];
    *temperature_c = temperature_whole;
    return true;
}

static bool read_dht11(int *temperature_c, int *humidity_pct)
{
    if (s_dht_rmt_channel == NULL || s_dht_rx_done == NULL) {
        ESP_LOGW(TAG, "DHT11 reader is unavailable");
        return false;
    }

    // Drain any stale completion notification before arming the next frame.
    (void)xSemaphoreTake(s_dht_rx_done, 0);
    s_dht_received_symbol_count = 0;

    // Arm capture before driving the start signal so the first sensor response
    // pulse cannot be missed. The max duration permits the host's 20-30 ms
    // start-low pulse while remaining within RMT's 15-bit duration range.
    const rmt_receive_config_t receive_config = {
        .signal_range_min_ns = DHT11_RMT_MIN_PULSE_NS,
        .signal_range_max_ns = DHT11_RMT_MAX_PULSE_NS,
    };
    esp_err_t err = rmt_receive(s_dht_rmt_channel, s_dht_rmt_symbols,
                                sizeof(s_dht_rmt_symbols), &receive_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DHT11 RMT receive could not start: %s", esp_err_to_name(err));
        return false;
    }

    err = gpio_set_direction(DHT11_GPIO, GPIO_MODE_INPUT_OUTPUT_OD);
    if (err == ESP_OK) {
        err = gpio_set_level(DHT11_GPIO, 0);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DHT11 start signal setup failed: %s", esp_err_to_name(err));
        (void)gpio_set_direction(DHT11_GPIO, GPIO_MODE_INPUT);
        return false;
    }

    // DHT11 requires a host start-low signal of at least 18 ms. The sensor
    // response is captured by RMT, so interrupts remain enabled during data.
    // Add one tick because pdMS_TO_TICKS rounds down and vTaskDelay starts
    // counting at the next tick boundary.
    vTaskDelay(pdMS_TO_TICKS(DHT11_START_LOW_MS) + 1);
    err = gpio_set_level(DHT11_GPIO, 1); // Release the open-drain line.
    if (err == ESP_OK) {
        err = gpio_set_direction(DHT11_GPIO, GPIO_MODE_INPUT);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DHT11 data-line release failed: %s", esp_err_to_name(err));
        (void)gpio_set_direction(DHT11_GPIO, GPIO_MODE_INPUT);
        return false;
    }

    if (xSemaphoreTake(s_dht_rx_done, pdMS_TO_TICKS(DHT11_RX_WAIT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "DHT11 response timed out");
        return false;
    }

    size_t symbol_count = s_dht_received_symbol_count;
    if (symbol_count > DHT11_RMT_SYMBOL_COUNT) {
        ESP_LOGW(TAG, "DHT11 RMT returned an invalid symbol count (%u)", (unsigned)symbol_count);
        return false;
    }
    return decode_dht11_frame(s_dht_rmt_symbols, symbol_count,
                              temperature_c, humidity_pct);
}

// ------------------------------- LCD --------------------------------------

static uint8_t lcd_bit_mask(unsigned bit)
{
    return (uint8_t)(1U << bit);
}

static uint8_t lcd_backlight_mask(void)
{
    return lcd_bit_mask(LCD_PCF8574_BACKLIGHT_BIT);
}

static uint8_t lcd_pack_nibble(uint8_t nibble, bool register_select)
{
    const unsigned data_bits[4] = {
        LCD_PCF8574_D4_BIT,
        LCD_PCF8574_D5_BIT,
        LCD_PCF8574_D6_BIT,
        LCD_PCF8574_D7_BIT,
    };
    uint8_t output = LCD_BACKLIGHT_ACTIVE_LOW ? 0 : lcd_backlight_mask();
    if (register_select) {
        output |= lcd_bit_mask(LCD_PCF8574_RS_BIT);
    }
    for (unsigned bit = 0; bit < 4; ++bit) {
        if ((nibble & (1U << bit)) != 0) {
            output |= lcd_bit_mask(data_bits[bit]);
        }
    }
    // The RW pin is deliberately kept low; reads are not used.
    return output;
}

static esp_err_t lcd_expander_write(uint8_t value)
{
    if (s_lcd_i2c_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(I2C_MUTEX_WAIT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(s_lcd_i2c_device, &value, sizeof(value), LCD_I2C_TIMEOUT_MS);
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

static esp_err_t lcd_send_nibble(uint8_t nibble, bool register_select)
{
    const uint8_t enable_mask = lcd_bit_mask(LCD_PCF8574_ENABLE_BIT);
    const uint8_t output = lcd_pack_nibble((uint8_t)(nibble & 0x0F), register_select);

    esp_err_t err = lcd_expander_write((uint8_t)(output | enable_mask));
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(1);
    err = lcd_expander_write((uint8_t)(output & (uint8_t)~enable_mask));
    if (err == ESP_OK) {
        esp_rom_delay_us(50);
    }
    return err;
}

static esp_err_t lcd_write_byte(uint8_t value, bool register_select)
{
    esp_err_t err = lcd_send_nibble((uint8_t)(value >> 4), register_select);
    if (err != ESP_OK) {
        return err;
    }
    return lcd_send_nibble((uint8_t)(value & 0x0F), register_select);
}

static esp_err_t lcd_command(uint8_t command)
{
    esp_err_t err = lcd_write_byte(command, false);
    if (err == ESP_OK && (command == 0x01 || command == 0x02)) {
        esp_rom_delay_us(2000);
    }
    return err;
}

static esp_err_t lcd_write_line(unsigned row, const char *text)
{
    const uint8_t address = row == 0 ? 0x80 : 0xC0;
    esp_err_t err = lcd_command(address);
    if (err != ESP_OK) {
        return err;
    }

    bool text_ended = false;
    for (unsigned column = 0; column < 16; ++column) {
        char character = ' ';
        if (!text_ended) {
            character = text[column];
            if (character == '\0') {
                text_ended = true;
                character = ' ';
            }
        }
        err = lcd_write_byte((uint8_t)character, true);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static void lcd_release_resources(void)
{
    if (s_lcd_i2c_device != NULL) {
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
        (void)i2c_master_bus_rm_device(s_lcd_i2c_device);
        s_lcd_i2c_device = NULL;
        xSemaphoreGive(s_i2c_mutex);
    }
    s_lcd_ready = false;
}

static bool init_i2c_bus(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = LCD_I2C_PORT,
        .sda_io_num = LCD_SDA_GPIO,
        .scl_io_num = LCD_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_config, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] Shared I2C bus failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static bool init_lcd(void)
{
    if (s_i2c_bus == NULL) {
        return false;
    }

    const uint8_t candidate_addresses[] = {0x27, 0x3F};
    s_lcd_address = 0;
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < sizeof(candidate_addresses); ++i) {
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
        err = i2c_master_probe(s_i2c_bus, candidate_addresses[i], LCD_I2C_TIMEOUT_MS);
        xSemaphoreGive(s_i2c_mutex);
        if (err == ESP_OK) {
            s_lcd_address = candidate_addresses[i];
            break;
        }
    }
    if (s_lcd_address == 0) {
        lcd_release_resources();
        return false;
    }

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = s_lcd_address,
        .scl_speed_hz = LCD_I2C_HZ,
    };
    xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    err = i2c_master_bus_add_device(s_i2c_bus, &device_config, &s_lcd_i2c_device);
    xSemaphoreGive(s_i2c_mutex);
    if (err != ESP_OK) {
        lcd_release_resources();
        return false;
    }

    // HD44780-compatible initialization sequence for 4-bit, two-line mode.
    vTaskDelay(pdMS_TO_TICKS(60));
    err = lcd_send_nibble(0x03, false);
    if (err == ESP_OK) {
        esp_rom_delay_us(5000);
        err = lcd_send_nibble(0x03, false);
    }
    if (err == ESP_OK) {
        esp_rom_delay_us(150);
        err = lcd_send_nibble(0x03, false);
    }
    if (err == ESP_OK) {
        err = lcd_send_nibble(0x02, false);
    }
    if (err == ESP_OK) {
        err = lcd_command(0x28); // 4-bit, two lines, 5x8 font.
    }
    if (err == ESP_OK) {
        err = lcd_command(0x0C); // Display on, cursor and blink off.
    }
    if (err == ESP_OK) {
        err = lcd_command(0x06); // Increment cursor, no display shift.
    }
    if (err == ESP_OK) {
        err = lcd_command(0x01); // Clear display.
    }
    if (err != ESP_OK) {
        lcd_release_resources();
        return false;
    }

    s_lcd_ready = true;
    ESP_LOGI(TAG, "[INIT] LCD: detected at 0x%02X (GPIO21 SDA, GPIO22 SCL)",
             (unsigned)s_lcd_address);
    return true;
}

static esp_err_t update_lcd(const system_state_t *state,
                            const slide_network_lcd_t *network, unsigned page)
{
    char line1[17];
    char line2[17];
    char soil_value[8];
    char rain_value[8];
    const sensor_sample_t *sample = &state->environment;

    if (page == 2 && state->mpu_status == MPU_OFFLINE) {
        (void)snprintf(line1, sizeof(line1), "MPU DISCONNECTED");
        (void)snprintf(line2, sizeof(line2), "Check I2C 0x%02X",
                       (unsigned)(state->mpu_address ? state->mpu_address : 0x68));
    } else if (page == 2 && state->mpu_status == MPU_UNSUPPORTED) {
        (void)snprintf(line1, sizeof(line1), "MPU UNSUPPORTED");
        (void)snprintf(line2, sizeof(line2), "ID:0x%02X at 0x%02X",
                       (unsigned)state->mpu_identity, (unsigned)state->mpu_address);
    } else if (page == 0) {
        if (!state->environment_sampled) {
            (void)snprintf(line1, sizeof(line1), "ENV INITIALIZING");
        } else if (sample->dht_valid) {
            (void)snprintf(line1, sizeof(line1), "T:%dC H:%d%%",
                           sample->temperature_c, sample->humidity_pct);
        } else {
            (void)snprintf(line1, sizeof(line1), "T:ERR H:ERR");
        }
        (void)snprintf(line2, sizeof(line2), "%s",
                       state->environment_sampled ? "ENV 2.5s UPDATE" : "Please wait...");
    } else if (page == 1) {
        if (!state->environment_sampled) {
            (void)snprintf(line1, sizeof(line1), "ADC INITIALIZING");
            (void)snprintf(line2, sizeof(line2), "Please wait...");
        } else {
            if (sample->soil_valid) {
                (void)snprintf(soil_value, sizeof(soil_value), "%d", sample->soil_adc);
            } else {
                (void)snprintf(soil_value, sizeof(soil_value), "ERR");
            }
            if (sample->rain_valid) {
                (void)snprintf(rain_value, sizeof(rain_value), "%d", sample->rain_adc);
            } else {
                (void)snprintf(rain_value, sizeof(rain_value), "ERR");
            }
            (void)snprintf(line1, sizeof(line1), "ADC RAW VALUES");
            (void)snprintf(line2, sizeof(line2), "S:%.4s R:%.4s", soil_value, rain_value);
        }
    } else if (page == 2) {
        if (state->mpu_status == MPU_STARTING) {
            (void)snprintf(line1, sizeof(line1), "MPU INITIALIZING");
        } else {
            (void)snprintf(line1, sizeof(line1), "%s ONLINE",
                           state->mpu_identity == MPU6500_ID ? "MPU-6500" : "MPU-6050");
        }
        if (state->mpu_status == MPU_STARTING) {
            (void)snprintf(line2, sizeof(line2), "Please wait...");
        } else if (state->mpu.angles_valid) {
            (void)snprintf(line2, sizeof(line2), "P:%+d R:%+d",
                           (int)lroundf(state->mpu.pitch_deg),
                           (int)lroundf(state->mpu.roll_deg));
        } else {
            (void)snprintf(line2, sizeof(line2), "MPU DATA ERROR");
        }
    } else if (page == 3) {
        if (network->connected) {
            (void)snprintf(line1, sizeof(line1), "WIFI CONNECTED");
            (void)snprintf(line2, sizeof(line2), "%.16s", network->ip);
        } else if (network->connecting) {
            (void)snprintf(line1, sizeof(line1), "WIFI CONNECTING");
            (void)snprintf(line2, sizeof(line2), "Please wait...");
        } else if (network->setup_active) {
            (void)snprintf(line1, sizeof(line1), "SETUP MODE");
            (void)snprintf(line2, sizeof(line2), "192.168.4.1");
        } else {
            (void)snprintf(line1, sizeof(line1), "WIFI OFFLINE");
            (void)snprintf(line2, sizeof(line2), "Check setup");
        }
    } else if (page == 4) {
        (void)snprintf(line1, sizeof(line1), "SETUP NETWORK");
        (void)snprintf(line2, sizeof(line2), "%.16s", network->setup_ssid);
    } else {
        (void)snprintf(line1, sizeof(line1), "SETUP PASSWORD");
        (void)snprintf(line2, sizeof(line2), "%.16s", network->setup_key);
    }

    esp_err_t err = lcd_write_line(0, line1);
    if (err == ESP_OK) {
        err = lcd_write_line(1, line2);
    }
    return err;
}

// ---------------------------- microSD logging ------------------------------
#if SLIDE_ENABLE_SD_LOGGING

static bool init_sd_card(void)
{
    ESP_LOGI(TAG, "[INIT] Initializing SPI microSD (GPIO18/19/23, CS GPIO13)");

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = SD_SPI_FREQUENCY_KHZ;

    const spi_bus_config_t bus_config = {
        .mosi_io_num = SD_MOSI_GPIO,
        .miso_io_num = SD_MISO_GPIO,
        .sclk_io_num = SD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };
    esp_err_t err = spi_bus_initialize(host.slot, &bus_config, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] SD SPI bus initialization failed: %s", esp_err_to_name(err));
        return false;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = SD_CS_GPIO;
    slot_config.host_id = host.slot;

    const esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false, // Never format or erase a card automatically.
        .max_files = 3,
        .allocation_unit_size = 16 * 1024,
    };

    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config,
                                  &mount_config, &s_sd_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[INIT] SD mount failed: %s; sensor monitoring will continue",
                 esp_err_to_name(err));
        esp_err_t free_err = spi_bus_free(host.slot);
        if (free_err != ESP_OK) {
            ESP_LOGW(TAG, "SD SPI bus cleanup failed: %s", esp_err_to_name(free_err));
        }
        return false;
    }

    s_sd_ready = true;
    ESP_LOGI(TAG, "[INIT] SD Card: mounted at %s; CSV path is %s/slide.csv",
             SD_MOUNT_POINT, SD_MOUNT_POINT);
    return true;
}

static bool append_csv_row(const sensor_sample_t *sample)
{
    if (!s_sd_ready) {
        return false;
    }

    FILE *file = fopen(SD_MOUNT_POINT "/slide.csv", "a+");
    if (file == NULL) {
        ESP_LOGE(TAG, "SD CSV open failed (errno %d): %s", errno, strerror(errno));
        return false;
    }

    bool write_ok = true;
    if (fseek(file, 0, SEEK_END) != 0) {
        ESP_LOGE(TAG, "SD CSV seek failed (errno %d): %s", errno, strerror(errno));
        write_ok = false;
    }

    long file_size = write_ok ? ftell(file) : -1;
    if (write_ok && file_size < 0) {
        ESP_LOGE(TAG, "SD CSV size check failed (errno %d): %s", errno, strerror(errno));
        write_ok = false;
    }
    if (write_ok && file_size == 0 &&
        fprintf(file, "uptime_s,soil_adc,rain_adc,temperature_c,humidity_pct,soil_valid,rain_valid,dht_valid\n") < 0) {
        write_ok = false;
    }

    char soil_text[16] = "NA";
    char rain_text[16] = "NA";
    char temperature_text[16] = "NA";
    char humidity_text[16] = "NA";
    if (sample->soil_valid) {
        (void)snprintf(soil_text, sizeof(soil_text), "%d", sample->soil_adc);
    }
    if (sample->rain_valid) {
        (void)snprintf(rain_text, sizeof(rain_text), "%d", sample->rain_adc);
    }
    if (sample->dht_valid) {
        (void)snprintf(temperature_text, sizeof(temperature_text), "%d", sample->temperature_c);
        (void)snprintf(humidity_text, sizeof(humidity_text), "%d", sample->humidity_pct);
    }

    if (write_ok && fprintf(file, "%" PRId64 ",%s,%s,%s,%s,%d,%d,%d\n",
                            sample->uptime_s, soil_text, rain_text,
                            temperature_text, humidity_text,
                            sample->soil_valid ? 1 : 0,
                            sample->rain_valid ? 1 : 0,
                            sample->dht_valid ? 1 : 0) < 0) {
        write_ok = false;
    }

    if (fclose(file) != 0) {
        ESP_LOGE(TAG, "SD CSV close/flush failed (errno %d): %s", errno, strerror(errno));
        write_ok = false;
    }
    if (!write_ok) {
        ESP_LOGE(TAG, "SD CSV write failed");
    }
    return write_ok;
}
#endif

// ---------------------------- MPU-6050 -----------------------------------

static esp_err_t mpu_read_registers(uint8_t reg, uint8_t *data, size_t length)
{
    if (s_mpu_i2c_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(I2C_MUTEX_WAIT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit_receive(s_mpu_i2c_device, &reg, 1, data,
                                                length, MPU_I2C_TIMEOUT_MS);
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

static esp_err_t mpu_write_register(uint8_t reg, uint8_t value)
{
    const uint8_t command[2] = {reg, value};
    if (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(I2C_MUTEX_WAIT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(s_mpu_i2c_device, command,
                                        sizeof(command), MPU_I2C_TIMEOUT_MS);
    xSemaphoreGive(s_i2c_mutex);
    return err;
}

static esp_err_t mpu_connect(const char **stage)
{
    *stage = "bus unavailable";
    if (s_i2c_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_mpu_i2c_device == NULL) {
        *stage = "address probe";
        esp_err_t err = ESP_ERR_NOT_FOUND;
        const uint8_t addresses[] = {0x68, 0x69};
        for (size_t i = 0; i < sizeof(addresses); ++i) {
            xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
            err = i2c_master_probe(s_i2c_bus, addresses[i], MPU_I2C_TIMEOUT_MS);
            xSemaphoreGive(s_i2c_mutex);
            if (err == ESP_OK) {
                s_mpu_address = addresses[i];
                break;
            }
        }
        if (err != ESP_OK) {
            return err;
        }
        const i2c_device_config_t config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = s_mpu_address,
            .scl_speed_hz = LCD_I2C_HZ,
        };
        *stage = "device registration";
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
        err = i2c_master_bus_add_device(s_i2c_bus, &config, &s_mpu_i2c_device);
        xSemaphoreGive(s_i2c_mutex);
        if (err != ESP_OK) {
            return err;
        }
    }

    uint8_t identity = 0;
    *stage = "WHO_AM_I read";
    esp_err_t err = mpu_read_registers(MPU_REG_WHO_AM_I, &identity, 1);
    if (err != ESP_OK) {
        return err;
    }
    s_mpu_last_identity = identity;
    // AD0 changes the I2C address, not the model's WHO_AM_I value.
    if (identity != MPU6050_ID && identity != MPU6500_ID) {
        *stage = "unsupported WHO_AM_I";
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_mpu_model != identity) {
        ESP_LOGI(TAG, "MPU detected at 0x%02X: MPU-%s (WHO_AM_I=0x%02X)",
                 (unsigned)s_mpu_address,
                 identity == MPU6500_ID ? "6500" : "6050", (unsigned)identity);
        s_mpu_model = identity;
    }

    *stage = "power configuration";
    err = mpu_write_register(MPU_REG_PWR_MGMT_1, 0x01); // Wake, gyro X clock.
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    *stage = "axis power configuration";
    err = mpu_write_register(MPU_REG_PWR_MGMT_2, 0x00); // Enable all six axes.
    if (err != ESP_OK) {
        return err;
    }
    *stage = "filter configuration";
    err = mpu_write_register(MPU_REG_CONFIG, 0x03);
    if (err != ESP_OK) {
        return err;
    }
    *stage = "gyro range configuration";
    err = mpu_write_register(MPU_REG_GYRO_CONFIG, 0x00); // +/-250 deg/s.
    if (err != ESP_OK) {
        return err;
    }
    *stage = "accel range configuration";
    err = mpu_write_register(MPU_REG_ACCEL_CONFIG, 0x00); // +/-2 g.
    if (err != ESP_OK) {
        return err;
    }
    if (identity == MPU6500_ID) {
        // Register 0x1D is MPU-6500-specific: 41 Hz accel low-pass filter.
        *stage = "MPU-6500 accel filter configuration";
        err = mpu_write_register(MPU_REG_ACCEL_CONFIG_2, 0x03);
    }
    return err;
}

static int16_t mpu_word(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)((uint16_t)bytes[0] << 8) | bytes[1]);
}

static esp_err_t mpu_read_sample(mpu_sample_t *sample)
{
    uint8_t bytes[14];
    esp_err_t err = mpu_read_registers(MPU_REG_ACCEL_XOUT_H, bytes, sizeof(bytes));
    if (err != ESP_OK) {
        return err;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        sample->accel_raw[axis] = mpu_word(&bytes[axis * 2]);
        sample->gyro_raw[axis] = mpu_word(&bytes[8 + axis * 2]);
        sample->accel_g[axis] = sample->accel_raw[axis] / 16384.0f;
        sample->gyro_dps[axis] = sample->gyro_raw[axis] / 131.0f;
    }
    const float ax = sample->accel_g[0];
    const float ay = sample->accel_g[1];
    const float az = sample->accel_g[2];
    const float magnitude_squared = ax * ax + ay * ay + az * az;
    sample->valid = true;
    sample->angles_valid = magnitude_squared > 0.0001f;
    if (sample->angles_valid) {
        const float radians_to_degrees = 57.2957795f;
        sample->pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * radians_to_degrees;
        sample->roll_deg = atan2f(ay, az) * radians_to_degrees;
    }
    return ESP_OK;
}

static void mpu_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t retry_at = 0;
    mpu_status_t status = MPU_STARTING;
    unsigned failures = 0;
    while (true) {
        const TickType_t now = xTaskGetTickCount();
        if ((status == MPU_OFFLINE || status == MPU_UNSUPPORTED) &&
            (int32_t)(now - retry_at) < 0) {
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MPU_PERIOD_MS));
            continue;
        }

        const char *stage = "measurement";
        esp_err_t err = ESP_OK;
        mpu_sample_t reading = {0};
        if (status != MPU_ONLINE) {
            err = mpu_connect(&stage);
        }
        if (err == ESP_OK) {
            stage = "measurement";
            err = mpu_read_sample(&reading);
        }
        const mpu_status_t previous = status;
        if (err == ESP_OK) {
            failures = 0;
            status = MPU_ONLINE;
        } else if (err == ESP_ERR_NOT_SUPPORTED &&
                   strcmp(stage, "unsupported WHO_AM_I") == 0) {
            failures = 0; // A valid I2C response is not a disconnection.
            status = MPU_UNSUPPORTED;
            retry_at = now + pdMS_TO_TICKS(MPU_RETRY_MS);
        } else {
            if (failures < MPU_FAILURE_LIMIT) {
                ++failures;
            }
            if (failures >= MPU_FAILURE_LIMIT) {
                status = MPU_OFFLINE;
                retry_at = now + pdMS_TO_TICKS(MPU_RETRY_MS);
            }
        }

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_state.mpu = reading;
        s_state.mpu_status = status;
        s_state.mpu_address = s_mpu_address;
        s_state.mpu_identity = s_mpu_last_identity;
        if (reading.valid) {
            s_state.mpu_last_success_us = esp_timer_get_time();
        }
        xSemaphoreGive(s_state_mutex);

        slide_motion_t motion = {.valid = reading.valid, .at_us = esp_timer_get_time()};
        if (reading.valid) {
            memcpy(motion.accel, reading.accel_g, sizeof(motion.accel));
            memcpy(motion.gyro, reading.gyro_dps, sizeof(motion.gyro));
        }
        slide_alerts_motion(&motion);
        slide_alerts_mpu_health(status == MPU_OFFLINE, status == MPU_UNSUPPORTED);

        if (status == MPU_ONLINE && previous != MPU_ONLINE) {
            ESP_LOGI(TAG, "MPU-%s ONLINE at 0x%02X%s",
                     s_mpu_model == MPU6500_ID ? "6500" : "6050",
                     (unsigned)s_mpu_address,
                     previous == MPU_OFFLINE || previous == MPU_UNSUPPORTED ? " (reconnected)" : "");
        } else if (status == MPU_UNSUPPORTED && previous != MPU_UNSUPPORTED) {
            ESP_LOGE(TAG, "Unsupported MPU identity 0x%02X at 0x%02X; I2C communication works; retrying every %d ms",
                     (unsigned)s_mpu_last_identity, (unsigned)s_mpu_address, MPU_RETRY_MS);
        } else if (status == MPU_OFFLINE && previous != MPU_OFFLINE) {
            ESP_LOGE(TAG, "MPU DISCONNECTED after %u failures; %s: %s; retrying every %d ms",
                     failures, stage, esp_err_to_name(err), MPU_RETRY_MS);
        } else if (err != ESP_OK && failures == 1 && previous == MPU_ONLINE) {
            ESP_LOGW(TAG, "MPU %s failed: %s (failure 1/%d)", stage,
                     esp_err_to_name(err), MPU_FAILURE_LIMIT);
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MPU_PERIOD_MS));
    }
}

// -------------------------- Serial diagnostics ----------------------------

static system_state_t snapshot_state(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    system_state_t snapshot = s_state;
    xSemaphoreGive(s_state_mutex);
    return snapshot;
}

size_t slide_dashboard_json(char *buffer, size_t capacity, const char *section)
{
    if (buffer == NULL || capacity == 0 || section == NULL) return 0;
    const system_state_t state = snapshot_state();
    const sensor_sample_t *env = &state.environment;
    const int64_t now = esp_timer_get_time();
    const int64_t env_age = state.environment_last_success_us > 0 ?
        (now - state.environment_last_success_us) / 1000000 : -1;
    const int64_t mpu_age = state.mpu_last_success_us > 0 ?
        (now - state.mpu_last_success_us) / 1000000 : -1;
    int n = -1;
    if (strcmp(section, "readings") == 0) {
        char soil[16], rain[16], temp[16], humidity[16];
        char ax[24], ay[24], az[24], pitch[24], roll[24];
        if (env->soil_valid) snprintf(soil, sizeof(soil), "%d", env->soil_adc); else strcpy(soil, "null");
        if (env->rain_valid) snprintf(rain, sizeof(rain), "%d", env->rain_adc); else strcpy(rain, "null");
        if (env->dht_valid) {
            snprintf(temp, sizeof(temp), "%d", env->temperature_c);
            snprintf(humidity, sizeof(humidity), "%d", env->humidity_pct);
        } else { strcpy(temp, "null"); strcpy(humidity, "null"); }
        if (state.mpu.valid) {
            snprintf(ax, sizeof(ax), "%.3f", state.mpu.accel_g[0]);
            snprintf(ay, sizeof(ay), "%.3f", state.mpu.accel_g[1]);
            snprintf(az, sizeof(az), "%.3f", state.mpu.accel_g[2]);
        } else { strcpy(ax, "null"); strcpy(ay, "null"); strcpy(az, "null"); }
        if (state.mpu.valid && state.mpu.angles_valid) {
            snprintf(pitch, sizeof(pitch), "%.1f", state.mpu.pitch_deg);
            snprintf(roll, sizeof(roll), "%.1f", state.mpu.roll_deg);
        } else { strcpy(pitch, "null"); strcpy(roll, "null"); }
        n = snprintf(buffer, capacity,
            "{\"uptime_s\":%lld,\"environment_age_s\":%lld,\"mpu_age_s\":%lld,"
            "\"temperature_c\":%s,\"humidity_pct\":%s,\"soil_adc\":%s,\"rain_adc\":%s,"
            "\"accel_g\":[%s,%s,%s],\"pitch_deg\":%s,\"roll_deg\":%s}",
            (long long)(now / 1000000), (long long)env_age, (long long)mpu_age,
            temp, humidity, soil, rain, ax, ay, az, pitch, roll);
    } else if (strcmp(section, "sensors") == 0) {
        slide_alert_snapshot_t warning;
        slide_alerts_snapshot(&warning);
        const char *mpu = state.mpu_status == MPU_ONLINE ? "ONLINE" :
            state.mpu_status == MPU_OFFLINE ? "OFFLINE" :
            state.mpu_status == MPU_UNSUPPORTED ? "ERROR" : "INITIALIZING";
        const char *soil = !state.environment_sampled ? "INITIALIZING" : env->soil_valid ? "ONLINE" : "ERROR";
        const char *rain = !state.environment_sampled ? "INITIALIZING" : env->rain_valid ? "ONLINE" : "ERROR";
        const char *dht = !state.environment_sampled ? "INITIALIZING" : env->dht_valid ? "ONLINE" : "ERROR";
        n = snprintf(buffer, capacity,
            "{\"soil\":\"%s\",\"rain\":\"%s\",\"dht11\":\"%s\","
            "\"mpu\":\"%s\",\"mpu_model\":\"%s\",\"lcd\":\"%s\",\"gps\":\"%s\"}",
            soil, rain, dht, mpu,
            state.mpu_identity == MPU6500_ID ? "MPU-6500" :
            state.mpu_identity == MPU6050_ID ? "MPU-6050" : "UNKNOWN",
            state.lcd_online ? "ONLINE" : "OFFLINE", warning.gps_status);
    } else if (strcmp(section, "telemetry_readings") == 0) {
        slide_alerts_data_snapshot_t alerts;
        slide_alerts_data_snapshot(&alerts);
        const bool mpu_fresh = state.mpu_status == MPU_ONLINE && state.mpu.valid &&
            state.mpu_last_success_us > 0 && now >= state.mpu_last_success_us &&
            now - state.mpu_last_success_us <= 1000000LL;
        char soil[16], rain[16], temp[16], humidity[16];
        char accel_json[88], gyro_json[88];
        char pitch[24], roll[24], tilt[24], soil_wetness[24], rain_wetness[24];
        if (env->soil_valid) snprintf(soil, sizeof(soil), "%d", env->soil_adc); else strcpy(soil, "null");
        if (env->rain_valid) snprintf(rain, sizeof(rain), "%d", env->rain_adc); else strcpy(rain, "null");
        if (env->dht_valid) {
            snprintf(temp, sizeof(temp), "%d", env->temperature_c);
            snprintf(humidity, sizeof(humidity), "%d", env->humidity_pct);
        } else { strcpy(temp, "null"); strcpy(humidity, "null"); }
        if (mpu_fresh) {
            snprintf(accel_json, sizeof(accel_json), "[%.3f,%.3f,%.3f]",
                     state.mpu.accel_g[0], state.mpu.accel_g[1], state.mpu.accel_g[2]);
            snprintf(gyro_json, sizeof(gyro_json), "[%.2f,%.2f,%.2f]",
                     state.mpu.gyro_dps[0], state.mpu.gyro_dps[1], state.mpu.gyro_dps[2]);
        } else {
            strcpy(accel_json, "null"); strcpy(gyro_json, "null");
        }
        if (mpu_fresh && state.mpu.angles_valid) {
            snprintf(pitch, sizeof(pitch), "%.1f", state.mpu.pitch_deg);
            snprintf(roll, sizeof(roll), "%.1f", state.mpu.roll_deg);
        } else { strcpy(pitch, "null"); strcpy(roll, "null"); }
        if (alerts.tilt_valid && isfinite(alerts.tilt_deg))
            snprintf(tilt, sizeof(tilt), "%.2f", alerts.tilt_deg);
        else strcpy(tilt, "null");
        if (env->soil_valid && alerts.adc_valid[0] && isfinite(alerts.adc_wetness[0]))
            snprintf(soil_wetness, sizeof(soil_wetness), "%.1f", alerts.adc_wetness[0]);
        else strcpy(soil_wetness, "null");
        if (env->rain_valid && alerts.adc_valid[1] && isfinite(alerts.adc_wetness[1]))
            snprintf(rain_wetness, sizeof(rain_wetness), "%.1f", alerts.adc_wetness[1]);
        else strcpy(rain_wetness, "null");
        n = snprintf(buffer, capacity,
            "{\"soil_adc_raw\":%s,\"rain_adc_raw\":%s,\"temperature_c\":%s,\"humidity_pct\":%s,"
            "\"accel_g\":%s,\"gyro_dps\":%s,"
            "\"pitch_deg\":%s,\"roll_deg\":%s,\"relative_tilt_deg\":%s,"
            "\"soil_wetness_pct\":%s,\"rain_wetness_pct\":%s}",
            soil, rain, temp, humidity, accel_json, gyro_json,
            pitch, roll, tilt, soil_wetness, rain_wetness);
    } else if (strcmp(section, "alerts") == 0) {
        return slide_alerts_json(buffer, capacity, section);
    }
    return n >= 0 && (size_t)n < capacity ? (size_t)n : 0;
}

static void environment_task(void *arg)
{
    (void)arg;
    // Aosong specifies at least two seconds after power-up before first read.
    vTaskDelay(pdMS_TO_TICKS(2100));
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        sensor_sample_t sample = {.uptime_s = esp_timer_get_time() / 1000000};
        sample.soil_valid = read_adc_average(SOIL_ADC_CHANNEL, s_soil_adc_ready,
                                             "Soil", &sample.soil_adc);
        sample.rain_valid = read_adc_average(RAIN_ADC_CHANNEL, s_rain_adc_ready,
                                             "Rain", &sample.rain_adc);
        sample.dht_valid = s_dht_rmt_channel != NULL &&
                           read_dht11(&sample.temperature_c, &sample.humidity_pct);
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_state.environment = sample;
        s_state.environment_sampled = true;
        if (sample.soil_valid || sample.rain_valid || sample.dht_valid) {
            s_state.environment_last_success_us = esp_timer_get_time();
        }
        xSemaphoreGive(s_state_mutex);
        slide_alerts_adc((slide_adc_t){sample.soil_valid, sample.soil_adc},
                         (slide_adc_t){sample.rain_valid, sample.rain_adc});
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

static void lcd_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t retry_at = 0;
    while (true) {
        const TickType_t now = xTaskGetTickCount();
        if (!s_lcd_ready && (int32_t)(now - retry_at) >= 0) {
            if (init_lcd()) {
                ESP_LOGI(TAG, "LCD connection restored");
            }
            retry_at = now + pdMS_TO_TICKS(MPU_RETRY_MS);
        }

        if (s_lcd_ready) {
            const system_state_t snapshot = snapshot_state();
            slide_alert_snapshot_t warning;
            slide_alerts_snapshot(&warning);
            slide_network_lcd_t network;
            slide_network_lcd_snapshot(&network);
            const unsigned page_count = network.setup_active ? 7 : 5;
            const unsigned page = (unsigned)((esp_timer_get_time() / 1000 / LCD_PAGE_MS) % page_count);
            esp_err_t err;
            if (page == page_count - 1) {
                slide_gsm_health_t gsm;
                slide_gsm_health(&gsm);
                char second[17];
                snprintf(second, sizeof(second), "Q:%u CSQ:%d", gsm.queued, gsm.signal);
                err = lcd_write_line(0, gsm.status);
                if (err == ESP_OK) err = lcd_write_line(1, second);
            } else if ((warning.active_id || warning.calibrating) && page < 4) {
                char first[17], second[17];
                if (warning.calibrating) snprintf(first, sizeof(first), "MPU CALIBRATING");
                else snprintf(first, sizeof(first), "%.5s %.8s", warning.active_sensor, warning.active_level);
                if (warning.calibrating) {
                    int count = warning.calibration_samples > 999 ? 999 : (int)warning.calibration_samples;
                    snprintf(second, sizeof(second), "Cal %3d samples", count);
                } else if (strcmp(warning.active_sensor, "TILT") != 0) {
                    int wetness = (int)lroundf(warning.active_value);
                    snprintf(second, sizeof(second), "Wetness %3d%%", wetness);
                } else if (warning.tilt_valid) {
                    int tilt = (int)lroundf(warning.tilt_deg);
                    snprintf(second, sizeof(second), "Tilt: %3d deg", tilt);
                }
                else snprintf(second, sizeof(second), "MPU data invalid");
                err = lcd_write_line(0, first);
                if (err == ESP_OK) err = lcd_write_line(1, second);
            } else err = update_lcd(&snapshot, &network, page);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "LCD disconnected or write failed: %s", esp_err_to_name(err));
                lcd_release_resources();
                retry_at = now + pdMS_TO_TICKS(MPU_RETRY_MS);
            }
        }
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_state.lcd_online = s_lcd_ready;
        xSemaphoreGive(s_state_mutex);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(LCD_PERIOD_MS));
    }
}

static void log_sample(const system_state_t *state)
{
    const sensor_sample_t *sample = &state->environment;
    ESP_LOGI(TAG, "\n------ SENSOR READINGS ------");
    ESP_LOGI(TAG, "Uptime: %" PRId64 " seconds", esp_timer_get_time() / 1000000);

    if (!state->environment_sampled) {
        ESP_LOGI(TAG, "Soil ADC GPIO34: INITIALIZING");
    } else if (sample->soil_valid) {
        ESP_LOGI(TAG, "Soil ADC GPIO34: %d (raw)", sample->soil_adc);
    } else {
        ESP_LOGW(TAG, "Soil ADC GPIO34: ERROR / no valid reading");
    }
    if (!state->environment_sampled) {
        ESP_LOGI(TAG, "Rain ADC GPIO35: INITIALIZING");
    } else if (sample->rain_valid) {
        ESP_LOGI(TAG, "Rain ADC GPIO35: %d (raw)", sample->rain_adc);
    } else {
        ESP_LOGW(TAG, "Rain ADC GPIO35: ERROR / no valid reading");
    }
    if (!state->environment_sampled) {
        ESP_LOGI(TAG, "Temperature/Humidity: INITIALIZING");
    } else if (sample->dht_valid) {
        ESP_LOGI(TAG, "Temperature: %d C", sample->temperature_c);
        ESP_LOGI(TAG, "Humidity: %d %% RH", sample->humidity_pct);
    } else {
        ESP_LOGW(TAG, "Temperature: ERROR (DHT11)");
        ESP_LOGW(TAG, "Humidity: ERROR (DHT11)");
    }

    const char *mpu_status = state->mpu_status == MPU_ONLINE ? "ONLINE" :
                             state->mpu_status == MPU_OFFLINE ? "DISCONNECTED" :
                             state->mpu_status == MPU_UNSUPPORTED ? "UNSUPPORTED" : "INITIALIZING";
    ESP_LOGI(TAG, "MPU: %s, model=%s, WHO_AM_I=0x%02X, data valid=%d", mpu_status,
             state->mpu_identity == MPU6500_ID ? "MPU-6500" :
             state->mpu_identity == MPU6050_ID ? "MPU-6050" : "unknown",
             (unsigned)state->mpu_identity, state->mpu.valid ? 1 : 0);
    if (state->mpu.valid) {
        ESP_LOGI(TAG, "MPU accel raw XYZ: %d, %d, %d; g: %.3f, %.3f, %.3f",
                 state->mpu.accel_raw[0], state->mpu.accel_raw[1], state->mpu.accel_raw[2],
                 state->mpu.accel_g[0], state->mpu.accel_g[1], state->mpu.accel_g[2]);
        ESP_LOGI(TAG, "MPU gyro raw XYZ: %d, %d, %d; deg/s: %.2f, %.2f, %.2f",
                 state->mpu.gyro_raw[0], state->mpu.gyro_raw[1], state->mpu.gyro_raw[2],
                 state->mpu.gyro_dps[0], state->mpu.gyro_dps[1], state->mpu.gyro_dps[2]);
        if (state->mpu.angles_valid) {
            ESP_LOGI(TAG, "MPU approximate pitch=%.1f deg, roll=%.1f deg",
                     state->mpu.pitch_deg, state->mpu.roll_deg);
        } else {
            ESP_LOGW(TAG, "MPU acceleration vector invalid; pitch/roll unavailable");
        }
    }
    ESP_LOGI(TAG, "Validity: soil=%d rain=%d DHT11=%d MPU=%d",
             sample->soil_valid ? 1 : 0, sample->rain_valid ? 1 : 0,
             sample->dht_valid ? 1 : 0, state->mpu.valid ? 1 : 0);
    ESP_LOGI(TAG, "LCD: %s", state->lcd_online ? "OK" : "unavailable/error");
    ESP_LOGI(TAG, "-----------------------------");
}

void slide_gsm_sensor_summary(char *out, unsigned capacity)
{
    const system_state_t state = snapshot_state();
    const sensor_sample_t *s = &state.environment;
    char soil[8] = "?", rain[8] = "?", temp[8] = "?", humidity[8] = "?";
    if (state.environment_sampled && s->soil_valid) snprintf(soil, sizeof(soil), "%d", s->soil_adc);
    if (state.environment_sampled && s->rain_valid) snprintf(rain, sizeof(rain), "%d", s->rain_adc);
    if (state.environment_sampled && s->dht_valid) {
        snprintf(temp, sizeof(temp), "%d", s->temperature_c);
        snprintf(humidity, sizeof(humidity), "%d", s->humidity_pct);
    }
    snprintf(out, capacity, "S:%s R:%s T:%sC H:%s%%", soil, rain, temp, humidity);
}

static void diagnostics_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    while (true) {
        const system_state_t snapshot = snapshot_state();
        log_sample(&snapshot);
        slide_gsm_health_t gsm;
        slide_gsm_health(&gsm);
        ESP_LOGI(TAG, "GSM: %s CSQ=%d queue=%u dropped=%lu accepted=%lu failed=%lu uncertain=%lu",
                 gsm.status, gsm.signal, gsm.queued, (unsigned long)gsm.dropped,
                 (unsigned long)gsm.accepted, (unsigned long)gsm.failed, (unsigned long)gsm.uncertain);
        slide_alert_snapshot_t warning;
        slide_alerts_snapshot(&warning);
        ESP_LOGI(TAG, "Experimental TEST MODE=%s, baseline=%s, relative tilt=%s%.2f deg, active=%s",
                 warning.test_mode ? "ON" : "OFF", warning.baseline_valid ? "YES" : "NO",
                 warning.tilt_valid ? "" : "UNAVAILABLE/", warning.tilt_deg,
                 warning.active_id ? warning.active_level : "NORMAL");
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

static void alert_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        slide_alerts_evaluate();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(MPU_PERIOD_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "\n========== S.L.I.D.E. ==========");
    ESP_LOGI(TAG, "ESP32 experimental condition monitoring (ESP-IDF v6.1)");
    ESP_LOGI(TAG, "Experimental thresholds require calibration and TEST MODE");

    s_state_mutex = xSemaphoreCreateMutex();
    s_i2c_mutex = xSemaphoreCreateMutex();
    if (s_state_mutex == NULL || s_i2c_mutex == NULL) {
        ESP_LOGE(TAG, "Task mutex allocation failed; monitoring cannot start");
        return;
    }

    slide_network_start();
    const bool alerts_ready = slide_alerts_init();
    slide_gsm_start();
    if (!alerts_ready) ESP_LOGE(TAG, "Alert state allocation failed; telemetry uploader will remain disabled");
    init_adc();
    const bool dht_ready = init_dht11();
    const bool bus_ready = init_i2c_bus();
    const bool lcd_initialized = bus_ready && init_lcd();
    s_state.lcd_online = lcd_initialized;

    if (!dht_ready) {
        ESP_LOGE(TAG, "[INIT] DHT11: unavailable; continuing without temperature/humidity");
    }
    if (!lcd_initialized) {
        ESP_LOGW(TAG, "[INIT] LCD: unavailable; continuing with Serial Monitor");
    }
    ESP_LOGI(TAG, "microSD logging deferred; not initialized");
    if (xTaskCreate(mpu_task, "mpu_task", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "MPU task creation failed");
    }
    if (xTaskCreate(environment_task, "environment_task", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Environment task creation failed");
    }
    if (xTaskCreate(lcd_task, "lcd_task", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "LCD task creation failed");
    }
    if (xTaskCreate(diagnostics_task, "diagnostics_task", 6144, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Diagnostics task creation failed");
    }
    if (xTaskCreate(alert_task, "alert_task", 6144, NULL, 4, NULL) != pdPASS)
        ESP_LOGE(TAG, "Alert evaluation task creation failed");
    slide_gps_start();
    if (alerts_ready) slide_uploader_start();
}
