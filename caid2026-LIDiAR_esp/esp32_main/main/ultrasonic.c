#include <stdbool.h>
#include "ultrasonic.h"
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_err.h"
#include "esp_log.h"

// Un solo TRIG para los 3 sensores: cada disparo mide los 3 a la vez.
// Cada ECHO interrumpe en ambos flancos; el ancho del pulso es la distancia.

#define MAX_SAMPLES       9

static const char *TAG = "ultrasonic";

static const gpio_num_t s_echo[US_COUNT] = { US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO };

static volatile int64_t  s_rise_us[US_COUNT];
static volatile uint32_t s_width_us[US_COUNT];   // 0 = sin eco en este ciclo
static volatile float    s_dist[US_COUNT] = { -1.0f, -1.0f, -1.0f };

static void IRAM_ATTR echo_isr(void *arg)
{
    uintptr_t i = (uintptr_t)arg;
    int64_t t = esp_timer_get_time();
    if (gpio_get_level(s_echo[i])) {
        s_rise_us[i] = t;
    } else if (s_rise_us[i] > 0) {
        s_width_us[i] = (uint32_t)(t - s_rise_us[i]);
        s_rise_us[i] = 0;
    }
}

static float median(float *buf, size_t n)
{
    for (size_t i = 1; i < n; i++) {   // insertion sort
        float x = buf[i];
        size_t j = i;
        while (j > 0 && buf[j - 1] > x) { buf[j] = buf[j - 1]; j--; }
        buf[j] = x;
    }
    return buf[n / 2];
}

static void us_task(void *arg)
{
    size_t samples = US_SAMPLES < 1 ? 1 : (US_SAMPLES > MAX_SAMPLES ? MAX_SAMPLES : US_SAMPLES);
    float  hist[US_COUNT][MAX_SAMPLES];
    bool   valid[US_COUNT][MAX_SAMPLES] = { 0 };
    size_t k = 0;

    TickType_t last = xTaskGetTickCount();
    while (1) {
        for (int i = 0; i < US_COUNT; i++) { s_width_us[i] = 0; s_rise_us[i] = 0; }

        gpio_set_level(US_TRIG_PIN, 1);
        esp_rom_delay_us(10);
        gpio_set_level(US_TRIG_PIN, 0);

        vTaskDelayUntil(&last, pdMS_TO_TICKS(US_CYCLE_MS));

        for (int i = 0; i < US_COUNT; i++) {
            uint32_t w = s_width_us[i];
            bool echo_high = gpio_get_level(s_echo[i]);
            if (w > 0) {
                float cm = (float)w / 58.0f;               // 58 us/cm ida y vuelta
                hist[i][k] = (cm > US_MAX_CM) ? (float)US_MAX_CM : cm;
                valid[i][k] = true;
            } else if (echo_high || s_rise_us[i] > 0) {
                hist[i][k] = (float)US_MAX_CM;             // eco sin volver = libre
                valid[i][k] = true;
            } else {
                valid[i][k] = false;                       // sensor sin respuesta
            }

            float buf[MAX_SAMPLES];
            size_t n = 0;
            for (size_t j = 0; j < samples; j++)
                if (valid[i][j]) buf[n++] = hist[i][j];
            s_dist[i] = n ? median(buf, n) : -1.0f;
        }
        k = (k + 1) % samples;
    }
}

void ultrasonics_start(void)
{
    gpio_config_t io_trig = {
        .pin_bit_mask = 1ULL << US_TRIG_PIN,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_trig));
    gpio_set_level(US_TRIG_PIN, 0);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    for (uintptr_t i = 0; i < US_COUNT; i++) {
        gpio_config_t io_echo = {
            .pin_bit_mask = 1ULL << s_echo[i],
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,   // 32-39: sin pull-up interno
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_ANYEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&io_echo));
        ESP_ERROR_CHECK(gpio_isr_handler_add(s_echo[i], echo_isr, (void *)i));
    }

    xTaskCreate(us_task, "ultrasonic", 3072, NULL, 4, NULL);
    ESP_LOGI(TAG, "TRIG=%d ECHO F=%d L=%d R=%d, ciclo %d ms",
             US_TRIG_PIN, US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO, US_CYCLE_MS);
}

float ultrasonic_get_cm(us_id_t id)
{
    if (id >= US_COUNT) return -1.0f;
    return s_dist[id];
}
