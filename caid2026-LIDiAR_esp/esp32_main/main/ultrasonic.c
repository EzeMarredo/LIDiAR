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

#define SAMPLE_DELAY_MS   20     // pausa entre disparos (evita ecos viejos)
#define MAX_SAMPLES       9
#define ECHO_IDLE_US      40000  // el HC-SR04 puede dejar ECHO en alto hasta ~38 ms

static const char *TAG = "ultrasonic";

static volatile float s_dist[US_COUNT] = { -1.0f, -1.0f, -1.0f };

static const gpio_num_t s_trig[US_COUNT] = { US_FRONT_TRIG, US_LEFT_TRIG, US_RIGHT_TRIG };
static const gpio_num_t s_echo[US_COUNT] = { US_FRONT_ECHO, US_LEFT_ECHO, US_RIGHT_ECHO };

static bool wait_for_level(gpio_num_t pin, int level, uint32_t timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(pin) != level) {
        if ((esp_timer_get_time() - start) > (int64_t)timeout_us) return false;
    }
    return true;
}

// ESP_OK con distancia | ESP_ERR_TIMEOUT si el sensor no respondio
static esp_err_t ultrasonic_read_cm(float *out_cm, gpio_num_t trig, gpio_num_t echo,
                                    uint32_t start_timeout_ms, uint32_t max_distance_cm)
{
    if (!out_cm) return ESP_ERR_INVALID_ARG;

    // si quedo un eco de la medicion anterior, esperar que baje
    if (!wait_for_level(echo, 0, ECHO_IDLE_US)) return ESP_ERR_TIMEOUT;

    gpio_set_level(trig, 0);
    esp_rom_delay_us(2);
    gpio_set_level(trig, 1);
    esp_rom_delay_us(10);
    gpio_set_level(trig, 0);

    if (!wait_for_level(echo, 1, start_timeout_ms * 1000UL))
        return ESP_ERR_TIMEOUT;                        // sensor sin respuesta

    int64_t  t_start = esp_timer_get_time();
    uint32_t max_us  = max_distance_cm * 58U;          // 58 us/cm ya es ida y vuelta

    if (!wait_for_level(echo, 0, max_us)) {
        *out_cm = (float)max_distance_cm;              // fuera de rango = libre
        return ESP_OK;
    }

    float cm = (float)(esp_timer_get_time() - t_start) / 58.0f;
    *out_cm = (cm > max_distance_cm) ? (float)max_distance_cm : cm;
    return ESP_OK;
}

esp_err_t ultrasonic_init(gpio_num_t trig, gpio_num_t echo)
{
    gpio_config_t io_trig = {
        .pin_bit_mask = 1ULL << trig,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_trig));
    gpio_set_level(trig, 0);

    gpio_config_t io_echo = {
        .pin_bit_mask = 1ULL << echo,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_echo));

    ESP_LOGI(TAG, "Inicializado (TRIG=%d, ECHO=%d)", trig, echo);
    return ESP_OK;
}

// Mediana de las lecturas validas. Devuelve -1 si el sensor no respondio nunca.
float ultrasonic_read_filtered_cm(size_t samples, gpio_num_t trig, gpio_num_t echo,
                                  uint32_t start_timeout_ms, uint32_t max_distance_cm)
{
    if (samples == 0) samples = 1;
    if (samples > MAX_SAMPLES) samples = MAX_SAMPLES;

    float  buf[MAX_SAMPLES];
    size_t n = 0;

    for (size_t i = 0; i < samples; i++) {
        float cm;
        if (ultrasonic_read_cm(&cm, trig, echo, start_timeout_ms, max_distance_cm) == ESP_OK)
            buf[n++] = cm;
        if (i + 1 < samples) vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }
    if (n == 0) return -1.0f;

    for (size_t i = 1; i < n; i++) {   // insertion sort
        float x = buf[i];
        size_t j = i;
        while (j > 0 && buf[j - 1] > x) { buf[j] = buf[j - 1]; j--; }
        buf[j] = x;
    }
    return buf[n / 2];
}

// ---------- Alto nivel ----------
static void us_task(void *arg)
{
    // el frontal se lee el doble de seguido porque lo usa safety
    static const us_id_t order[] = { US_FRONT, US_LEFT, US_FRONT, US_RIGHT };

    while (1) {
        for (size_t k = 0; k < sizeof(order) / sizeof(order[0]); k++) {
            us_id_t i = order[k];
            s_dist[i] = ultrasonic_read_filtered_cm(US_SAMPLES, s_trig[i], s_echo[i],
                                                    US_TIMEOUT_MS, US_MAX_CM);
            vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
        }
    }
}

void ultrasonics_start(void)
{
    for (int i = 0; i < US_COUNT; i++) ultrasonic_init(s_trig[i], s_echo[i]);
    xTaskCreate(us_task, "ultrasonic", 3072, NULL, 4, NULL);
}

float ultrasonic_get_cm(us_id_t id)
{
    if (id >= US_COUNT) return -1.0f;
    return s_dist[id];
}