#include <stdint.h>
#include "encoder.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

// Cuenta un flanco de subida por ranura. Los traseros pasan por un optoacoplador
// (salida invertida y flancos lentos): no importa para contar, pero puede rebotar,
// por eso se descartan los pulsos mas juntos que ENC_MIN_PULSE_US.

static const char *TAG = "encoder";

static const gpio_num_t s_pins[ENC_COUNT] = { ENC_FL_PIN, ENC_FR_PIN, ENC_RL_PIN, ENC_RR_PIN };

static volatile uint32_t s_count[ENC_COUNT];    // pulsos del periodo actual (para RPM)
static volatile int32_t  s_total[ENC_COUNT];    // pulsos acumulados (para navegacion)
static volatile int64_t  s_last_us[ENC_COUNT];  // ultimo pulso aceptado
static volatile float    s_rpm[ENC_COUNT];
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR enc_isr(void *arg)
{
    uintptr_t i = (uintptr_t)arg;
    int64_t t = esp_timer_get_time();
    if (t - s_last_us[i] < ENC_MIN_PULSE_US) return;   // rebote: se descarta
    s_last_us[i] = t;

    portENTER_CRITICAL_ISR(&s_mux);
    s_count[i]++;
    s_total[i]++;
    portEXIT_CRITICAL_ISR(&s_mux);
}

static void speed_timer_cb(void *arg)
{
    uint32_t c[ENC_COUNT];
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < ENC_COUNT; i++) {
        c[i] = s_count[i];
        s_count[i] = 0;
    }
    portEXIT_CRITICAL(&s_mux);

    const float k = 60000.0f / ((float)ENC_PPR * (float)ENC_PERIOD_MS);
    for (int i = 0; i < ENC_COUNT; i++) s_rpm[i] = (float)c[i] * k;
}

void encoders_init(void)
{
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    for (int i = 0; i < ENC_COUNT; i++) {
        gpio_num_t p = s_pins[i];
        gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << p,
            .mode         = GPIO_MODE_INPUT,
            // pull-up para la salida del optoacoplador (GPIO 34-39 no lo tienen)
            .pull_up_en   = (p < GPIO_NUM_34) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_POSEDGE,
        };
        ESP_ERROR_CHECK(gpio_config(&cfg));
        ESP_ERROR_CHECK(gpio_isr_handler_add(p, enc_isr, (void *)(uintptr_t)i));
    }

    esp_timer_handle_t timer;
    const esp_timer_create_args_t args = { .callback = speed_timer_cb, .name = "encoder_speed" };
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, ENC_PERIOD_MS * 1000ULL));

    ESP_LOGI(TAG, "4 encoders (FL=%d FR=%d RL=%d RR=%d, PPR=%d, filtro=%d us)",
             ENC_FL_PIN, ENC_FR_PIN, ENC_RL_PIN, ENC_RR_PIN, ENC_PPR, ENC_MIN_PULSE_US);
}

float encoder_get_rpm(enc_id_t id)
{
    return (id < ENC_COUNT) ? s_rpm[id] : 0.0f;
}

void encoder_get_all_ticks(int32_t out[ENC_COUNT])
{
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < ENC_COUNT; i++) out[i] = s_total[i];
    portEXIT_CRITICAL(&s_mux);
}