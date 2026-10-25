#include <stdint.h>
#include "encoder.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "encoder";

static volatile uint32_t count_right = 0;    // pulsos del periodo actual (para RPM)
static volatile uint32_t count_left  = 0;
static volatile int32_t  total_right = 0;    // pulsos acumulados (para navegacion)
static volatile int32_t  total_left  = 0;
static volatile float    rpm_right   = 0.0f;
static volatile float    rpm_left    = 0.0f;
static portMUX_TYPE      s_mux       = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR isr_right(void *arg)
{
    portENTER_CRITICAL_ISR(&s_mux);
    count_right++;
    total_right++;
    portEXIT_CRITICAL_ISR(&s_mux);
}

static void IRAM_ATTR isr_left(void *arg)
{
    portENTER_CRITICAL_ISR(&s_mux);
    count_left++;
    total_left++;
    portEXIT_CRITICAL_ISR(&s_mux);
}

static void speed_timer_cb(void *arg)
{
    portENTER_CRITICAL(&s_mux);
    uint32_t cr = count_right; count_right = 0;
    uint32_t cl = count_left;  count_left  = 0;
    portEXIT_CRITICAL(&s_mux);

    const float k = 60000.0f / ((float)ENC_PPR * (float)ENC_PERIOD_MS);
    rpm_right = (float)cr * k;
    rpm_left  = (float)cl * k;
}

void encoders_init(void)
{
    gpio_config_t cfg = {
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_POSEDGE,
        .pin_bit_mask = (1ULL << PIN_ENC_RIGHT) | (1ULL << PIN_ENC_LEFT),
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_ENC_RIGHT, isr_right, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_ENC_LEFT,  isr_left,  NULL));

    esp_timer_handle_t timer;
    const esp_timer_create_args_t timer_args = {
        .callback = speed_timer_cb,
        .name     = "encoder_speed",
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, ENC_PERIOD_MS * 1000ULL));

    ESP_LOGI(TAG, "Inicializado (RIGHT=%d, LEFT=%d, PPR=%d, periodo=%dms)",
             PIN_ENC_RIGHT, PIN_ENC_LEFT, ENC_PPR, ENC_PERIOD_MS);
}

float encoder_get_rpm_right(void) { return rpm_right; }
float encoder_get_rpm_left(void)  { return rpm_left;  }

void encoder_get_ticks(int32_t *left, int32_t *right)
{
    portENTER_CRITICAL(&s_mux);
    *left  = total_left;
    *right = total_right;
    portEXIT_CRITICAL(&s_mux);
}