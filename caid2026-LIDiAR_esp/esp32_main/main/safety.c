#include <stdint.h>
#include <stdbool.h>
#include "safety.h"
#include "config.h"
#include "motor_driver.h"
#include "ultrasonic.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define SAFETY_PERIOD_MS 50

static const char *TAG = "safety";

static volatile uint32_t s_last_cmd_ms = 0;
static volatile float    s_last_v      = 0.0f;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// -1 = sensor sin respuesta: no frena (si no, un cable flojo deja al robot clavado)
static bool front_blocked(void)
{
    float d = ultrasonic_get_cm(US_FRONT);
    return d >= 0.0f && d < FRONT_STOP_CM;
}

void safety_feed_watchdog(void)
{
    s_last_cmd_ms = now_ms();
}

float safety_filter_linear(float v)
{
    if (v > 0.0f && front_blocked()) v = 0.0f;
    s_last_v = v;
    return v;
}

static void safety_task(void *arg)
{
    bool timed_out = false;
    bool us_ok_prev = true;

    while (1) {
        // 1) watchdog: si la PC deja de mandar comandos, frenar
        if (now_ms() - s_last_cmd_ms > CMD_TIMEOUT_MS) {
            motors_stop();
            s_last_v = 0.0f;
            if (!timed_out) {
                ESP_LOGW(TAG, "Sin cmd_vel: motores frenados");
                timed_out = true;
            }
        } else {
            timed_out = false;
        }

        // 2) obstaculo adelante mientras avanza: frenar sin esperar el proximo cmd
        if (s_last_v > 0.0f && front_blocked()) {
            motors_stop();
            s_last_v = 0.0f;
            ESP_LOGW(TAG, "Obstaculo frontal: freno");
        }

        // solo al cambiar de estado: si no, con el frontal desconectado se imprime
        // 20 veces por segundo y tapa el resto del monitor
        bool us_ok = ultrasonic_get_cm(US_FRONT) >= 0.0f;
        if (us_ok != us_ok_prev) {
            if (us_ok) {
                ESP_LOGI(TAG, "Ultrasonico frontal OK");
            } else {
                ESP_LOGW(TAG, "Ultrasonico frontal sin respuesta");
            }
            us_ok_prev = us_ok;
        }

        vTaskDelay(pdMS_TO_TICKS(SAFETY_PERIOD_MS));
    }
}

void safety_init(void)
{
    s_last_cmd_ms = now_ms();
    // 4096: con 2048 el ESP_LOG (vprintf) desbordaba la pila -> panic y reinicio
    // ("A stack overflow in task safety has been detected")
    xTaskCreate(safety_task, "safety", 4096, NULL, 10, NULL);
    ESP_LOGI(TAG, "init");
}