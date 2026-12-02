#include <stdbool.h>
#include "safety.h"
#include "config.h"
#include "ultrasonic.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Freno de seguridad frontal y aviso de sensor desconectado.
// El watchdog de ordenes y el freno en si los aplica motion.c, que es la unica
// tarea que maneja los motores (antes el callback de /cmd_vel, esta tarea y la de
// micro-ROS los tocaban cada una por su lado).

#define SAFETY_PERIOD_MS 50

static const char *TAG = "safety";

// -1 = sensor sin respuesta: no frena (si no, un cable flojo deja al robot clavado)
bool safety_front_blocked(float stop_cm)
{
    float d = ultrasonic_get_cm(US_FRONT);
    return d >= 0.0f && d < stop_cm;
}

static void safety_task(void *arg)
{
    bool us_ok_prev = true;
    while (1) {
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
    // 4096: con 2048 el ESP_LOG (vprintf) desbordaba la pila -> panic y reinicio
    xTaskCreate(safety_task, "safety", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "init");
}
