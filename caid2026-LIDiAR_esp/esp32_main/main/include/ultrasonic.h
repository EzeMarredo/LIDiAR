#pragma once
#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"

typedef enum {
    US_FRONT = 0,
    US_LEFT,
    US_RIGHT,
    US_COUNT
} us_id_t;

// Bajo nivel
esp_err_t ultrasonic_init(gpio_num_t trig, gpio_num_t echo);
float     ultrasonic_read_filtered_cm(size_t samples, gpio_num_t trig, gpio_num_t echo,
                                      uint32_t start_timeout_ms, uint32_t max_distance_cm);

// Alto nivel
void  ultrasonics_start(void);
float ultrasonic_get_cm(us_id_t id);   // -1 = sensor sin respuesta