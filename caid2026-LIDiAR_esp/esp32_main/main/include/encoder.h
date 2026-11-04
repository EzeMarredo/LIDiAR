#pragma once

typedef enum {
    US_FRONT = 0,
    US_LEFT,
    US_RIGHT,
    US_COUNT
} us_id_t;

void  ultrasonics_start(void);
float ultrasonic_get_cm(us_id_t id);   // -1 = sensor sin respuesta