#pragma once
#include <stdint.h>

void  encoders_init(void);
float encoder_get_rpm_right(void);
float encoder_get_rpm_left(void);
void  encoder_get_ticks(int32_t *left, int32_t *right);   // pulsos acumulados desde el arranque