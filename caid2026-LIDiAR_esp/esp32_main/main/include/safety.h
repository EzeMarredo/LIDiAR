#pragma once
#include <stdbool.h>

void safety_init(void);
bool safety_front_blocked(float stop_cm);   // frontal mas cerca que stop_cm (sin lectura: false)
