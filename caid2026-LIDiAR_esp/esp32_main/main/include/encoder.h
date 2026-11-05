#pragma once
#include <stdint.h>

typedef enum {
    ENC_FL = 0,   // delantero izquierdo
    ENC_FR,       // delantero derecho
    ENC_RL,       // trasero izquierdo
    ENC_RR,       // trasero derecho
    ENC_COUNT
} enc_id_t;

void  encoders_init(void);
float encoder_get_rpm(enc_id_t id);
void  encoder_get_all_ticks(int32_t out[ENC_COUNT]);   // pulsos acumulados desde el arranque