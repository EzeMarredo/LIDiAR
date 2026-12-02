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
// sentido de la rueda (+1 adelante, -1 atras, en el marco del robot); 0 no cambia nada
void  encoder_set_sign(enc_id_t id, int sign);
void  encoder_get_signed(int32_t out[ENC_COUNT]);      // pulsos con signo desde el arranque