#pragma once
#include <stdbool.h>
#include <stdint.h>

#define MAX_DUTY  1023U

typedef enum {
    MOTOR_FWD,
    MOTOR_BWD
} motor_dir_t;

typedef enum {
    M_FL = 0,   // delantero izquierdo
    M_FR,       // delantero derecho
    M_RL,       // trasero izquierdo
    M_RR,       // trasero derecho
    M_COUNT
} motor_id_t;

void motors_init(void);
void motor_set(motor_id_t id, uint32_t duty, motor_dir_t dir);
void motors_set_twist(float v, float w);
// velocidad de cada lado [m/s]; turning: potencia minima de giro en el lugar
void motors_set_sides(float vl, float vr, bool turning);
void motors_stop(void);
// los cuatro motores a 'duty' (0..MAX_DUTY), dir +1 adelante / -1 atras / 0 frenar, sin empujon
void motors_set_duty_all(uint32_t duty, int dir);