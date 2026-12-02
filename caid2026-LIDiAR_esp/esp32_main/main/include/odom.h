#pragma once
#include <stdbool.h>
#include <stdint.h>

// Odometria con los encoders, en la ESP (la llama motion_task a 100 Hz).
//
// Avance: promedio de los lados izquierdo y derecho, cada lado con sus ruedas sanas
// (las que estan en ENC_USE_MASK y cuentan parecido a las demas). El rumbo lo da el
// giroscopo (en skid-steer las ruedas patinan al girar: los encoders no sirven para
// el rumbo). Con el rumbo y el avance se integra la pose x, y (marco de /imu).

typedef struct {
    float   dist;       // avance acumulado con signo [m] (atras resta)
    float   v;          // velocidad medida [m/s], filtrada
    float   x, y;       // pose integrada [m], marco del rumbo de /imu
    uint8_t mask;       // ruedas en uso: bit0 FL, bit1 FR, bit2 RL, bit3 RR (0 = sin odometria)
} odom_t;

void odom_update(float yaw, bool yaw_ok, float gz, float dt);
void odom_get(odom_t *out);
