#pragma once
#include <stdbool.h>

typedef struct {
    float ax, ay, az;     // aceleracion [m/s^2]
    float gx, gy, gz;     // velocidad angular sin bias [rad/s]
    float yaw;            // rumbo integrado [rad], -pi..pi (positivo = giro a la izquierda)
} imu_data_t;

void imu_init(void);                  // crea la tarea: conecta, calibra y reintenta sola
bool imu_get(imu_data_t *out);        // false si la IMU no esta disponible
void imu_reset_yaw(void);
void imu_notify_cmd(float v, float w); // cada /cmd_vel: sin movimiento pedido = quieto (reestima el sesgo)
void imu_notify_motion(void);          // los motores se estan moviendo (no reestimar el sesgo)
void imu_adjust_yaw(float delta_rad);  // corrige el rumbo (deriva medida con las paredes)