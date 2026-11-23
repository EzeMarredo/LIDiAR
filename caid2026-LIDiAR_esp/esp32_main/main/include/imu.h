#pragma once
#include <stdbool.h>

// MPU6050 por I2C: solo se usa el giroscopo Z para el yaw (rumbo del robot).
// El acelerometro no sirve para el yaw (la gravedad no cambia al girar en el plano)
// y el MPU6050 no tiene magnetometro.

typedef enum {
    IMU_ABSENT      = 0,   // no responde por I2C (la tarea reintenta cada 1 s)
    IMU_CALIBRATING = 1,   // midiendo el sesgo inicial: dejar el robot QUIETO
    IMU_OK          = 2,
} imu_status_t;

// Inicia el bus I2C y la tarea de muestreo (200 Hz). Devuelve false si el MPU6050
// no respondio en el arranque; la tarea sigue reintentando sola.
bool imu_init(void);

// yaw en rad (continuo, positivo = giro a la izquierda), velocidad angular en rad/s.
void imu_get(float *yaw_rad, float *rate_rad_s, imu_status_t *status);

// Lo llama el callback de /cmd_vel: el sesgo solo se reestima con el robot quieto.
void imu_notify_cmd(float v, float w);
