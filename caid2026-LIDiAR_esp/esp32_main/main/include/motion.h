#pragma once
#include <stddef.h>

// Control de movimiento en la ESP: unica tarea que maneja los motores.
//
// /cmd_vel   (geometry_msgs/Twist): lazo abierto, como siempre (teleop).
// /motion/cmd (std_msgs/Float32MultiArray), lo manda navigation_node:
//   [0] seq   numero de orden (cambia con cada orden nueva)
//   [1] modo
//     0 STOP
//     1 VEL     [2] v m/s  [3] w rad/s            lazo abierto (como /cmd_vel)
//               [4] < 0: sin freno frontal (manejo libre del operador)
//     2 FWD     [2] v m/s  [3] rumbo rad (marco de /imu, +-pi)
//               [4] front_stop m (<= 0: no frena con la pared de adelante)
//               [5] flags: 1 = centrarse con las paredes, 2 = corregir la deriva del
//                   giroscopo con las paredes
//     3 TURN    [3] rumbo objetivo rad (marco de /imu)  [4] sentido +1 izq, -1 der, 0 el corto
//     4 APPROACH [2] distancia objetivo del frontal m  [3] minima m  [4] maxima m
//               a pulsitos (avanza o retrocede, frena, espera lecturas nuevas) hasta
//               que el frontal quede en [minima, maxima]: estado DONE
//     9 PARAMS  [2..] ganancias (orden de MOTION_PARAM_*); no cambia la orden en curso
// /motion/state (std_msgs/Float32MultiArray), lo publica la ESP:
//   [0] seq de la orden en curso  [1] modo  [2] estado (MOTION_ST_*)
//   [3] error de rumbo rad  [4] desvio lateral m (NaN = sin paredes)
//   [5] giro medido rad/s  [6] giro mandado rad/s  [7] paquetes de parametros recibidos
//   odometria con encoders (odom.h):
//   [8] avance acumulado m (con signo)  [9] velocidad medida m/s
//   [10] x m  [11] y m (marco de /imu)  [12] ruedas en uso (bits FL FR RL RR; 0 = sin odometria)

enum {
    MOTION_STOP = 0,
    MOTION_VEL = 1,
    MOTION_FWD = 2,
    MOTION_TURN = 3,
    MOTION_APPROACH = 4,
    MOTION_PARAMS = 9,
};

enum {
    MOTION_ST_IDLE = 0,
    MOTION_ST_RUNNING = 1,
    MOTION_ST_DONE = 2,       // giro terminado
    MOTION_ST_STALLED = 3,    // pide girar y no gira (sigue intentando)
    MOTION_ST_FRONT = 4,      // frenado por la pared de adelante
    MOTION_ST_TIMEOUT = 5,    // sin ordenes: frenado
    MOTION_ST_NO_IMU = 6,     // FWD/TURN sin IMU: frenado
};

#define MOTION_FLAG_LATERAL 1
#define MOTION_FLAG_ALIGN   2

#define MOTION_STATE_LEN    13
#define MOTION_CMD_MAX      32

void   motion_init(void);
void   motion_set_twist(float v, float w);           // /cmd_vel
void   motion_command(const float *d, size_t n);     // /motion/cmd
void   motion_stop(void);                            // enlace caido
size_t motion_get_state(float *out, size_t cap);
