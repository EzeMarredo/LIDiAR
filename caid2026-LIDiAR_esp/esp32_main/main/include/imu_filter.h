#pragma once
// Integracion del yaw a partir del giroscopo Z, con estimacion del sesgo.
// No depende de ESP-IDF: se puede probar en la PC (ver test/test_imu_filter.c).
//
// Por que hace falta estimar el sesgo: el giroscopo de un MPU6050 marca una
// velocidad angular distinta de cero aun quieto (sesgo, tipicamente 0.5-3 °/s y
// cambia con la temperatura). El yaw es la integral de la velocidad angular, asi
// que un sesgo b constante produce un error que crece linealmente: b*t. Con
// 1 °/s son 60° por minuto. Se corrige en dos momentos:
//   1) al arrancar: el robot esta quieto, se promedia ~1 s de lecturas;
//   2) cada vez que el robot esta quieto (sin comando de movimiento): lo que mide
//      el giroscopo es puro sesgo, y se lo sigue con un filtro pasa bajos lento.
// Ademas, quieto no se integra: el yaw no puede cambiar si las ruedas no giran.

#include <stdbool.h>

#ifndef IMU_CAL_SAMPLES
#define IMU_CAL_SAMPLES     200       // muestras de la calibracion inicial (1 s a 200 Hz)
#endif
#ifndef IMU_CAL_MAX_STD
#define IMU_CAL_MAX_STD     0.0087f   // rad/s (0.5 °/s): mas que esto = se estaba moviendo
#endif
#ifndef IMU_CAL_MAX_TRIES
#define IMU_CAL_MAX_TRIES   5         // despues de esto acepta igual (y avisa)
#endif
#ifndef IMU_BIAS_TAU_S
#define IMU_BIAS_TAU_S      0.5f      // constante de tiempo del seguimiento del sesgo quieto
#endif
#ifndef IMU_STILL_MAX_RATE
#define IMU_STILL_MAX_RATE  0.035f    // rad/s (2 °/s): quieto pero girando mas que esto = lo empujaron
#endif

typedef struct {
    float  bias;        // rad/s
    float  yaw;         // rad, continuo (no se envuelve a ±pi: sumar 90° nunca "salta")
    float  rate;        // rad/s sin sesgo (0 mientras esta quieto)
    bool   calibrated;
    bool   cal_forced;  // se acepto una calibracion con movimiento (avisar)
    int    cal_n;
    int    cal_tries;
    double cal_sum;
    double cal_sumsq;
} imu_filter_t;

void imu_filter_reset(imu_filter_t *f);

// gz: velocidad angular Z en rad/s, con el signo de montaje ya aplicado
//     (positivo = giro antihorario visto desde arriba = a la izquierda).
// dt: segundos desde la muestra anterior.
// still: true si el robot no recibio comando de movimiento hace un rato.
void imu_filter_step(imu_filter_t *f, float gz, float dt, bool still);
