// Prueba del filtro del IMU en la PC (sin ESP32). Desde esp32_main/:
//   gcc -std=c11 -O2 -Wall -Wextra -I main/include main/imu_filter.c test/test_imu_filter.c -lm -o /tmp/t && /tmp/t
//
// Simula un giroscopo con sesgo que deriva lentamente y ruido, y una secuencia
// tipica del laberinto: quieto (calibracion), giro de 90°, quieto, avance con
// pequenas correcciones, giro de -90°, giro de 180°. Verifica el yaw final.
// "Quieto" se decide igual que en el firmware: 0.3 s sin comando de movimiento.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "imu_filter.h"

#define DT      0.005f                      // 200 Hz
#define D2R     0.017453293f

static float randn(void)                    // Box-Muller
{
    float u1 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f);
    float u2 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f);
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

#define STILL_AFTER  0.3f                  // igual que STILL_AFTER_US en imu.c

typedef struct {
    float true_yaw, t, t_motion;            // t_motion: ultimo comando de movimiento
    float bias, bias_drift;                 // rad/s y rad/s por segundo
    float noise;                            // rad/s (desvio por muestra)
    imu_filter_t f;
} sim_t;

// commanded: la PC esta mandando un comando de movimiento distinto de cero
static void run(sim_t *s, float seconds, float true_rate, bool commanded)
{
    int n = (int)(seconds / DT + 0.5f);
    for (int i = 0; i < n; i++) {
        s->t += DT;
        if (commanded) s->t_motion = s->t;
        s->bias += s->bias_drift * DT;
        s->true_yaw += true_rate * DT;
        float gz = true_rate + s->bias + s->noise * randn();
        imu_filter_step(&s->f, gz, DT, s->t - s->t_motion > STILL_AFTER);
    }
}

// giro con perfil trapezoidal (acelera, crucero, frena) de 'deg' grados
static void turn(sim_t *s, float deg)
{
    float w = 2.0f * (deg > 0 ? 1.0f : -1.0f);            // 2 rad/s de crucero
    float total = fabsf(deg) * D2R;
    float ramp = 0.15f;                                   // s de aceleracion y de frenado
    float cruise = total / fabsf(w) - ramp;
    for (int k = 1; k <= 30; k++) run(s, ramp / 30, w * k / 30.0f, true);
    run(s, cruise, w, true);
    for (int k = 29; k >= 1; k--) run(s, ramp / 30, w * k / 30.0f, true);
    // el robot sigue girando por inercia ~0.1 s despues del ultimo comando
    run(s, 0.1f, 0.2f * w, false);
}

int main(void)
{
    srand(1);
    // sesgo de 1.5 °/s que cambia 0.005 °/s por segundo (calentamiento del chip):
    // en los 90 s de la prueba se corre ~0.45 °/s, mas de lo tipico despues de entrar en regimen
    sim_t s = { .bias = 1.5f * D2R, .bias_drift = 0.005f * D2R, .noise = 0.05f * D2R,
                .t_motion = -10.0f };
    imu_filter_reset(&s.f);

    run(&s, 1.5f, 0.0f, false);                         // arranque quieto: calibra
    if (!s.f.calibrated) { printf("FALLO: no calibro\n"); return 1; }
    printf("sesgo estimado %.3f °/s (real %.3f)\n", s.f.bias / D2R, s.bias / D2R);

    float err_max = 0.0f;
    for (int lap = 0; lap < 10; lap++) {
        turn(&s, 90.0f);
        run(&s, 0.6f, 0.0f, false);                     // SETTLE
        run(&s, 2.0f, 0.05f * sinf(s.t), true);         // avanza corrigiendo
        turn(&s, -90.0f);
        run(&s, 0.6f, 0.0f, false);
        turn(&s, 180.0f);
        run(&s, 0.6f, 0.0f, false);
        float err = fabsf(s.f.yaw - s.true_yaw) / D2R;
        if (err > err_max) err_max = err;
    }
    printf("tiempo %.0f s, yaw real %.1f°, estimado %.1f°, error max %.2f°\n",
           s.t, s.true_yaw / D2R, s.f.yaw / D2R, err_max);
    printf("sesgo final estimado %.3f °/s (real %.3f)\n", s.f.bias / D2R, s.bias / D2R);

    // referencia: integrar sin corregir el sesgo despues de la calibracion
    float drift_sin_zupt = s.t * (s.bias - 1.5f * D2R) / D2R;
    printf("sin seguir el sesgo, la deriva por el cambio de sesgo seria ~%.1f°\n", drift_sin_zupt);

    if (err_max > 2.0f) { printf("FALLO: error de yaw > 2°\n"); return 1; }
    printf("OK\n");
    return 0;
}
