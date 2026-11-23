#include "imu_filter.h"

#include <math.h>
#include <string.h>

void imu_filter_reset(imu_filter_t *f)
{
    memset(f, 0, sizeof(*f));
}

static void calibrate(imu_filter_t *f, float gz)
{
    f->cal_sum   += gz;
    f->cal_sumsq += (double)gz * gz;
    f->cal_n++;
    if (f->cal_n < IMU_CAL_SAMPLES) return;

    double mean = f->cal_sum / f->cal_n;
    double var  = f->cal_sumsq / f->cal_n - mean * mean;
    double std  = var > 0.0 ? sqrt(var) : 0.0;
    f->cal_tries++;
    if (std <= IMU_CAL_MAX_STD || f->cal_tries >= IMU_CAL_MAX_TRIES) {
        f->bias       = (float)mean;
        f->calibrated = true;
        f->cal_forced = std > IMU_CAL_MAX_STD;
    }
    // si se movio, se descarta esta ventana y se vuelve a intentar
    f->cal_n = 0;
    f->cal_sum = f->cal_sumsq = 0.0;
}

void imu_filter_step(imu_filter_t *f, float gz, float dt, bool still)
{
    if (dt <= 0.0f) return;
    if (dt > 0.05f) dt = 0.05f;             // hueco largo (error de I2C): no inventar giro

    if (!f->calibrated) {
        calibrate(f, gz);
        f->rate = 0.0f;
        return;
    }

    float r = gz - f->bias;
    if (still && fabsf(r) < IMU_STILL_MAX_RATE) {
        // quieto: lo que se mide es sesgo. Pasa bajos de primer orden (tau = IMU_BIAS_TAU_S)
        f->bias += r * (dt / IMU_BIAS_TAU_S);
        f->rate  = 0.0f;
        return;
    }
    f->rate = r;
    f->yaw += r * dt;
}
