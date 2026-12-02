#include <math.h>
#include <string.h>
#include "odom.h"
#include "config.h"
#include "encoder.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

// Odometria con encoders (ver odom.h).
//
// Ruedas sanas: cada vez que alguna rueda junta ENC_HEALTH_TICKS pulsos se comparan
// las cuentas de esa ventana entre las ruedas habilitadas. Una rueda vale si coincide
// (cociente <= ENC_HEALTH_MAX) con por lo menos otra. Una que falla (cable flojo,
// rebotes que cuentan de mas) queda afuera hasta la proxima ventana en que cuente bien.
// Con una sola rueda habilitada no hay con que compararla: vale si cuenta.

static const char *TAG = "odom";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static odom_t   s_odom;
static int32_t  s_prev[ENC_COUNT];
static bool     s_init = false;
static float    s_win[ENC_COUNT];               // ranuras de la ventana de evaluacion
static const float s_pps[ENC_COUNT] = ENC_PULSES_PER_SLOT;
static uint8_t  s_healthy = ENC_USE_MASK;       // resultado de la ultima ventana

static bool agree(float a, float b)
{
    if (a <= 0.0f || b <= 0.0f) return false;
    float r = a > b ? a / b : b / a;
    return r <= ENC_HEALTH_MAX;
}

static void check_health(void)
{
    float top = 0.0f;
    for (int i = 0; i < ENC_COUNT; i++)
        if ((ENC_USE_MASK & (1 << i)) && s_win[i] > top) top = s_win[i];
    if (top < ENC_HEALTH_TICKS) return;
    int n = 0;
    for (int i = 0; i < ENC_COUNT; i++)
        if (ENC_USE_MASK & (1 << i)) n++;
    uint8_t ok = 0;
    for (int i = 0; i < ENC_COUNT; i++) {
        if (!(ENC_USE_MASK & (1 << i))) continue;
        bool good = n == 1 && s_win[i] > 0.0f;
        for (int j = 0; j < ENC_COUNT && !good; j++)
            if (j != i && (ENC_USE_MASK & (1 << j)) && agree(s_win[i], s_win[j])) good = true;
        if (good) ok |= (uint8_t)(1 << i);
    }
    if (ok != s_healthy) {
        ESP_LOGW(TAG, "ruedas sanas: FL=%d FR=%d RL=%d RR=%d (ranuras %.0f %.0f %.0f %.0f)",
                 (ok >> 0) & 1, (ok >> 1) & 1, (ok >> 2) & 1, (ok >> 3) & 1,
                 s_win[0], s_win[1], s_win[2], s_win[3]);
    }
    s_healthy = ok;
    memset(s_win, 0, sizeof(s_win));
}

// promedio de las ruedas sanas de un lado; false si no queda ninguna
static bool side_delta(const float *d, int a, int b, float *out)
{
    int n = 0;
    float s = 0.0f;
    if (s_healthy & (1 << a)) { s += d[a]; n++; }
    if (s_healthy & (1 << b)) { s += d[b]; n++; }
    if (n == 0) return false;
    *out = s / (float)n;
    return true;
}

void odom_update(float yaw, bool yaw_ok, float gz, float dt)
{
    int32_t now[ENC_COUNT];
    float d[ENC_COUNT];                         // ranuras (pulsos / pulsos por ranura)
    encoder_get_signed(now);
    if (!s_init) {
        memcpy(s_prev, now, sizeof(now));
        s_init = true;
        return;
    }
    // Girando en el lugar las ruedas patinan distinto (las de adelante mas que las de
    // atras) y dejan de coincidir aunque esten bien: ahi no se evaluan. Antes las daba
    // a todas por malas en cada giro y se perdia el primer tramo de avance despues.
    bool turning = fabsf(gz) >= ENC_ONE_SIDE_MAX_GZ;
    for (int i = 0; i < ENC_COUNT; i++) {
        d[i] = (float)(now[i] - s_prev[i]) / s_pps[i];
        s_prev[i] = now[i];
        if (!turning) s_win[i] += fabsf(d[i]);
    }
    if (turning) memset(s_win, 0, sizeof(s_win));
    else check_health();

    float l = 0.0f, r = 0.0f;
    bool lok = side_delta(d, ENC_FL, ENC_RL, &l);
    bool rok = side_delta(d, ENC_FR, ENC_RR, &r);
    float ticks;
    if (lok && rok) {
        ticks = 0.5f * (l + r);
    } else if (lok || rok) {
        // un solo lado: vale avanzando derecho; girando en el lugar ese lado se mueve
        // y el robot no avanza
        ticks = fabsf(gz) < ENC_ONE_SIDE_MAX_GZ ? (lok ? l : r) : 0.0f;
    } else {
        ticks = 0.0f;
    }
    float ds = ticks * ENC_M_PER_TICK;
    float v_inst = dt > 0.0f ? ds / dt : 0.0f;

    portENTER_CRITICAL(&s_mux);
    s_odom.dist += ds;
    if (yaw_ok) {
        s_odom.x += ds * cosf(yaw);
        s_odom.y += ds * sinf(yaw);
    }
    // ~0.2 s: con 1 cm por pulso, la velocidad de un ciclo es muy ruidosa
    s_odom.v += (dt / 0.2f) * (v_inst - s_odom.v);
    s_odom.mask = (lok || rok) ? s_healthy : 0;
    portEXIT_CRITICAL(&s_mux);
}

void odom_get(odom_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_odom;
    portEXIT_CRITICAL(&s_mux);
}
