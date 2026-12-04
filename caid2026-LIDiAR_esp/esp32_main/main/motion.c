#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "motion.h"
#include "config.h"
#include "imu.h"
#include "motor_driver.h"
#include "odom.h"
#include "safety.h"
#include "ultrasonic.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Control de movimiento a 100 Hz con los sensores de la placa: el giroscopo (sin el
// retardo ni los huecos del WiFi) y los ultrasonicos filtrados.
//
//   FWD  avanzar con el rumbo fijo y centrado entre las paredes
//          rumbo pedido = rumbo + clamp(k_lateral * desvio)          (lazo lateral)
//          giro pedido  = k_heading * (rumbo pedido - rumbo medido)   (lazo de rumbo)
//          giro mandado = PI(giro pedido - giro medido)               (lazo de giro)
//        El lazo de giro mide con el giroscopo lo que el robot gira de verdad y
//        corrige con el integrador lo que los motores no hacen (un lado que empuja
//        mas, la potencia minima del firmware, la bateria). Antes, por WiFi y en
//        lazo abierto, el robot podia pedir girar al maximo y no girar.
//        Con la pared de adelante a la vista frena solo (front_stop).
//   TURN girar en el lugar hasta un rumbo, con el mismo lazo de giro: frena antes
//        de llegar (lo que sigue girando por inercia) y no se traba por falta de
//        potencia (el integrador sube hasta que gira).
//   VEL  lazo abierto (teleop y /cmd_vel), con el freno de seguridad frontal.
//   APPROACH acercamiento fino con el frontal (agarre del cubo): con la potencia minima
//        de los motores el robot va a ~0.17 m/s y no frena con 5 mm de precision.
//        Pulsos cortos (adelante o atras), frena, espera lecturas nuevas del frontal y
//        repite. Si un pulso no lo movio sube la potencia y el largo; si se paso de la
//        ventana, achica el pulso.

static const char *TAG = "motion";

enum {
    P_K_HEADING, P_K_LATERAL, P_MAX_CORR_DEG, P_DEAD_ZONE, P_CENTER_WALL, P_SIDE_TARGET,
    P_ALIGN_RATE, P_ALIGN_MAX_E, P_W_MAX, P_RATE_KP, P_RATE_KI, P_RATE_I_MAX, P_FWD_FF,
    P_TURN_FF, P_FWD_DIFF_MAX, P_TURN_KP, P_TURN_W_MAX, P_TURN_W_MIN, P_TURN_TOL_DEG,
    P_TURN_STOP_LEAD, P_FRONT_K, P_FRONT_V_MIN, P_COUNT
};

static float s_p[P_COUNT] = {
    [P_K_HEADING] = MOT_K_HEADING,     [P_K_LATERAL] = MOT_K_LATERAL,
    [P_MAX_CORR_DEG] = MOT_MAX_CORR_DEG, [P_DEAD_ZONE] = MOT_DEAD_ZONE,
    [P_CENTER_WALL] = MOT_CENTER_WALL, [P_SIDE_TARGET] = MOT_SIDE_TARGET,
    [P_ALIGN_RATE] = MOT_ALIGN_RATE,   [P_ALIGN_MAX_E] = MOT_ALIGN_MAX_E,
    [P_W_MAX] = MOT_W_MAX,             [P_RATE_KP] = MOT_RATE_KP,
    [P_RATE_KI] = MOT_RATE_KI,         [P_RATE_I_MAX] = MOT_RATE_I_MAX,
    [P_FWD_FF] = MOT_FWD_FF,           [P_TURN_FF] = MOT_TURN_FF,
    [P_FWD_DIFF_MAX] = MOT_FWD_DIFF_MAX, [P_TURN_KP] = MOT_TURN_KP,
    [P_TURN_W_MAX] = MOT_TURN_W_MAX,   [P_TURN_W_MIN] = MOT_TURN_W_MIN,
    [P_TURN_TOL_DEG] = MOT_TURN_TOL_DEG, [P_TURN_STOP_LEAD] = MOT_TURN_STOP_LEAD,
    [P_FRONT_K] = MOT_FRONT_K,         [P_FRONT_V_MIN] = MOT_FRONT_V_MIN,
};

typedef struct {
    float    seq;
    int      mode;
    float    v, w, yaw_ref, front_stop, dir;
    int      flags;
    bool     from_cmd_vel;   // /cmd_vel: watchdog corto (CMD_TIMEOUT_MS)
    uint32_t t_ms;           // llegada
} cmd_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static cmd_t        s_cmd = { .mode = MOTION_STOP };
static uint32_t     s_cmd_count = 0;       // cambia con cada orden recibida
static float        s_state[MOTION_STATE_LEN];
static uint32_t     s_params_rx = 0;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float wrap_pi(float a)
{
    while (a > (float)M_PI)  a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

// ------------------------------------------------------------- entradas
void motion_set_twist(float v, float w)
{
    if (!isfinite(v) || !isfinite(w)) return;
    portENTER_CRITICAL(&s_mux);
    s_cmd.mode = MOTION_VEL;
    s_cmd.seq = -1.0f;
    s_cmd.v = v;
    s_cmd.w = w;
    s_cmd.from_cmd_vel = true;
    s_cmd.t_ms = now_ms();
    s_cmd_count++;
    portEXIT_CRITICAL(&s_mux);
}

void motion_command(const float *d, size_t n)
{
    if (n < 2) return;
    int mode = (int)lroundf(d[1]);
    if (mode == MOTION_PARAMS) {
        size_t k = n - 2 < P_COUNT ? n - 2 : P_COUNT;
        portENTER_CRITICAL(&s_mux);
        for (size_t i = 0; i < k; i++)
            if (isfinite(d[2 + i])) s_p[i] = d[2 + i];
        s_params_rx++;
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (mode != MOTION_STOP && mode != MOTION_VEL && mode != MOTION_FWD
            && mode != MOTION_TURN && mode != MOTION_APPROACH) {
        return;
    }
    float x[6] = { 0 };
    for (size_t i = 0; i < 6 && i < n; i++) x[i] = isfinite(d[i]) ? d[i] : 0.0f;
    portENTER_CRITICAL(&s_mux);
    s_cmd.seq = x[0];
    s_cmd.mode = mode;
    s_cmd.v = x[2];
    s_cmd.w = mode == MOTION_VEL ? x[3] : 0.0f;
    s_cmd.yaw_ref = x[3];
    s_cmd.front_stop = x[4];
    s_cmd.dir = x[4];
    s_cmd.flags = (int)lroundf(x[5]);
    s_cmd.from_cmd_vel = false;
    s_cmd.t_ms = now_ms();
    s_cmd_count++;
    portEXIT_CRITICAL(&s_mux);
}

void motion_stop(void)
{
    portENTER_CRITICAL(&s_mux);
    s_cmd.mode = MOTION_STOP;
    s_cmd.t_ms = now_ms();
    s_cmd_count++;
    portEXIT_CRITICAL(&s_mux);
}

size_t motion_get_state(float *out, size_t cap)
{
    size_t n = cap < MOTION_STATE_LEN ? cap : MOTION_STATE_LEN;
    portENTER_CRITICAL(&s_mux);
    memcpy(out, s_state, n * sizeof(float));
    portEXIT_CRITICAL(&s_mux);
    return n;
}

// ------------------------------------------------------------- sensores
// lecturas en m (< 0 = sin lectura); false si los ultrasonicos no son recientes
static bool us_read(float *f, float *l, float *r)
{
    if (ultrasonic_age_ms() > 300) return false;
    float c[3] = { ultrasonic_get_cm(US_FRONT), ultrasonic_get_cm(US_LEFT),
                   ultrasonic_get_cm(US_RIGHT) };
    *f = c[0] < 0.0f ? -1.0f : c[0] / 100.0f;
    *l = c[1] < 0.0f ? -1.0f : c[1] / 100.0f;
    *r = c[2] < 0.0f ? -1.0f : c[2] / 100.0f;
    return true;
}

// desvio lateral [m] (> 0: mas cerca de la derecha); false sin paredes a la vista
static bool lateral_error(const float *p, float l, float r, float *e, bool *both)
{
    bool lw = l >= 0.0f && l < p[P_CENTER_WALL];
    bool rw = r >= 0.0f && r < p[P_CENTER_WALL];
    *both = lw && rw;
    if (lw && rw)  *e = (l - r) / 2.0f;
    else if (lw)   *e = l - p[P_SIDE_TARGET];
    else if (rw)   *e = p[P_SIDE_TARGET] - r;
    else           return false;
    return true;
}

// ------------------------------------------------------------- lazo de giro
typedef struct {
    float integ;
} rate_pi_t;

// Giro a mandar para que el robot gire a w_des, midiendo gz. lim: maximo mandable.
static float rate_pi(rate_pi_t *pi, const float *p, float ff, float w_des, float gz,
                     float lim, float dt)
{
    float e = w_des - gz;
    float integ = clampf(pi->integ + p[P_RATE_KI] * e * dt, -p[P_RATE_I_MAX], p[P_RATE_I_MAX]);
    float out = ff * w_des + p[P_RATE_KP] * e + integ;
    // anti-windup: saturado, el integrador no sigue creciendo hacia ese lado
    if (!(fabsf(out) > lim && e * out > 0.0f)) pi->integ = integ;
    return clampf(out, -lim, lim);
}

// ------------------------------------------------------------- tarea
static void motion_task(void *arg)
{
    const float dt = MOTION_PERIOD_MS / 1000.0f;
    const float w_turn_lim = 2.0f * MAX_WHEEL_SPEED_MS / WHEEL_BASE_M;   // 100 % de los motores
    TickType_t wake = xTaskGetTickCount();

    uint32_t last_count = 0;
    int      active_mode = MOTION_STOP;
    float    active_seq = -2.0f;
    int      status = MOTION_ST_IDLE;
    rate_pi_t pi = { 0 };
    float    fwd_sign = 0.0f;              // signo de v del ultimo FWD (integrador)
    float    boost = 0.0f;                 // velocidad extra si las ruedas no giran (FWD)
    bool     front_hold = false;
    float    yaw_c = 0.0f, yaw_prev = 0.0f;  // rumbo continuo (sin envolver)
    bool     yaw_init = false;
    float    turn_target = 0.0f, turn_sign = 1.0f;
    uint32_t turn_moved_ms = 0;
    bool     timed_out = false;
    // APPROACH (pulsos)
    bool     creep_pulse = false;
    uint32_t creep_end = 0, creep_mark = 0, creep_duty = MOTOR_MIN_DUTY;
    float    creep_ms = MOT_CREEP_PULSE_MS, creep_last = -1.0f;
    int      creep_stuck = 0;

    while (1) {
        cmd_t c;
        uint32_t count;
        float p[P_COUNT];
        portENTER_CRITICAL(&s_mux);
        c = s_cmd;
        count = s_cmd_count;
        memcpy(p, s_p, sizeof(p));
        portEXIT_CRITICAL(&s_mux);
        uint32_t now = now_ms();

        imu_data_t d;
        bool imu_ok = imu_get(&d);
        if (imu_ok) {
            if (!yaw_init) {
                yaw_c = yaw_prev = d.yaw;
                yaw_init = true;
            }
            yaw_c += wrap_pi(d.yaw - yaw_prev);
            yaw_prev = d.yaw;
        }
        float gz = imu_ok ? d.gz : 0.0f;
        odom_update(imu_ok ? d.yaw : 0.0f, imu_ok, gz, dt);
        odom_t od;
        odom_get(&od);

        // watchdog: sin ordenes, frena
        int mode = c.mode;
        uint32_t limit = c.from_cmd_vel ? CMD_TIMEOUT_MS : MOTION_CMD_TIMEOUT_MS;
        if (mode != MOTION_STOP && now - c.t_ms > limit) {
            mode = MOTION_STOP;
            if (!timed_out) {
                ESP_LOGW(TAG, "Sin ordenes hace %lu ms: motores frenados",
                         (unsigned long)(now - c.t_ms));
                timed_out = true;
            }
        } else if (count != last_count) {
            timed_out = false;
        }

        // orden nueva (otro modo u otro seq)
        bool fresh = mode != active_mode || c.seq != active_seq;
        if (fresh) {
            if (mode == MOTION_TURN || active_mode == MOTION_TURN) pi.integ = 0.0f;
            if (mode == MOTION_TURN && imu_ok) {
                float delta = wrap_pi(c.yaw_ref - d.yaw);
                if (c.dir > 0.5f && delta < -0.5f * (float)M_PI) delta += 2.0f * (float)M_PI;
                if (c.dir < -0.5f && delta > 0.5f * (float)M_PI) delta -= 2.0f * (float)M_PI;
                turn_target = yaw_c + delta;
                turn_sign = delta >= 0.0f ? 1.0f : -1.0f;
                turn_moved_ms = now;
            }
            if (mode == MOTION_APPROACH) {
                creep_pulse = false;
                creep_mark = ultrasonic_cycles();
                creep_duty = MOTOR_MIN_DUTY;
                creep_ms = MOT_CREEP_PULSE_MS;
                creep_last = -1.0f;
                creep_stuck = 0;
            }
            front_hold = false;
            boost = 0.0f;
            active_mode = mode;
            active_seq = c.seq;
            status = MOTION_ST_RUNNING;
        }
        last_count = count;

        float yaw_err = 0.0f, lat = NAN, w_out = 0.0f;
        bool moving = false;
        float uf, ul, ur;
        bool us_ok = us_read(&uf, &ul, &ur);

        switch (mode) {
        case MOTION_STOP:
            status = timed_out ? MOTION_ST_TIMEOUT : MOTION_ST_IDLE;
            motors_stop();
            pi.integ = 0.0f;
            break;

        case MOTION_VEL: {
            float v = c.v;
            // [4] < 0 en /motion/cmd VEL = manejo libre del operador (frente al cubo,
            // el frontal marca menos que FRONT_STOP_CM): sin freno frontal
            bool free_drive = !c.from_cmd_vel && c.front_stop < 0.0f;
            if (v > 0.0f && !free_drive && safety_front_blocked(FRONT_STOP_CM)) v = 0.0f;
            motors_set_twist(v, c.w);
            moving = fabsf(v) > 1e-3f || fabsf(c.w) > 1e-3f;
            w_out = c.w;
            status = MOTION_ST_RUNNING;
            break;
        }

        case MOTION_FWD: {
            if (!imu_ok) {
                status = MOTION_ST_NO_IMU;
                motors_stop();
                break;
            }
            float v = c.v;
            if (v > 0.0f && c.front_stop > 0.0f && us_ok && uf >= 0.0f) {
                if (uf <= c.front_stop) front_hold = true;
                else if (uf > c.front_stop + 0.02f) front_hold = false;
                if (!front_hold) {
                    v = fminf(v, fmaxf(p[P_FRONT_V_MIN], p[P_FRONT_K] * (uf - c.front_stop)));
                }
            }
            if (front_hold || (v > 0.0f && safety_front_blocked(FRONT_STOP_CM))) v = 0.0f;
            status = front_hold ? MOTION_ST_FRONT : MOTION_ST_RUNNING;

            float corr = 0.0f;
            bool both;
            float e;
            if ((c.flags & MOTION_FLAG_LATERAL) && v > 0.0f && us_ok
                    && lateral_error(p, ul, ur, &e, &both)) {
                lat = e;
                if (fabsf(e) < p[P_DEAD_ZONE]) e = 0.0f;
                float mc = p[P_MAX_CORR_DEG] * (float)M_PI / 180.0f;
                // pegado a una pared: se permite corregir mas (ver MOT_NEAR_WALL)
                float near = fminf(ul >= 0.0f ? ul : 9.0f, ur >= 0.0f ? ur : 9.0f);
                if (near < MOT_NEAR_WALL) {
                    float k = clampf((MOT_NEAR_WALL - near)
                                     / (MOT_NEAR_WALL - MOT_NEAR_WALL_MIN), 0.0f, 1.0f);
                    float mc_near = MOT_NEAR_CORR_DEG * (float)M_PI / 180.0f;
                    if (mc_near > mc) mc += k * (mc_near - mc);
                }
                corr = clampf(p[P_K_LATERAL] * e, -mc, mc);
                if ((c.flags & MOTION_FLAG_ALIGN) && fabsf(e) < p[P_ALIGN_MAX_E]) {
                    // deriva del giroscopo: con el robot centrado y paralelo, lo que
                    // queda de correccion es que el rumbo medido se corrio
                    float rate = both ? p[P_ALIGN_RATE] : 0.5f * p[P_ALIGN_RATE];
                    imu_adjust_yaw(-rate * corr * dt);
                }
            }
            yaw_err = wrap_pi(c.yaw_ref + corr - d.yaw);
            if (fabsf(v) < 1e-3f) {
                motors_stop();
                boost = 0.0f;
                break;
            }
            float sgn = v > 0.0f ? 1.0f : -1.0f;
            if (sgn != fwd_sign) {
                pi.integ = 0.0f;                         // adelante y atras no se parecen
                boost = 0.0f;
            }
            fwd_sign = sgn;
            if (od.mask) {
                // con encoders: si no avanza, mas potencia de a poco (ver MOT_BOOST_*)
                float meas = od.v * sgn;
                if (meas < MOT_BOOST_LOW * fabsf(v))
                    boost = fminf(boost + MOT_BOOST_RATE * dt, MOT_BOOST_MAX);
                else if (meas > MOT_BOOST_HIGH * fabsf(v))
                    boost = fmaxf(boost - MOT_BOOST_RATE * dt, 0.0f);
                v += sgn * boost;
            }
            float w_des = clampf(p[P_K_HEADING] * yaw_err, -p[P_W_MAX], p[P_W_MAX]);
            float u_max = p[P_FWD_DIFF_MAX] * fabsf(v);  // los dos lados para el mismo lado
            w_out = rate_pi(&pi, p, p[P_FWD_FF], w_des, gz, 2.0f * u_max / WHEEL_BASE_M, dt);
            float u = w_out * WHEEL_BASE_M / 2.0f;
            // A velocidad maxima los dos lados ya estan al 100 %: no queda margen para
            // corregir el rumbo. La correccion tiene prioridad: se baja el avance lo
            // necesario para que el lado de afuera no pase del maximo.
            float room = MAX_WHEEL_SPEED_MS - fabsf(u);
            if (fabsf(v) > room) v = copysignf(fmaxf(room, 0.3f * MAX_WHEEL_SPEED_MS), v);
            motors_set_sides(v - u, v + u, false);
            moving = true;
            break;
        }

        case MOTION_APPROACH: {
            // [2] objetivo, [3] minimo, [4] maximo (m)
            float target = c.v, lo = c.yaw_ref, hi = c.front_stop;
            if (creep_pulse) {
                if ((int32_t)(now - creep_end) < 0) {
                    moving = true;                       // sigue el pulso
                    break;
                }
                motors_stop();
                creep_pulse = false;
                creep_mark = ultrasonic_cycles();
                break;
            }
            motors_stop();
            if (status == MOTION_ST_DONE) break;
            if (ultrasonic_cycles() - creep_mark < MOT_CREEP_WAIT_CYCLES || !us_ok
                    || uf < 0.0f) {
                break;                                   // esperando lecturas nuevas
            }
            if (uf >= lo && uf <= hi) {
                status = MOTION_ST_DONE;
                break;
            }
            if (creep_last >= 0.0f) {
                bool crossed = (uf - target) * (creep_last - target) < 0.0f;
                if (fabsf(uf - creep_last) < 0.002f) {   // no se movio: mas fuerza
                    creep_duty = creep_duty + MOT_CREEP_STEP_DUTY > MAX_DUTY
                                 ? MAX_DUTY : creep_duty + MOT_CREEP_STEP_DUTY;
                    creep_ms = fminf(MOT_CREEP_MAX_MS, creep_ms * 1.3f);
                    creep_stuck++;
                } else {
                    creep_stuck = 0;
                    if (crossed) creep_ms = fmaxf(MOT_CREEP_MIN_MS, creep_ms * 0.6f);
                }
            }
            status = creep_stuck >= MOT_CREEP_STUCK ? MOTION_ST_STALLED : MOTION_ST_RUNNING;
            creep_last = uf;
            // lejos, pulsos mas largos (hasta 4 veces); cerca, el pulso aprendido
            float k = clampf(fabsf(uf - target) / 0.01f, 1.0f, 4.0f);
            int dir = uf > target ? 1 : -1;
            motors_set_duty_all(creep_duty, dir);
            creep_pulse = true;
            creep_end = now + (uint32_t)(creep_ms * k);
            moving = true;
            break;
        }

        case MOTION_TURN: {
            if (!imu_ok) {
                status = MOTION_ST_NO_IMU;
                motors_stop();
                break;
            }
            yaw_err = turn_target - yaw_c;
            if (status == MOTION_ST_DONE) {
                motors_stop();
                break;
            }
            // frena antes: el robot sigue girando ~stop_lead s despues de cortar.
            // Pasado del objetivo termina (no vuelve: el empujon de arranque al
            // cambiar de sentido hace ir y venir); lo que sobra lo corrige el FWD.
            float pred = yaw_err - gz * p[P_TURN_STOP_LEAD];
            float tol = p[P_TURN_TOL_DEG] * (float)M_PI / 180.0f;
            if (fabsf(yaw_err) <= tol || pred * turn_sign <= 0.0f) {
                status = MOTION_ST_DONE;
                motors_stop();
                pi.integ = 0.0f;
                break;
            }
            float mag = clampf(fabsf(p[P_TURN_KP] * yaw_err), p[P_TURN_W_MIN], p[P_TURN_W_MAX]);
            float w_des = copysignf(mag, yaw_err);
            w_out = rate_pi(&pi, p, p[P_TURN_FF], w_des, gz, w_turn_lim, dt);
            motors_set_twist(0.0f, w_out);
            moving = true;
            if (fabsf(gz) >= MOT_STALL_RATE) turn_moved_ms = now;
            status = now - turn_moved_ms > MOT_STALL_MS ? MOTION_ST_STALLED : MOTION_ST_RUNNING;
            break;
        }
        }

        if (moving) imu_notify_motion();       // el IMU no reestima el sesgo andando
        odom_get(&od);

        portENTER_CRITICAL(&s_mux);
        s_state[0] = c.seq;
        s_state[1] = (float)active_mode;
        s_state[2] = (float)status;
        s_state[3] = yaw_err;
        s_state[4] = lat;
        s_state[5] = gz;
        s_state[6] = w_out;
        s_state[7] = (float)s_params_rx;
        s_state[8] = od.dist;
        s_state[9] = od.v;
        s_state[10] = od.x;
        s_state[11] = od.y;
        s_state[12] = (float)od.mask;
        portEXIT_CRITICAL(&s_mux);

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(MOTION_PERIOD_MS));
    }
}

void motion_init(void)
{
    // nucleo 1: el WiFi corre en el 0. Prioridad alta: el lazo no espera a micro-ROS.
    xTaskCreatePinnedToCore(motion_task, "motion", 4096, NULL, 10, NULL, 1);
    ESP_LOGI(TAG, "control de movimiento a %d Hz", 1000 / MOTION_PERIOD_MS);
}
