#include <math.h>
#include <stdbool.h>
#include "motor_driver.h"
#include "encoder.h"
#include "config.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#define MOTOR_MODE     LEDC_HIGH_SPEED_MODE
#define MOTOR_TIMER    LEDC_TIMER_0
#ifndef MOTOR_PWM_FREQ_HZ
#define MOTOR_PWM_FREQ_HZ  500               // config.h
#endif
#define MOTOR_DEBUG    0     // 1: imprime velocidades y potencia en cada cmd_vel (pruebas)

// Valores por defecto si no estan en config.h
#ifndef MOTOR_MIN_DUTY_TURN
#define MOTOR_MIN_DUTY_TURN  MOTOR_MIN_DUTY
#endif
#ifndef MOTOR_KICK_DUTY
#define MOTOR_KICK_DUTY      MAX_DUTY
#endif
#ifndef MOTOR_KICK_MS
#define MOTOR_KICK_MS        60
#endif

// Se considera "giro" (y se usa MOTOR_MIN_DUTY_TURN) cuando la parte de giro de cada
// lado es mayor que esta fraccion del avance: giro en el lugar o curva muy cerrada.
#define TURN_RATIO     0.5f

static const char *TAG = "motor";

typedef struct {
    ledc_channel_t channel;
    gpio_num_t     pin_pwm;
    gpio_num_t     pin_dir;
} motor_t;

static const motor_t s_motors[M_COUNT] = {
    [M_FL] = { LEDC_CHANNEL_0, MOTOR_FL_PWM, MOTOR_FL_DIR },
    [M_FR] = { LEDC_CHANNEL_1, MOTOR_FR_PWM, MOTOR_FR_DIR },
    [M_RL] = { LEDC_CHANNEL_2, MOTOR_RL_PWM, MOTOR_RL_DIR },
    [M_RR] = { LEDC_CHANNEL_3, MOTOR_RR_PWM, MOTOR_RR_DIR },
};

// Estado de cada rueda para el "empujon" de arranque
typedef struct {
    int8_t  dir;            // -1 atras, 0 quieta, +1 adelante (ultimo comando)
    int64_t kick_until_us;  // hasta cuando se aplica el empujon
} wheel_state_t;

static wheel_state_t s_state[M_COUNT];

static void motor_hw_init(const motor_t *m)
{
    gpio_reset_pin(m->pin_dir);
    gpio_set_direction(m->pin_dir, GPIO_MODE_OUTPUT);
    gpio_set_level(m->pin_dir, 0);

    ledc_channel_config_t ch = {0};
    ch.gpio_num   = m->pin_pwm;
    ch.speed_mode = MOTOR_MODE;
    ch.channel    = m->channel;
    ch.intr_type  = LEDC_INTR_DISABLE;
    ch.timer_sel  = MOTOR_TIMER;
    ch.duty       = 0;
    ch.hpoint     = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));
}

void motors_init(void)
{
    ledc_timer_config_t timer = {0};
    timer.speed_mode      = MOTOR_MODE;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.timer_num       = MOTOR_TIMER;
    timer.freq_hz         = MOTOR_PWM_FREQ_HZ;   // 10 bits: hasta ~78 kHz con este reloj
    timer.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < M_COUNT; i++) {
        motor_hw_init(&s_motors[i]);
        s_state[i].dir = 0;
        s_state[i].kick_until_us = 0;
    }
    ESP_LOGI(TAG, "4 motores inicializados (PWM %d Hz, min avance %d, min giro %d, "
             "empujon %d por %d ms)", MOTOR_PWM_FREQ_HZ, MOTOR_MIN_DUTY, MOTOR_MIN_DUTY_TURN,
             MOTOR_KICK_DUTY, MOTOR_KICK_MS);
}

void motor_set(motor_id_t id, uint32_t duty, motor_dir_t dir)
{
    if (id >= M_COUNT) return;
    const motor_t *m = &s_motors[id];
    if (duty > MAX_DUTY) duty = MAX_DUTY;

    // L9110S: IB = sentido. En reversa (IB alto) el motor anda cuando IA esta en bajo,
    // por eso el duty se invierte.
    if (dir == MOTOR_FWD) {
        gpio_set_level(m->pin_dir, 0);
        ledc_set_duty(MOTOR_MODE, m->channel, duty);
    } else {
        gpio_set_level(m->pin_dir, 1);
        ledc_set_duty(MOTOR_MODE, m->channel, MAX_DUTY - duty);
    }
    ledc_update_duty(MOTOR_MODE, m->channel);
}

// speed_ms: velocidad pedida a la rueda; min_duty: potencia minima para que arranque
static uint32_t set_wheel(motor_id_t id, float speed_ms, uint32_t min_duty)
{
    float r = fabsf(speed_ms) / MAX_WHEEL_SPEED_MS;
    if (r > 1.0f) r = 1.0f;

    int8_t dir = 0;
    if (r > 0.001f) dir = speed_ms >= 0.0f ? 1 : -1;

    uint32_t duty = 0;
    if (dir != 0) {
        // escala la velocidad pedida al rango [min_duty, MAX_DUTY]: sin zona muerta
        duty = min_duty + (uint32_t)(r * (MAX_DUTY - min_duty));

        // empujon: al arrancar desde quieta o al cambiar de sentido, casi toda la
        // potencia durante MOTOR_KICK_MS para vencer el rozamiento estatico
        int64_t now = esp_timer_get_time();
        if (s_state[id].dir != dir) {
            s_state[id].kick_until_us = now + (int64_t)MOTOR_KICK_MS * 1000;
        }
        if (now < s_state[id].kick_until_us && duty < MOTOR_KICK_DUTY) {
            duty = MOTOR_KICK_DUTY;
        }
    }
    s_state[id].dir = dir;
    motor_set(id, duty, dir >= 0 ? MOTOR_FWD : MOTOR_BWD);
    return duty;
}

void motors_set_sides(float vl, float vr, bool turning)
{
    uint32_t min_duty = turning ? MOTOR_MIN_DUTY_TURN : MOTOR_MIN_DUTY;
    // sentido de cada rueda para la odometria (marco del robot, antes de invertir)
    int sl = vl > 1e-4f ? 1 : (vl < -1e-4f ? -1 : 0);
    int sr = vr > 1e-4f ? 1 : (vr < -1e-4f ? -1 : 0);
    encoder_set_sign(ENC_FL, sl);
    encoder_set_sign(ENC_RL, sl);
    encoder_set_sign(ENC_FR, sr);
    encoder_set_sign(ENC_RR, sr);
#if MOTOR_LEFT_INVERT
    vl = -vl;                               // lado izquierdo montado al reves
#endif
#if MOTOR_RIGHT_INVERT
    vr = -vr;                               // lado derecho montado al reves
#endif
    uint32_t dl = set_wheel(M_FL, vl, min_duty);
    set_wheel(M_RL, vl, min_duty);
    uint32_t dr = set_wheel(M_FR, vr, min_duty);
    set_wheel(M_RR, vr, min_duty);

#if MOTOR_DEBUG
    ESP_LOGI(TAG, "%s izq=%.2f m/s (duty %lu)  der=%.2f m/s (duty %lu)",
             turning ? "[giro]" : "", vl, (unsigned long)dl, vr, (unsigned long)dr);
#else
    (void)dl;
    (void)dr;
#endif
}

void motors_set_twist(float v, float w)
{
    // traccion diferencial: las dos ruedas de cada lado reciben la misma velocidad
    float turn = w * WHEEL_BASE_M / 2.0f;

    // girando en el lugar (o curva muy cerrada): el 4WD arrastra las ruedas de
    // costado y necesita mas potencia minima que para avanzar
    bool turning = fabsf(w) > 1e-3f && fabsf(turn) > TURN_RATIO * fabsf(v);
    motors_set_sides(v - turn, v + turn, turning);
}

void motors_set_duty_all(uint32_t duty, int dir)
{
    // los cuatro a la misma potencia, sin empujon (pulsos cortos de acercamiento)
    for (int i = 0; i < ENC_COUNT; i++) encoder_set_sign((enc_id_t)i, dir);
    for (int i = 0; i < M_COUNT; i++) {
        bool right = (i == M_FR || i == M_RR);
        int d = dir;
#if MOTOR_LEFT_INVERT
        if (!right) d = -d;
#endif
#if MOTOR_RIGHT_INVERT
        if (right) d = -d;
#endif
        motor_set((motor_id_t)i, dir ? duty : 0, d >= 0 ? MOTOR_FWD : MOTOR_BWD);
        s_state[i].dir = (int8_t)d;
    }
}

void motors_stop(void)
{
    for (int i = 0; i < M_COUNT; i++) {
        motor_set((motor_id_t)i, 0, MOTOR_FWD);
        s_state[i].dir = 0;
    }
}