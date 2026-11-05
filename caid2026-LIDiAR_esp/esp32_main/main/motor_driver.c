#include "motor_driver.h"
#include "config.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"

#define MOTOR_MODE     LEDC_HIGH_SPEED_MODE
#define MOTOR_TIMER    LEDC_TIMER_0
#define MOTOR_FREQ_HZ  500
#define MOTOR_DEBUG    0     // 1: imprime velocidades en cada cmd_vel (pruebas)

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
    timer.freq_hz         = MOTOR_FREQ_HZ;
    timer.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (int i = 0; i < M_COUNT; i++) motor_hw_init(&s_motors[i]);
    ESP_LOGI(TAG, "4 motores inicializados");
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

static void set_wheel(motor_id_t id, float speed_ms)
{
    float r = speed_ms / MAX_WHEEL_SPEED_MS;
    if (r < 0.0f) r = -r;
    if (r > 1.0f) r = 1.0f;

    uint32_t duty = 0;
    if (r > 0.001f) {
        // escala la velocidad pedida al rango [MOTOR_MIN_DUTY, MAX_DUTY]
        duty = MOTOR_MIN_DUTY + (uint32_t)(r * (MAX_DUTY - MOTOR_MIN_DUTY));
    }
    motor_set(id, duty, speed_ms >= 0.0f ? MOTOR_FWD : MOTOR_BWD);
}

void motors_set_twist(float v, float w)
{
    // traccion diferencial: las dos ruedas de cada lado reciben la misma velocidad
    float vl = v - w * WHEEL_BASE_M / 2.0f;
    float vr = v + w * WHEEL_BASE_M / 2.0f;
#if MOTOR_LEFT_INVERT
    vl = -vl;                               // lado izquierdo montado al reves
#endif
#if MOTOR_RIGHT_INVERT
    vr = -vr;                               // lado derecho montado al reves
#endif
    set_wheel(M_FL, vl);
    set_wheel(M_RL, vl);
    set_wheel(M_FR, vr);
    set_wheel(M_RR, vr);

#if MOTOR_DEBUG
    ESP_LOGI(TAG, "v=%.2f w=%.2f -> izq=%.2f m/s  der=%.2f m/s", v, w, vl, vr);
#endif
}

void motors_stop(void)
{
    for (int i = 0; i < M_COUNT; i++) motor_set((motor_id_t)i, 0, MOTOR_FWD);
}