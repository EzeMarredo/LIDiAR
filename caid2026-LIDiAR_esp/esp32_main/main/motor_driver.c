#include "motor_driver.h"
#include "config.h"
#include "esp_err.h"
#include "esp_log.h"

#define MOTOR_MODE     LEDC_HIGH_SPEED_MODE
#define MOTOR_TIMER    LEDC_TIMER_0
#define MOTOR_FREQ_HZ  500

static const char *TAG = "motor";

static motor_t *s_left  = NULL;
static motor_t *s_right = NULL;

static void motor_init(motor_t *m)
{
    ledc_channel_config_t ch = {0};
    ch.gpio_num   = m->pin_pwm;
    ch.speed_mode = MOTOR_MODE;
    ch.channel    = m->channel;
    ch.intr_type  = LEDC_INTR_DISABLE;
    ch.timer_sel  = MOTOR_TIMER;
    ch.duty       = 0;
    ch.hpoint     = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&ch));

    gpio_reset_pin(m->pin_dir);
    gpio_set_direction(m->pin_dir, GPIO_MODE_OUTPUT);
    gpio_set_level(m->pin_dir, 0);
}

void motors_init(motor_t *left, motor_t *right)
{
    ledc_timer_config_t timer = {0};
    timer.speed_mode      = MOTOR_MODE;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.timer_num       = MOTOR_TIMER;
    timer.freq_hz         = MOTOR_FREQ_HZ;
    timer.clk_cfg         = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    motor_init(left);
    motor_init(right);
    s_left  = left;
    s_right = right;

    ESP_LOGI(TAG, "Motores inicializados");
}

void motor_set(motor_t *m, uint32_t duty, motor_dir_t dir)
{
    if (!m) return;
    if (duty > MAX_DUTY) duty = MAX_DUTY;

    if (dir == MOTOR_FWD) {
        gpio_set_level(m->pin_dir, 0);
        ledc_set_duty(MOTOR_MODE, m->channel, duty);
    } else {
        gpio_set_level(m->pin_dir, 1);
        ledc_set_duty(MOTOR_MODE, m->channel, MAX_DUTY - duty);
    }
    ledc_update_duty(MOTOR_MODE, m->channel);
}

static void set_wheel(motor_t *m, float speed_ms)
{
    float r = speed_ms / MAX_WHEEL_SPEED_MS;
    if (r < 0.0f) r = -r;
    if (r > 1.0f) r = 1.0f;
    motor_set(m, (uint32_t)(r * MAX_DUTY), speed_ms >= 0.0f ? MOTOR_FWD : MOTOR_BWD);
}

void motors_set_twist(float v, float w)
{
    set_wheel(s_left,  v - w * WHEEL_BASE_M / 2.0f);
    set_wheel(s_right, v + w * WHEEL_BASE_M / 2.0f);
}

void motors_stop(void)
{
    motor_set(s_left,  0, MOTOR_FWD);
    motor_set(s_right, 0, MOTOR_FWD);
}