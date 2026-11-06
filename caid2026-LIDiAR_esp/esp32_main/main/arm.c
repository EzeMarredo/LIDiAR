#include <math.h>
#include "arm.h"
#include "config.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define ARM_MODE          LEDC_LOW_SPEED_MODE    // los motores usan HIGH_SPEED
#define ARM_TIMER         LEDC_TIMER_1
#define ARM_RES_BITS      14
#define ARM_PERIOD_US     (1000000 / SERVO_FREQ_HZ)
#define ARM_STEP_MS       20
#define ARM_DEG_PER_STEP  2.0f                   // 2° cada 20 ms = 100°/s

#define SERVO_COUNT       (JOINT_COUNT + 1)
#define SERVO_GRIPPER     JOINT_COUNT

static const char *TAG = "arm";

static const gpio_num_t s_pin[SERVO_COUNT] = {
    ARM_BASE_PIN, ARM_SHOULDER_PIN, ARM_ELBOW_PIN, ARM_GRIPPER_PIN
};
static const ledc_channel_t s_ch[SERVO_COUNT] = {
    LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3
};

// Limites MECANICOS (ultima barrera). La calibracion fina va en el YAML de ROS.
// TODO: medir con el brazo real
static const float s_min[SERVO_COUNT]  = {   0.0f,  15.0f,  15.0f,   0.0f };
static const float s_max[SERVO_COUNT]  = { 180.0f, 165.0f, 165.0f, 180.0f };
// Igual a poses.home y gripper.open_deg del nodo de manipulacion
static const float s_home[SERVO_COUNT] = {  90.0f, 150.0f,  30.0f,  90.0f };

static volatile float s_cur[SERVO_COUNT];
static volatile float s_target[SERVO_COUNT];
static volatile bool  s_enabled = false;     // arranca suelto: no salta a home al prender

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static void servo_write(int i, float deg)
{
    float us = SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    uint32_t duty = (uint32_t)(us * ((1 << ARM_RES_BITS) - 1) / ARM_PERIOD_US);
    ledc_set_duty(ARM_MODE, s_ch[i], duty);
    ledc_update_duty(ARM_MODE, s_ch[i]);
}

static void servo_off(int i)
{
    ledc_set_duty(ARM_MODE, s_ch[i], 0);         // sin pulso: el servo queda suelto
    ledc_update_duty(ARM_MODE, s_ch[i]);
}

static void arm_task(void *arg)
{
    while (1) {
        if (s_enabled) {
            for (int i = 0; i < SERVO_COUNT; i++) {
                float diff = s_target[i] - s_cur[i];
                if (fabsf(diff) > ARM_DEG_PER_STEP)
                    s_cur[i] += (diff > 0.0f ? ARM_DEG_PER_STEP : -ARM_DEG_PER_STEP);
                else
                    s_cur[i] = s_target[i];
                servo_write(i, s_cur[i]);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(ARM_STEP_MS));
    }
}

void arm_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = ARM_MODE,
        .duty_resolution = ARM_RES_BITS,
        .timer_num       = ARM_TIMER,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    for (int i = 0; i < SERVO_COUNT; i++) {
        ledc_channel_config_t ch = {
            .speed_mode = ARM_MODE,
            .channel    = s_ch[i],
            .timer_sel  = ARM_TIMER,
            .intr_type  = LEDC_INTR_DISABLE,
            .gpio_num   = s_pin[i],
            .duty       = 0,                     // sin pulso hasta el primer comando
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));

        s_cur[i]    = s_home[i];
        s_target[i] = s_home[i];
    }

    xTaskCreate(arm_task, "arm", 3072, NULL, 4, NULL);   // margen para ESP_LOG
    ESP_LOGI(TAG, "init (servos sueltos hasta el primer comando)");
}

void arm_enable(bool enable)
{
    if (enable == s_enabled) return;
    s_enabled = enable;
    if (!enable) {
        for (int i = 0; i < SERVO_COUNT; i++) servo_off(i);
        ESP_LOGW(TAG, "Servos sueltos");
    } else {
        ESP_LOGI(TAG, "Servos activos");
    }
}

bool arm_is_enabled(void)
{
    return s_enabled;
}

void arm_set_joint(arm_joint_t j, float deg)
{
    if (j >= JOINT_COUNT) return;
    s_target[j] = clampf(deg, s_min[j], s_max[j]);
}

void arm_set_gripper_deg(float deg)
{
    s_target[SERVO_GRIPPER] = clampf(deg, s_min[SERVO_GRIPPER], s_max[SERVO_GRIPPER]);
}

void arm_get_state(float out[4])
{
    for (int i = 0; i < SERVO_COUNT; i++) out[i] = s_cur[i];
}