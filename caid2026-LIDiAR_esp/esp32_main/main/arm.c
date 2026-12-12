#include <math.h>
#include "arm.h"
#include "config.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

// Una sola tarea (cada ARM_PERIOD_MS) lleva cada servo hacia su OBJETIVO.
// Los comandos solo cambian el objetivo: recibir el mismo comando muchas veces
// (reenvio del panel, best effort) no reinicia la rampa ni corta el PWM.
// La pinza no tiene rampa: va directo al angulo pedido.
// El PWM se configura una sola vez en arm_init(); arm_enable() solo cambia un estado.

#define ARM_DEBUG        1                    // 1: log de cada comando recibido
#define ARM_LEDC_MODE    LEDC_LOW_SPEED_MODE
#define ARM_LEDC_TIMER   LEDC_TIMER_1         // los motores usan otro timer (ver motor_driver.c)
#define ARM_LEDC_CH0     LEDC_CHANNEL_4       // canales 4..7 (los motores usan 0..3)
#define ARM_RES_BITS     14
#define ARM_PERIOD_MS    20
#ifndef ARM_SPEED_DEG_S
// velocidad de la rampa (grados por segundo) de cada servo. Era 120 y la pinza sin
// rampa: los saltos bruscos le pegaban a los engranajes y el pico de corriente bajaba
// la tension de los demas servos (la pinza no cerraba con el brazo abajo).
#define ARM_SPEED_DEG_S  60.0f                // base / hombro / codo
#endif
#ifndef ARM_GRIPPER_SPEED_DEG_S
#define ARM_GRIPPER_SPEED_DEG_S  45.0f        // pinza
#endif

#define N_SERVOS 4                            // base, hombro, codo, pinza
#define GRIPPER  3

static const char *TAG = "arm";

static const gpio_num_t s_pin[N_SERVOS]  = { ARM_BASE_PIN, ARM_SHOULDER_PIN,
                                             ARM_ELBOW_PIN, ARM_GRIPPER_PIN };
// Limites medidos en el robot (grados de servo):
//   base   0 (derecha) .. 170 (izquierda). Entre 65 y 120 el brazo puede tapar la
//          ESP32-CAM: ya no se bloquea (lo maneja el operador)
//   hombro 0 .. 180 libre (pruebas 11/12); el brazo automático usa 90 arriba .. 180 abajo
//   codo   0 .. 180. En el recorrido 180 (11/12)
//   pinza  0 .. 180 libre (cerrada ~85, abierta ~150 con el horn actual)
static const float      s_min[N_SERVOS]  = {   0.0f,   0.0f,   0.0f,   0.0f };
static const float      s_max[N_SERVOS]  = { 170.0f, 180.0f, 180.0f, 180.0f };
static const float      s_home[N_SERVOS] = {  90.0f,  90.0f, 180.0f, 150.0f };   // inicial
static const float      s_speed[N_SERVOS] = { ARM_SPEED_DEG_S, ARM_SPEED_DEG_S,
                                              ARM_SPEED_DEG_S, ARM_GRIPPER_SPEED_DEG_S };

static float s_target[N_SERVOS];
static float s_cur[N_SERVOS];
static bool  s_enabled = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static uint32_t deg_to_duty(float deg)
{
    float us = SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
    float period_us = 1000000.0f / SERVO_FREQ_HZ;
    return (uint32_t)(us / period_us * ((1 << ARM_RES_BITS) - 1));
}

static void write_pwm(int i, uint32_t duty)
{
    ledc_set_duty(ARM_LEDC_MODE, (ledc_channel_t)(ARM_LEDC_CH0 + i), duty);
    ledc_update_duty(ARM_LEDC_MODE, (ledc_channel_t)(ARM_LEDC_CH0 + i));
}

static void arm_task(void *arg)
{
    uint32_t last_duty[N_SERVOS] = { UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX };
    TickType_t wake = xTaskGetTickCount();

    while (1) {
        float cur[N_SERVOS];
        bool en;

        portENTER_CRITICAL(&s_mux);
        en = s_enabled;
        for (int i = 0; i < N_SERVOS; i++) {
            const float step = s_speed[i] * ARM_PERIOD_MS / 1000.0f;
            float d = s_target[i] - s_cur[i];
            if (fabsf(d) <= step) s_cur[i] = s_target[i];
            else                  s_cur[i] += d > 0 ? step : -step;
            cur[i] = s_cur[i];
        }
        portEXIT_CRITICAL(&s_mux);

        // solo se escribe el PWM cuando cambia (sin cortes en el pulso)
        for (int i = 0; i < N_SERVOS; i++) {
            uint32_t duty = en ? deg_to_duty(cur[i]) : 0;
            if (duty != last_duty[i]) {
                write_pwm(i, duty);
                last_duty[i] = duty;
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(ARM_PERIOD_MS));
    }
}

void arm_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = ARM_LEDC_MODE,
        .duty_resolution = ARM_RES_BITS,
        .timer_num       = ARM_LEDC_TIMER,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    for (int i = 0; i < N_SERVOS; i++) {
        ledc_channel_config_t ch = {
            .gpio_num   = s_pin[i],
            .speed_mode = ARM_LEDC_MODE,
            .channel    = (ledc_channel_t)(ARM_LEDC_CH0 + i),
            .timer_sel  = ARM_LEDC_TIMER,
            .intr_type  = LEDC_INTR_DISABLE,
            .duty       = 0,                  // sin pulsos: servos sueltos
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
        s_target[i] = s_cur[i] = s_home[i];
    }

    xTaskCreate(arm_task, "arm", 3072, NULL, 6, NULL);
    ESP_LOGI(TAG, "brazo listo (sueltos). Pines base=%d hombro=%d codo=%d pinza=%d, rampa %.0f deg/s",
             ARM_BASE_PIN, ARM_SHOULDER_PIN, ARM_ELBOW_PIN, ARM_GRIPPER_PIN, ARM_SPEED_DEG_S);
}

void arm_set_joint(arm_joint_t j, float deg)
{
    if (j >= JOINT_COUNT || isnan(deg)) return;
    deg = clampf(deg, s_min[j], s_max[j]);
    portENTER_CRITICAL(&s_mux);
    s_target[j] = deg;
    portEXIT_CRITICAL(&s_mux);
}

void arm_set_gripper_deg(float deg)
{
    if (isnan(deg)) return;
    portENTER_CRITICAL(&s_mux);
    s_target[GRIPPER] = clampf(deg, s_min[GRIPPER], s_max[GRIPPER]);
    portEXIT_CRITICAL(&s_mux);

#if ARM_DEBUG
    // arm_cb llama a la pinza al final: aca ya estan los 4 objetivos del comando
    static int64_t last_log = 0;
    int64_t now = esp_log_timestamp();
    if (now - last_log > 200) {               // como maximo 5 logs por segundo
        last_log = now;
        ESP_LOGI(TAG, "cmd -> base=%.0f hombro=%.0f codo=%.0f pinza=%.0f",
                 s_target[0], s_target[1], s_target[2], s_target[3]);
    }
#endif
}

void arm_enable(bool en)
{
    bool changed;
    portENTER_CRITICAL(&s_mux);
    changed = (s_enabled != en);
    s_enabled = en;
    portEXIT_CRITICAL(&s_mux);
    if (changed) ESP_LOGI(TAG, "servos %s", en ? "ACTIVOS" : "sueltos");
}

bool arm_is_enabled(void)
{
    return s_enabled;
}

void arm_get_state(float out[4])
{
    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < N_SERVOS; i++) out[i] = s_cur[i];
    portEXIT_CRITICAL(&s_mux);
}