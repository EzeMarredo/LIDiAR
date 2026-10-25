#pragma once
#include "driver/gpio.h"
#include "driver/ledc.h"

// Pinout y parametros del robot Armadillo
// TODO: verificar todos los pines contra el esquematico

// ---------- ROS ----------
#define CAID_ROS_DOMAIN_ID  77

// ---------- Motores (2 canales: izq y der, 4WD en pares) ----------
#define MOTOR_L_PWM         GPIO_NUM_25
#define MOTOR_L_DIR         GPIO_NUM_33
#define MOTOR_L_CHANNEL     LEDC_CHANNEL_0
#define MOTOR_R_PWM         GPIO_NUM_27
#define MOTOR_R_DIR         GPIO_NUM_14
#define MOTOR_R_CHANNEL     LEDC_CHANNEL_1

#define WHEEL_BASE_M        0.15f   // distancia entre ruedas izq-der (medir)
#define MAX_WHEEL_SPEED_MS  0.40f   // velocidad lineal a duty maximo (medir)

// ---------- Encoders ----------
#define PIN_ENC_RIGHT       GPIO_NUM_21
#define PIN_ENC_LEFT        GPIO_NUM_26
#define ENC_PPR             20
#define ENC_PERIOD_MS       1000    // solo para /wheel_rpm; navegacion usa /wheel_ticks

// ---------- Ultrasonicos HC-SR04 (ECHO con divisor a 3.3 V) ----------
#define US_FRONT_TRIG       GPIO_NUM_4
#define US_FRONT_ECHO       GPIO_NUM_34
#define US_LEFT_TRIG        GPIO_NUM_16
#define US_LEFT_ECHO        GPIO_NUM_35
#define US_RIGHT_TRIG       GPIO_NUM_17
#define US_RIGHT_ECHO       GPIO_NUM_36
#define US_MAX_CM           300
#define US_TIMEOUT_MS       30
#define US_SAMPLES          3

// ---------- Brazo (3 GDL + pinza) ----------
#define ARM_BASE_PIN        GPIO_NUM_18
#define ARM_SHOULDER_PIN    GPIO_NUM_19
#define ARM_ELBOW_PIN       GPIO_NUM_22
#define ARM_GRIPPER_PIN     GPIO_NUM_23
#define SERVO_FREQ_HZ       50
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2500

// ---------- Safety ----------
#define CMD_TIMEOUT_MS      300
#define FRONT_STOP_CM       5.0f    // laberinto de 32 cm: el robot llega a ~7 cm de la pared