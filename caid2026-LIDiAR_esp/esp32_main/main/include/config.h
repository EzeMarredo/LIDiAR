#pragma once
#include "driver/gpio.h"
#include "driver/ledc.h"

// Pinout del robot Armadillo segun el esquematico de la placa (ESP32 NodeMCU)

// ---------- ROS ----------
#define CAID_ROS_DOMAIN_ID  77

// ---------- Motores: 4 independientes, 2 puentes H L9110S ----------
// El firmware hace PWM por *_PWM (va a xIA, velocidad) y sentido por *_DIR (va a xIB).
// Puente delantero (conector P2, modulo rotado 180°): las pistas llegan derechas.
// Puente trasero   (conector P1, modulo derecho):     las pistas llegan cruzadas,
//   por eso en los traseros la net "dir" hace PWM y la net "pwm" hace sentido.
#define MOTOR_FL_PWM        GPIO_NUM_21   // net pwmMotorDI -> delantero A-1A
#define MOTOR_FL_DIR        GPIO_NUM_22   // net dirMotorDI -> delantero A-1B
#define MOTOR_FR_PWM        GPIO_NUM_18   // net pwmMotorDD -> delantero B-1A
#define MOTOR_FR_DIR        GPIO_NUM_19   // net dirMotorDD -> delantero B-1B
#define MOTOR_RL_PWM        GPIO_NUM_23   // net dirMotorTI -> trasero B-1A
#define MOTOR_RL_DIR        GPIO_NUM_16   // net pwmMotorTI -> trasero B-1B
#define MOTOR_RR_PWM        GPIO_NUM_25   // net dirMotorTD -> trasero A-1A
#define MOTOR_RR_DIR        GPIO_NUM_17   // net pwmMotorTD -> trasero A-1B

#define MOTOR_LEFT_INVERT   0       // 1 si los motores izquierdos giran al reves
#define MOTOR_RIGHT_INVERT  1       // los motores derechos giran al reves
#define MOTOR_MIN_DUTY      0       // duty minimo para que el motor arranque (0..1023)

#define WHEEL_BASE_M        0.15f   // distancia entre ruedas izq-der (medir)
#define MAX_WHEEL_SPEED_MS  0.40f   // velocidad lineal a duty maximo (medir)

// ---------- Encoders (uno por rueda) ----------
// Delanteros: encoder de ranura (modulo con comparador, flancos limpios).
// Traseros:   la señal pasa por un optoacoplador PC817 (U3, U4): flancos mas lentos.
#define ENC_FL_PIN          GPIO_NUM_5    // encoderRDI
#define ENC_FR_PIN          GPIO_NUM_2    // encoderRDD  (pin de arranque: si falla el flash, girar la rueda)
#define ENC_RL_PIN          GPIO_NUM_13   // encoderRTI  (via optoacoplador)
#define ENC_RR_PIN          GPIO_NUM_14   // encoderRTD  (via optoacoplador)
#define ENC_PPR             20      // ranuras del disco (verificar en las traseras)
#define ENC_MIN_PULSE_US    2000    // ignora pulsos mas juntos que esto (rebote)
#define ENC_PERIOD_MS       1000    // solo para /wheel_rpm; navegacion usa /wheel_ticks

// ---------- Ultrasonicos HC-SR04 ----------
// Un solo TRIG compartido (net 'trigger'): cada disparo mide los 3 a la vez,
// cada ECHO por interrupcion.
#define US_TRIG_PIN         GPIO_NUM_4    // trigger
#define US_FRONT_ECHO       GPIO_NUM_35   // echoCentral
#define US_LEFT_ECHO        GPIO_NUM_32   // echoIzquierda
#define US_RIGHT_ECHO       GPIO_NUM_34   // echoDerecho
#define US_MAX_CM           300
#define US_CYCLE_MS         60      // un disparo cada 60 ms (recomendado por el HC-SR04)
#define US_SAMPLES          3       // mediana de las ultimas N mediciones

// ---------- Brazo (3 GDL + pinza) ----------
#define ARM_BASE_PIN        GPIO_NUM_33   // pwmEje1
#define ARM_SHOULDER_PIN    GPIO_NUM_27   // pwmEje2
#define ARM_ELBOW_PIN       GPIO_NUM_26   // pwmEje3
#define ARM_GRIPPER_PIN     GPIO_NUM_12   // herramienta (pin de arranque: no debe estar en alto al prender)
#define SERVO_FREQ_HZ       50
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2500

// ---------- Safety ----------
#define CMD_TIMEOUT_MS      300
#define FRONT_STOP_CM       5.0f    // laberinto de 32 cm: el robot llega a ~7 cm de la pared