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

// Potencia de los motores (PWM 0..1023, 1023 = 100 %). Valores de la rama cata,
// probados en el robot. Cualquier velocidad pedida mayor que 0 arranca desde el
// minimo y llega al 100 % cuando se pide MAX_WHEEL_SPEED_MS o mas.
#define MOTOR_MIN_DUTY       600    // 60 %: potencia minima para AVANZAR
#define MOTOR_MIN_DUTY_TURN  800    // 80 %: potencia minima para GIRAR en el lugar (el 4WD arrastra)
#define MOTOR_KICK_DUTY      1023   // 100 %: "empujon" al arrancar o cambiar de sentido
#define MOTOR_KICK_MS        100    // duracion del empujon [ms]

// Frecuencia del PWM de los motores. Era 500 Hz; a 10 kHz el L9110S anda bien (probado
// por otros equipos) y el motor recibe una corriente mas pareja. OJO: MOTOR_MIN_DUTY,
// MOTOR_MIN_DUTY_TURN y MAX_WHEEL_SPEED_MS se midieron a 500 Hz: volver a medirlos
// (ver README.md, "Cambio de frecuencia del PWM").
#define MOTOR_PWM_FREQ_HZ   1000

#define WHEEL_BASE_M        0.15f   // distancia entre ruedas izq-der (medir)
#define MAX_WHEEL_SPEED_MS  0.29f   // velocidad real al 100 % (medida con el encoder FR)

// ---------- Encoders (uno por rueda) ----------
// Los cuatro son encoders de ranura (modulo con comparador); los traseros ya no pasan
// por optoacoplador.
#define ENC_FL_PIN          GPIO_NUM_5    // encoderRDI
#define ENC_FR_PIN          GPIO_NUM_2    // encoderRDD  (pin de arranque: si falla el flash, girar la rueda)
#define ENC_RL_PIN          GPIO_NUM_13   // encoderRTI
#define ENC_RR_PIN          GPIO_NUM_14   // encoderRTD
#define ENC_PPR             20      // ranuras del disco
// ignora pulsos mas juntos que esto (rebote). A 0.5 m/s hay un pulso cada ~20 ms; el
// trasero izquierdo contaba el doble que los demas (grabaciones del 2/12): rebotes
#define ENC_MIN_PULSE_US    5000
#define ENC_PERIOD_MS       1000    // solo para /wheel_rpm

// ---------- Odometria con encoders (odom.c, va en /motion/state) ----------
#define WHEEL_DIAMETER_M    0.065f
#define ENC_M_PER_TICK      (3.14159265f * WHEEL_DIAMETER_M / (float)ENC_PPR)   // ~1 cm
// Ruedas que se usan: bit0 FL, bit1 FR, bit2 RL, bit3 RR. El delantero izquierdo
// anda mal (dic 2026): afuera. Arreglado, poner 0x0F.
#define ENC_USE_MASK        0x0E
// Pulsos por ranura de cada rueda [FL, FR, RL, RR] (la odometria divide por esto). El
// trasero izquierdo tiene 20 ranuras pero cuenta el doble (2.27x en la sesion del 2/12:
// el sensor da un pulso en cada borde de la ranura). Si se ajusta el potenciometro del
// modulo y pasa a contar bien, poner 1: si no, el control de ruedas sanas lo saca solo.
#define ENC_PULSES_PER_SLOT { 1.0f, 1.0f, 2.0f, 1.0f }
// Ruedas sanas: en cada ventana de ENC_HEALTH_TICKS pulsos, una rueda vale si cuenta
// parecido (cociente <= ENC_HEALTH_MAX) a por lo menos OTRA rueda. Una que cuenta el
// doble (rebotes) o nada (cable suelto) no coincide con ninguna y queda afuera hasta que
// vuelva a contar bien. Con dos ruedas que no coinciden no se sabe cual esta bien: las
// dos afuera (sin odometria: la navegacion vuelve a tiempo x velocidad). Antes se
// comparaba con la mediana y [0.5, 2.0]: una rueda que contaba el doble pasaba y el
// mapa salia estirado 1.6x (grabacion del 2/12).
#define ENC_HEALTH_TICKS    30
#define ENC_HEALTH_MAX      1.4f
// con un solo lado sano, el avance solo se cuenta si el robot casi no gira [rad/s]
#define ENC_ONE_SIDE_MAX_GZ 0.5f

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
// Filtro de saltos (antes de la mediana): con el TRIG compartido, un sensor a veces
// recibe el eco de OTRO (en las grabaciones del 30/11 el derecho alternaba 1.24 m /
// 0.67 m = lo que leia el izquierdo). Una lectura que salta mas de US_JUMP_CM de la
// ultima aceptada recien vale si la siguiente la confirma (a menos de US_CONFIRM_CM).
#define US_JUMP_CM          8.0f
#define US_CONFIRM_CM       4.0f

// ---------- Brazo (3 GDL + pinza) ----------
#define ARM_BASE_PIN        GPIO_NUM_33   // pwmEje1
#define ARM_SHOULDER_PIN    GPIO_NUM_27   // pwmEje2
#define ARM_ELBOW_PIN       GPIO_NUM_26   // pwmEje3
#define ARM_GRIPPER_PIN     GPIO_NUM_12   // herramienta (pin de arranque: no debe estar en alto al prender)
#define SERVO_FREQ_HZ       50
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2500

// ---------- Safety ----------
#define CMD_TIMEOUT_MS      300     // /cmd_vel (teleop, lazo abierto)
// /motion/cmd: el lazo lo cierra la ESP con sus sensores (frena sola con la pared de
// adelante), asi que un hueco corto del WiFi no tiene por que frenar el robot
#define MOTION_CMD_TIMEOUT_MS 700
#define FRONT_STOP_CM       5.0f    // laberinto de 32 cm: el robot llega a ~7 cm de la pared


// ---------- IMU (MPU6050 / GY-521) por I2C ----------
// SDA en GPIO15 y SCL en GPIO0. Son pines de arranque que tienen que estar en ALTO
// al prender (GPIO0 bajo = modo descarga): los pull-ups del GY-521 los dejan en alto.
// No se usan GPIO1/GPIO3 porque el chip USB-serie maneja GPIO3 y la consola usa ambos.
#define IMU_SDA_PIN        GPIO_NUM_15
#define IMU_SCL_PIN        GPIO_NUM_0
#define IMU_I2C_ADDR       0x68          // AD0 a GND (0x69 si AD0 a 3.3 V)
#define IMU_I2C_HZ         100000
#define IMU_YAW_SIGN       1.0f          // -1.0f si la IMU esta montada boca abajo
#define IMU_DEADBAND_DPS   0.3f          // giro menor a esto = quieto (reduce la deriva)
#define IMU_CALIB_SAMPLES  200           // ~1 s de promedio al arrancar (robot quieto)
#define IMU_FRAME_ID       "base_link"

// ---------- Control de movimiento en la ESP (motion.c, /motion/cmd) ----------
// Lazo a 100 Hz con el giroscopo y los ultrasonicos de la placa (sin WiFi en el medio).
// Valores por defecto: navigation_node manda los de caid_params.yaml (seccion
// navigation_node/esp) cuando el robot esta quieto, asi se ajustan sin reflashear.
#define MOTION_PERIOD_MS    10
#define MOT_K_HEADING       4.0f    // rad/s de giro pedido por rad de error de rumbo
#define MOT_K_LATERAL       6.0f    // rad de correccion de rumbo por m de desvio lateral
#define MOT_MAX_CORR_DEG    12.0f
#define MOT_DEAD_ZONE       0.01f   // m
#define MOT_CENTER_WALL     0.40f   // lateral menor a esto = pared para centrarse [m]
// Pegado a una pared: con un lateral a menos de MOT_NEAR_WALL la correccion maxima sube
// de a poco de MOT_MAX_CORR_DEG (o la que manda ROS) hasta MOT_NEAR_CORR_DEG, que llega
// con el lateral en MOT_NEAR_WALL_MIN. Con 12 grados se iba raspando la pared (4/12).
#define MOT_NEAR_WALL       0.10f
#define MOT_NEAR_WALL_MIN   0.05f
#define MOT_NEAR_CORR_DEG   30.0f
#define MOT_SIDE_TARGET     0.20f   // lateral con el robot centrado [m] (ROS manda el aprendido)
#define MOT_ALIGN_RATE      0.15f   // correccion de la deriva del giroscopo con las paredes
#define MOT_ALIGN_MAX_E     0.03f   // m
#define MOT_W_MAX           1.0f    // giro maximo pedido avanzando [rad/s]
// Lazo interno de velocidad de giro (PI sobre el giroscopo): compensa que un lado
// empuje mas, la bateria, el piso y la potencia minima de los motores. En la pista
// (30/11) el robot pedia girar a la derecha al maximo y seguia contra la pared
// izquierda: sin medir el giro, nadie lo corregia.
#define MOT_RATE_KP         0.6f
#define MOT_RATE_KI         3.0f    // 1/s
#define MOT_RATE_I_MAX      3.0f    // rad/s (limite del integrador)
#define MOT_FWD_FF          1.5f    // giro mandado / giro pedido avanzando (antes de corregir)
#define MOT_TURN_FF         1.5f    // idem girando en el lugar
#define MOT_FWD_DIFF_MAX    0.9f    // diferencia entre lados avanzando, fraccion de v
// Giro en el lugar hasta un rumbo
#define MOT_TURN_KP         3.0f    // rad/s pedidos por rad que falta
#define MOT_TURN_W_MAX      2.0f    // rad/s
#define MOT_TURN_W_MIN      0.6f    // rad/s (menos no vence el rozamiento)
#define MOT_TURN_TOL_DEG    2.0f
#define MOT_TURN_STOP_LEAD  0.10f   // s que sigue girando despues de cortar
// Pared de adelante
#define MOT_FRONT_K         1.5f    // v maxima = FRONT_K * (frontal - front_stop)
#define MOT_FRONT_V_MIN     0.05f   // m/s
// Trabado: pide girar y el giroscopo no ve giro
#define MOT_STALL_RATE      0.15f   // rad/s
#define MOT_STALL_MS        1500
// Acercamiento fino con el frontal (agarre): pulsos que se ajustan solos
#define MOT_CREEP_PULSE_MS  60      // pulso inicial
#define MOT_CREEP_MIN_MS    20
#define MOT_CREEP_MAX_MS    250
#define MOT_CREEP_WAIT_CYCLES 3     // mediciones nuevas del frontal despues de cada pulso
#define MOT_CREEP_STEP_DUTY 60      // + potencia si un pulso no lo movio
#define MOT_CREEP_STUCK     8       // pulsos seguidos sin moverse = trabado
// Avance lento con los encoders (FWD): si se pide avanzar y las ruedas no giran (velocidad
// medida < MOT_BOOST_LOW * pedida), se suma velocidad de a poco hasta que se mueve; se
// saca cuando va mas rapido que MOT_BOOST_HIGH * pedida. Con el PWM a 10 kHz, 0.06 m/s
// (60 % + un poco) no movia el robot (pista 2/12: 30 s quieto frente al cubo).
#define MOT_BOOST_LOW       0.5f
#define MOT_BOOST_HIGH      1.5f
#define MOT_BOOST_RATE      0.15f   // m/s por segundo
#define MOT_BOOST_MAX       0.20f   // m/s
