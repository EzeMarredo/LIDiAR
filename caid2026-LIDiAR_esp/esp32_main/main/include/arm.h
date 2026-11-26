#pragma once
#include <stdbool.h>

typedef enum {
    JOINT_BASE = 0,
    JOINT_SHOULDER,
    JOINT_ELBOW,
    JOINT_COUNT
} arm_joint_t;

void arm_init(void);                          // servos sueltos hasta arm_enable(true)
void arm_set_joint(arm_joint_t j, float deg); // objetivo de una articulacion (con rampa)
void arm_set_gripper_deg(float deg);          // pinza: directo, sin rampa
void arm_enable(bool en);                     // false = sin pulsos (servos sueltos)
bool arm_is_enabled(void);
void arm_get_state(float out[4]);             // [base, hombro, codo, pinza] grados actuales