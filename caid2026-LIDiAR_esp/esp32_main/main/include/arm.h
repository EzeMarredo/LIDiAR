#pragma once
#include <stdbool.h>

typedef enum {
    JOINT_BASE = 0,
    JOINT_SHOULDER,
    JOINT_ELBOW,
    JOINT_COUNT
} arm_joint_t;

void arm_init(void);
void arm_set_joint(arm_joint_t j, float deg);
void arm_set_gripper_deg(float deg);
void arm_get_state(float out[4]);   // [base, hombro, codo, pinza] en grados actuales
void arm_enable(bool enable);       // false: sin pulso PWM (servos sueltos)
bool arm_is_enabled(void);