#pragma once

#include "servo_motion.h"

void ArmPwm_Start(const uint16_t pulse[SERVO_COUNT]);
void ArmPwm_Stop(void);
void ArmPwm_Set(const uint16_t pulse[SERVO_COUNT]);
void ArmPwm_IRQHandler(void);
