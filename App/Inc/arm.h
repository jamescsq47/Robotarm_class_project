#pragma once

#include <stdbool.h>
#include "servo_motion.h"

typedef enum {
  ARM_OK, ARM_DISABLED, ARM_BUSY, ARM_RANGE, ARM_NEEDS_ZERO
} ArmResult;

void Arm_Enable(void);
void Arm_Disable(void);
void Arm_Stop(void);
void Arm_Process(uint32_t now);
ArmResult Arm_Move(const int16_t pose[SERVO_COUNT], uint32_t duration_ms, uint32_t now);
ArmResult Arm_Pick(uint32_t now);
bool Arm_IsEnabled(void);
bool Arm_IsBusy(void);
bool Arm_Lifting(void);
void Arm_GetPose(int16_t pose[SERVO_COUNT]);
