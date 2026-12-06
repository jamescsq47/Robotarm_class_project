#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  const char *state;
  int32_t heading_deg;
  int32_t target_deg;
  uint32_t distance_mm;
} AvoidStatus;

void Avoid_Init(void);
void Avoid_Start(int16_t heading_deg, uint32_t now);
void Avoid_Stop(void);
void Avoid_Process(uint32_t now);
bool Avoid_IsActive(void);
AvoidStatus Avoid_GetStatus(void);
