#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  const char *state, *mode;
  int32_t heading_deg;
  int32_t target_deg;
  uint32_t distance_mm;
  uint32_t scan_period_ms;
  bool has_goal;
  int32_t x_mm, y_mm;
  int16_t goal_x_mm, goal_y_mm;
  uint32_t remaining_mm;
} AvoidStatus;

void Avoid_Init(void);
void Avoid_Start(int16_t heading_deg, uint32_t now);
void Avoid_Goto(int16_t x_mm, int16_t y_mm, uint32_t now);
void Avoid_Stop(void);
void Avoid_Process(uint32_t now);
bool Avoid_IsActive(void);
AvoidStatus Avoid_GetStatus(void);
