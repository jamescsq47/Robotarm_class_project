#pragma once

#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define BMM150_I2C_ADDRESS 0x13U

typedef struct {
  int32_t x_nt, y_nt, z_nt;
  int32_t heading_cdeg; /* Car +Y forward, +X right. Clockwise from magnetic north, -1 if undefined. */
} BMM150_Sample;

void BMM150_Begin(I2C_HandleTypeDef *i2c, uint32_t now);
void BMM150_Process(uint32_t now);
bool BMM150_GetSample(uint32_t now, BMM150_Sample *data, uint32_t *age_ms);
