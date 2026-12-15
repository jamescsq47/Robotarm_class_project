#pragma once

#include "stm32f4xx_hal.h"
#include <stdbool.h>

typedef struct {
  int16_t accel_x, accel_y, accel_z, temperature, gyro_x, gyro_y, gyro_z;
} MPU6050_RawData;

void MPU6050_Begin(I2C_HandleTypeDef *i2c, uint32_t now);
void MPU6050_Process(uint32_t now, bool fast);
bool MPU6050_GetSample(uint32_t now, MPU6050_RawData *data, uint32_t *age_ms);
uint8_t MPU6050_GetAddress(void);
uint8_t MPU6050_GetWhoAmI(void);
int32_t MPU6050_AccelToMilliG(int16_t raw);
int32_t MPU6050_GyroToMilliDps(int16_t raw);
