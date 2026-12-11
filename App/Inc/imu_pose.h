#pragma once

#include "mpu6050.h"

typedef struct {
  const char *calibration, *detail;
  bool up_known, forward_known, yaw_valid, fresh;
  int32_t yaw_cdeg, yaw_rate_mdps;
  int32_t forward_mg, left_mg, up_z_milli;
} ImuPoseStatus;

void ImuPose_CalibrateStill(uint32_t now);
bool ImuPose_CalibrateForward(uint32_t now);
void ImuPose_SetStillReference(const MPU6050_RawData *reference);
void ImuPose_CalibrateForwardAuto(uint32_t now);
bool ImuPose_IsCalibrating(void);
void ImuPose_CancelCalibration(void);
void ImuPose_Process(uint32_t now);
ImuPoseStatus ImuPose_GetStatus(uint32_t now);
void ImuPose_TransformSample(MPU6050_RawData *sample);
