#pragma once

#include "mpu6050.h"

typedef struct {
  const char *calibration, *detail;
  bool up_known, forward_known, yaw_valid, fresh, launch_detected;
  int32_t yaw_cdeg, yaw_rate_mdps;
  int32_t forward_mg, left_mg, up_z_milli;
  uint32_t peak_dv_mm_s, coherence_pct;
} ImuPoseStatus;

void ImuPose_CalibrateStill(uint32_t now);
bool ImuPose_CalibrateForward(uint32_t now);
void ImuPose_SetStillReference(const MPU6050_RawData *reference);
bool ImuPose_RefreshStillReference(const MPU6050_RawData *reference);
void ImuPose_CalibrateForwardAuto(uint32_t now);
bool ImuPose_AutoActive(void);
void ImuPose_EndAuto(void);
bool ImuPose_IsCalibrating(void);
void ImuPose_CancelCalibration(void);
void ImuPose_Process(uint32_t now);
ImuPoseStatus ImuPose_GetStatus(uint32_t now);
void ImuPose_TransformSample(MPU6050_RawData *sample);
/* Unit vector in sensor coordinates. A weak launch is local to this run. */
bool ImuPose_GetTravelAxis(float axis[3]);
