#undef NDEBUG
#include "imu_pose.h"
#include <assert.h>
#include <stdlib.h>
#include <string.h>

static MPU6050_RawData sample;
static uint32_t tick, measured;
static bool online = true;

bool MPU6050_GetSample(uint32_t now, MPU6050_RawData *data, uint32_t *age)
{
  if (!online) return false;
  *data = sample;
  *age = now - measured;
  return true;
}

static void NextSample(void)
{
  tick += 50U;
  measured = tick;
  ImuPose_Process(tick);
}

static void Still(void)
{
  ImuPose_CalibrateStill(tick);
  for (unsigned i = 0U; i < 20U; ++i) NextSample();
}

int main(void)
{
  assert(!ImuPose_CalibrateForward(tick));
  sample = (MPU6050_RawData){.accel_z = -16384, .gyro_x = 20, .gyro_y = -30, .gyro_z = 131};
  Still();
  ImuPoseStatus pose = ImuPose_GetStatus(tick);
  assert(pose.up_known && !pose.forward_known && pose.up_z_milli == -1000);
  assert(pose.yaw_valid && pose.yaw_cdeg == 0);

  assert(ImuPose_CalibrateForward(tick));
  for (unsigned i = 0U; i < 160U; ++i) {
    sample.accel_y = (i & 1U) != 0U ? 80 : -80;
    NextSample();
  }
  pose = ImuPose_GetStatus(tick);
  assert(strcmp(pose.calibration, "failed") == 0 && strcmp(pose.detail, "wait_push") == 0);
  assert(!pose.forward_known);

  assert(ImuPose_CalibrateForward(tick));
  sample.accel_y = 1400;
  NextSample();
  sample.accel_y = 600;
  NextSample();
  pose = ImuPose_GetStatus(tick);
  assert(ImuPose_IsCalibrating() && strcmp(pose.detail, "push_unstable") == 0);
  sample.accel_y = -1400;
  for (unsigned i = 0U; i < 3U; ++i) NextSample();
  assert(!ImuPose_GetStatus(tick).forward_known);
  sample.accel_y = 0;
  for (unsigned i = 0U; i < 3U; ++i) NextSample();
  sample.accel_y = 1400;
  for (unsigned i = 0U; i < 3U; ++i) NextSample();
  pose = ImuPose_GetStatus(tick);
  assert(pose.forward_known && pose.forward_mg == 85 && pose.left_mg == 0);

  sample.accel_y = 0;
  sample.accel_x = 1638;
  NextSample();
  pose = ImuPose_GetStatus(tick);
  assert(pose.forward_mg == 0 && pose.left_mg == 100);
  sample.accel_x = 0;

  sample.gyro_z = 131 - 90 * 131;
  for (unsigned i = 0U; i < 20U; ++i) NextSample();
  sample.gyro_z = 131;
  NextSample();
  pose = ImuPose_GetStatus(tick);
  assert(pose.yaw_valid && abs(pose.yaw_cdeg - 9000) <= 1);

  MPU6050_RawData body = sample;
  body.accel_x = 1638;
  body.accel_y = 819;
  body.gyro_z = 131 - 1310;
  ImuPose_TransformSample(&body);
  assert(body.accel_x == 819 && body.accel_y == 1638 && body.accel_z == 16384);
  assert(body.gyro_x == 0 && body.gyro_y == 0 && body.gyro_z == 1310);

  assert(ImuPose_CalibrateForward(tick));
  sample.accel_y = 1400;
  NextSample();
  sample.accel_y = -1400;
  NextSample();
  assert(ImuPose_IsCalibrating() && ImuPose_GetStatus(tick).forward_known);

  online = false;
  tick += 250U;
  ImuPose_Process(tick);
  pose = ImuPose_GetStatus(tick);
  assert(!pose.yaw_valid && !pose.fresh);
  tick += 8000U;
  ImuPose_Process(tick);
  pose = ImuPose_GetStatus(tick);
  assert(strcmp(pose.calibration, "failed") == 0 && strcmp(pose.detail, "imu_gap") == 0);
  online = true;
  sample.accel_y = 0;
  sample.accel_z = 16384;
  sample.gyro_z = 9 * 131;
  ImuPose_CalibrateStill(tick);
  for (unsigned i = 0U; i < 160U; ++i) NextSample();
  pose = ImuPose_GetStatus(tick);
  assert(strcmp(pose.calibration, "failed") == 0 && strcmp(pose.detail, "still_gyro") == 0);
  sample.gyro_z = 131;
  Still();
  pose = ImuPose_GetStatus(tick);
  assert(pose.yaw_valid && pose.yaw_cdeg == 0 && pose.up_z_milli == 1000);
  assert(!pose.forward_known);
  return 0;
}
