#undef NDEBUG
#include "imu_pose.h"
#include <assert.h>
#include <math.h>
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

static void FastSample(void)
{
  tick += 10U;
  measured = tick;
  ImuPose_Process(tick);
}

static void TestTiltedLaunch(void)
{
  /* up=(.6,0,-.8), forward=(.48,.8,.36), including inverted Z. */
  const MPU6050_RawData rest = {.accel_x = 9830, .accel_z = -13107, .gyro_x = 50, .gyro_z = -40};
  sample = rest;
  Still();
  ImuPose_CalibrateForwardAuto(tick);
  for (unsigned i = 0; i < 45; ++i) {
    int sign = i % 2 ? 1 : -1;
    sample.accel_x = (int16_t)(rest.accel_x + sign * 600);
    sample.accel_z = (int16_t)(rest.accel_z - sign * 800);
    FastSample(); /* vertical vibration must project out */
  }
  assert(ImuPose_AutoActive() && ImuPose_GetStatus(tick).peak_dv_mm_s == 0);
  for (unsigned i = 0; i < 34 && ImuPose_AutoActive(); ++i) {
    sample = rest;
    if (i % 6 != 0) { /* weak, intermittent .015 g launch */
      sample.accel_x += 120;
      sample.accel_y += 200;
      sample.accel_z += 90;
    }
    FastSample();
  }
  ImuPoseStatus p = ImuPose_GetStatus(tick);
  assert(p.forward_known && p.up_z_milli == -800 && p.coherence_pct >= 99);
  assert(p.peak_dv_mm_s >= 38 && !ImuPose_AutoActive());
  sample = rest;
  sample.accel_x += 480;
  sample.accel_y += 800;
  sample.accel_z += 360;
  sample.gyro_x += 786;
  sample.gyro_z -= 1048;
  ImuPose_TransformSample(&sample);
  assert(abs(sample.accel_x - 1000) <= 2 && abs(sample.accel_y) <= 2);
  assert(abs(sample.gyro_z - 1310) <= 1);
  assert(ImuPose_RefreshStillReference(&rest));
  sample = (MPU6050_RawData){.accel_x = 16384};
  assert(!ImuPose_RefreshStillReference(&sample));
  ImuPose_CalibrateForwardAuto(tick);
  sample.accel_z = 1400;
  for (unsigned i = 0; i < 6; ++i) FastSample();
  assert(ImuPose_GetStatus(tick).forward_known);
  ImuPose_TransformSample(&sample);
  assert(sample.accel_x == 1400 && sample.accel_z == 16384);
}

static void SweepMountingAngles(void)
{
  /* Independent synthetic axes, three different motor response delays.
   * Include upright, upside down, and a vertical sensor board. */
  const float rad = 0.01745329252f;
  for (int tilt = 0; tilt <= 180; tilt += 30) {
    float s = sinf(tilt * rad), c = cosf(tilt * rad);
    for (int angle = 0; angle < 360; angle += 30) {
      float a = cosf(angle * rad), b = sinf(angle * rad);
      for (unsigned delay = 0; delay <= 140; delay += 70) {
        MPU6050_RawData rest = {.accel_x = (int16_t)lroundf(16384 * s),
                                .accel_z = (int16_t)lroundf(16384 * c)};
        sample = rest;
        Still();
        ImuPose_CalibrateForwardAuto(tick);
        for (unsigned i = 0; i < delay; ++i) FastSample();
        assert(!ImuPose_GetStatus(tick).forward_known);
        for (unsigned i = 0; i < 32 && ImuPose_AutoActive(); ++i) {
          float pulse = i % 5 ? 300.0f : 0.0f;
          float noise = i % 2 ? 36.0f : -36.0f;
          sample.accel_x = (int16_t)lroundf(rest.accel_x + pulse * c * a + noise);
          sample.accel_y = (int16_t)lroundf(pulse * b - noise);
          sample.accel_z = (int16_t)lroundf(rest.accel_z - pulse * s * a + noise);
          FastSample();
        }
        assert(ImuPose_GetStatus(tick).forward_known);
        sample.accel_x = (int16_t)lroundf(rest.accel_x + 1000 * c * a);
        sample.accel_y = (int16_t)lroundf(1000 * b);
        sample.accel_z = (int16_t)lroundf(rest.accel_z - 1000 * s * a);
        ImuPose_TransformSample(&sample);
        assert(sample.accel_x >= 995 && abs(sample.accel_y) < 87); /* <5 degrees */
      }
    }
  }
}

static void TestRejectedLaunch(void)
{
  sample = (MPU6050_RawData){.accel_z = 16384};
  Still();
  ImuPose_CalibrateForwardAuto(tick);
  sample.accel_x = 12000;
  FastSample();
  for (unsigned i = 0; i < 45; ++i) {
    sample.accel_x = 0;
    FastSample();
  }
  assert(ImuPose_GetStatus(tick).peak_dv_mm_s == 0);
  for (unsigned i = 0; i < 50; ++i) {
    sample.accel_x = i % 2 ? 1400 : -1400;
    FastSample();
  }
  assert(ImuPose_AutoActive() && !ImuPose_GetStatus(tick).forward_known);
  assert(!ImuPose_GetStatus(tick).launch_detected);
  sample.gyro_z = 30 * 131;
  for (unsigned i = 0; i < 50; ++i) FastSample();
  assert(!strcmp(ImuPose_GetStatus(tick).detail, "turning"));
  assert(!ImuPose_GetStatus(tick).forward_known);
  tick += 200;
  FastSample();
  assert(!ImuPose_AutoActive() && !ImuPose_GetStatus(tick).yaw_valid);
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
  TestTiltedLaunch();
  SweepMountingAngles();
  TestRejectedLaunch();
  return 0;
}
