#undef NDEBUG
#include "avoid.h"
#include "lidar_link.h"
#include "mpu6050.h"
#include "mx1919.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static RpScan scan;
static MPU6050_RawData imu;
static uint32_t imu_time, now;
static bool scan_online, imu_online, lidar_requested;
static int16_t left, right;

const RpScan *Lidar_FreshScan(uint32_t time)
{
  (void)time;
  return scan_online ? &scan : NULL;
}

void Lidar_Request(bool start) { lidar_requested = start; }
void MX1919_SetDuty(int16_t l, int16_t r) { left = l; right = r; }
void MX1919_Stop(void) { left = right = 0; }

bool MPU6050_GetSample(uint32_t time, MPU6050_RawData *data, uint32_t *age)
{
  *data = imu;
  *age = time - imu_time;
  return imu_online;
}

static void PublishScan(void)
{
  scan.completed_ms = now;
  ++scan.frame_id;
  scan.period_ms = 100U;
}

static void Start(int16_t target)
{
  Avoid_Stop();
  MX1919_Stop();
  imu_online = scan_online = true;
  for (unsigned i = 0; i < RP_BINS; ++i) scan.distance_mm[i] = 2500;
  imu = (MPU6050_RawData){.accel_x = 120, .accel_y = -90, .accel_z = 16384, .gyro_z = 131};
  PublishScan();
  Avoid_Start(target, now);
  for (unsigned i = 0; i < 20U; ++i) {
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
    if (i < 19U) assert(left == 0 && right == 0);
  }
  assert(Avoid_IsActive());
}

static float RangeToBox(float x, float y, float heading)
{
  float dx = cosf(heading), dy = sinf(heading);
  float enter = 0.0f, exit = 2.5f;
  const float origin[] = {x, y}, direction[] = {dx, dy};
  const float lo[] = {1.6f, -.20f}, hi[] = {1.95f, .20f};
  for (unsigned i = 0; i < 2U; ++i) {
    if (fabsf(direction[i]) < 0.00001f) {
      if (origin[i] < lo[i] || origin[i] > hi[i]) return 2.5f;
      continue;
    }
    float a = (lo[i] - origin[i]) / direction[i], b = (hi[i] - origin[i]) / direction[i];
    enter = fmaxf(enter, fminf(a, b));
    exit = fminf(exit, fmaxf(a, b));
  }
  return enter <= exit ? enter : 2.5f;
}

static void CheckBoxBypass(void)
{
  Start(0);
  float x = 0.0f, y = 0.0f, yaw = 0.0f;
  const float rad = 0.01745329252f;
  bool turned = false, resumed = false;
  /* Model the existing 1% / 10 ms drive ramp and a 20 cm wheel track. */
  int actual_left = 0, actual_right = 0;
  for (unsigned i = 0; i < 500U && x < 3.0f; ++i) {
    for (unsigned j = 0; j < 5U; ++j) {
      if (actual_left != left) actual_left += actual_left < left ? 1 : -1;
      if (actual_right != right) actual_right += actual_right < right ? 1 : -1;
      float v = .006f * (actual_left + actual_right) * .5f;
      float w = .006f * ((float)actual_right - actual_left) / .20f;
      x += .01f * v * cosf(yaw + .005f * w);
      y += .01f * v * sinf(yaw + .005f * w);
      yaw += .01f * w;
      imu.gyro_z = (int16_t)(131.0f + 131.0f * w / rad);
      float c = cosf(yaw), s = sinf(yaw), gap = 1.0f;
      for (int a = -1; a <= 1; a += 2) for (int b = -1; b <= 1; b += 2) {
        float bx = (a < 0 ? 1.6f : 1.95f) - x, by = b * .20f - y;
        float dx = fmaxf(fabsf(c * bx + s * by) - .125f, 0.0f);
        float dy = fmaxf(fabsf(-s * bx + c * by) - .100f, 0.0f);
        gap = fminf(gap, hypotf(dx, dy));
        float cx = x + a * .125f * c - b * .10f * s;
        float cy = y + a * .125f * s + b * .10f * c;
        dx = fmaxf(fmaxf(1.6f - cx, cx - 1.95f), 0.0f);
        dy = fmaxf(fabsf(cy) - .20f, 0.0f);
        gap = fminf(gap, hypotf(dx, dy));
      }
      if (gap < .10f) {
        fprintf(stderr, "box clearance at step %u: x=%.3f y=%.3f yaw=%.3f duty=%d,%d\n",
                i, x, y, yaw, left, right);
        assert(gap >= .10f);
      }
    }
    now += 50U;
    imu_time = now;
    if (i % 2U == 0U) {
      for (unsigned a = 0; a < RP_BINS; ++a) {
        scan.distance_mm[a] = (uint16_t)(1000.0f * RangeToBox(x + .075f * cosf(yaw),
          y + .075f * sinf(yaw), yaw - a * rad));
      }
      PublishScan();
    }
    Avoid_Process(now);
    assert(Avoid_IsActive() && left > 0 && right > 0 && left <= 25 && right <= 25);
    if (left != right) turned = true;
    if (turned && left == 25 && right == 25 && x > 2.25f) resumed = true;
  }
  assert(x >= 3.0f && turned && resumed && fabsf(yaw) < 12.0f * rad);
}

int main(void)
{
  Avoid_Init();
  Avoid_Start(0, now);
  assert(lidar_requested && left == 0 && right == 0);
  Avoid_Stop();

  Start(0);
  assert(left == 25 && right == 25);
  scan.distance_mm[180] = 1U; /* rear blind region */
  imu.accel_x += 1638;
  imu.gyro_z += 1310;
  for (unsigned i = 0; i < 20U; ++i) {
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
  }
  AvoidStatus status = Avoid_GetStatus();
  assert(status.heading_deg == 10 && status.distance_mm >= 440 && status.distance_mm <= 520);
  for (unsigned i = 0; i < 6U; ++i) {
    now += 50U;
    imu_time = now;
    Avoid_Process(now);
  }
  assert(!Avoid_IsActive() && left == 0 && right == 0);
  assert(strcmp(Avoid_GetStatus().state, "radar_lost") == 0);

  Start(-25);
  assert(left == 25 && right == 19);
  imu_online = false;
  Avoid_Process(now);
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  Start(0);
  scan.distance_mm[0] = 145U; /* 95 mm in front of the bumper */
  PublishScan();
  Avoid_Process(now);
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  Start(0);
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  PublishScan();
  Avoid_Process(now);
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  CheckBoxBypass();
  return 0;
}
