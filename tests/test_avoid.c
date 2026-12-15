#undef NDEBUG
#include "avoid.h"
#include "imu_pose.h"
#include "lidar_link.h"
#include "mpu6050.h"
#include "mx1919.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static RpScan scan;
static MPU6050_RawData imu;
static uint32_t imu_time, now;
static bool scan_online, imu_online, lidar_requested;
static int16_t left, right, applied[2];
int16_t MX1919_GetApplied(uint8_t side) { return applied[side]; }

const RpScan *Lidar_FreshScan(uint32_t time)
{
  (void)time;
  return scan_online ? &scan : NULL;
}

void Lidar_Request(bool start) { lidar_requested = start; }
void MX1919_SetDuty(int16_t l, int16_t r) { left = l; right = r; }
void MX1919_StartDuty(int16_t l, int16_t r) { MX1919_SetDuty(l, r); }
void MX1919_Stop(void) { left = right = applied[0] = applied[1] = 0; }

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

static void StepWithScan(void)
{
  now += 50U;
  imu_time = now;
  PublishScan();
  ImuPose_Process(now);
  Avoid_Process(now);
}

static void Prepare(MPU6050_RawData initial)
{
  Avoid_Stop();
  MX1919_Stop();
  imu_online = scan_online = true;
  for (unsigned i = 0; i < RP_BINS; ++i) scan.distance_mm[i] = 2500;
  memset(scan.sampled, 0, sizeof(scan.sampled));
  imu = initial;
  StepWithScan();
  ImuPose_SetStillReference(&imu);
}

static void Start(int16_t target, int16_t goal_x)
{
  Prepare((MPU6050_RawData){.accel_z = 16384, .gyro_z = 131});
  ImuPose_CalibrateForwardAuto(now);
  imu.accel_x = 1400;
  for (unsigned i = 0; i < 3U; ++i) StepWithScan();
  imu.accel_x = 120;
  imu.accel_y = -90;
  if (goal_x != 0) Avoid_Goto(goal_x, 0, now);
  else Avoid_Start(target, now);
  for (unsigned i = 0; i < 21U; ++i) {
    StepWithScan();
    if (i < 20U) assert(left == 0 && right == 0);
  }
  assert(Avoid_IsActive());
}

static void CheckAutoAlignment(void)
{
  const MPU6050_RawData rotated = {.accel_y = 100, .accel_z = -16384, .gyro_x = 750};
  Prepare(rotated);
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21U; ++i) {
    StepWithScan();
    if (i < 20U) assert(left == 0 && right == 0);
  }
  assert(strcmp(Avoid_GetStatus().state, "aligning") == 0 && left == 40 && right == 40);
  applied[0] = applied[1] = 10;
  imu.accel_y = -700;
  for (unsigned i = 0; i < 3U; ++i) StepWithScan();
  AvoidStatus status = Avoid_GetStatus();
  assert(strcmp(status.state, "driving") == 0 && strcmp(status.mode, "imu") == 0);
  assert(status.x_mm > 0 && status.y_mm == 0 && left == 35 && right == 35);

  Prepare(rotated);
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21U; ++i) StepWithScan();
  applied[0] = applied[1] = 40;
  for (unsigned i = 0; i < 36U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "align_failed") == 0 && left == 0 && right == 0);
  assert(!strcmp(ImuPose_GetStatus(now).detail, "wait_push"));

  Prepare(rotated);
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 46U; ++i) StepWithScan();
  status = Avoid_GetStatus();
  assert(strcmp(status.state, "driving") == 0 && strcmp(status.mode, "radar") == 0);
  assert(left == 35 && right == 35);
  imu_online = false;
  StepWithScan();
  assert(left == 35 && right == 35);
  scan_online = false;
  Avoid_Process(now);
  assert(strcmp(Avoid_GetStatus().state, "radar_lost") == 0 && left == 0 && right == 0);

  Prepare(rotated);
  scan.distance_mm[0] = 145;
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 20U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "blocked") == 0 && left == 0 && right == 0);

  Prepare(rotated);
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 21U; ++i) StepWithScan();
  assert(left == 40 && right == 40);
  scan_online = false;
  Avoid_Process(now);
  assert(strcmp(Avoid_GetStatus().state, "radar_lost") == 0 && left == 0 && right == 0);
  assert(!ImuPose_IsCalibrating());

  Prepare(rotated);
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 21U; ++i) StepWithScan();
  assert(left == 40 && right == 40);
  scan.distance_mm[0] = 300U;
  StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "aligning"));
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "driving") == 0 && strcmp(Avoid_GetStatus().mode, "radar") == 0);
  assert((left == 0 && right == 100) || (left == 100 && right == 0));
}

static void CheckGotoLaunch(void)
{
  const MPU6050_RawData rest = {.accel_z = -16384};
  Prepare(rest);
  Avoid_Goto(2000, 500, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  assert(left == 40 && right == 40);
  applied[0] = applied[1] = 40;
  /* Even though no two strong samples are consecutive, the pulse is coherent. */
  for (unsigned i = 0; i < 5; ++i) {
    imu.accel_y = i % 2 ? 0 : 500;
    StepWithScan();
  }
  assert(!strcmp(Avoid_GetStatus().mode, "imu") && left == 0 && right == 100);
  assert(Avoid_GetStatus().remaining_mm < 2062U);

  Prepare(rest);
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  applied[0] = applied[1] = 40;
  for (unsigned i = 0; i < 35; ++i) {
    imu.accel_y = i < 4 ? 190 : 0;
    StepWithScan();
    assert(left == 40 && right == 40);
  }
  StepWithScan();
  assert(!strcmp(Avoid_GetStatus().mode, "imu_weak") && left == 35 && right == 35);
  assert(Avoid_GetStatus().speed_mm_s == 23 && Avoid_GetStatus().distance_mm < 45U);
  assert(!ImuPose_GetStatus(now).forward_known && !ImuPose_IsCalibrating());
  assert(!strcmp(ImuPose_GetStatus(now).detail, "weak_push"));
  imu.gyro_z = -1310;
  for (unsigned i = 0; i < 10; ++i) StepWithScan();
  assert(Avoid_GetStatus().heading_deg == 5);
  imu_online = false;
  StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "imu_lost") && !left && !right);

  Prepare(rest);
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  applied[0] = applied[1] = 40;
  for (unsigned i = 0; i < 26; ++i) StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "aligning"));
  imu.accel_y = 600;
  for (unsigned i = 0; i < 3; ++i) StepWithScan();
  assert(!strcmp(Avoid_GetStatus().mode, "imu") && left == 35 && right == 35);

  Prepare(rest);
  Avoid_Goto(200, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  applied[0] = applied[1] = 40;
  for (unsigned i = 0; i < 7; ++i) StepWithScan();
  assert(Avoid_GetStatus().distance_mm == 0 && !strcmp(Avoid_GetStatus().state, "aligning"));
  for (unsigned i = 7; i < 36; ++i) StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "align_failed") && !left && !right);

  Prepare(rest);
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  scan.distance_mm[0] = 140;
  StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "blocked") && !left && !right);
  assert(!ImuPose_IsCalibrating());
}

static void CheckForwardSector(void)
{
  Prepare((MPU6050_RawData){.accel_z = 16384});
  for (unsigned bearing = 61U; bearing < 300U; ++bearing) scan.distance_mm[bearing] = 45U;
  scan.distance_mm[0] = 1000U;
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 21U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "aligning") == 0 && left == 40 && right == 40);

  imu.accel_x = 800;
  for (unsigned i = 0; i < 3U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "driving") == 0 && left == 35 && right == 35);

  scan.distance_mm[0] = 810U;
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "driving") == 0 && left == 35 && right == 35);

  scan.distance_mm[0] = 145U;
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "blocked") == 0 && left == 0 && right == 0);
}

static void CheckAngularBypass(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    Start(0, 3000);
    /* Both lateral blind spots, including the first bin outside the sector. */
    for (unsigned a = 61; a < 300; ++a) scan.distance_mm[a] = 45U;
    for (int a = -10; a <= 14; ++a) scan.distance_mm[(360 + sign * a) % 360] = 800U;
    StepWithScan();
    assert(Avoid_GetDecision().span_deg == 24U && left == 35 && right == 35);
    scan.distance_mm[(360 + sign * 15) % 360] = 800U;
    StepWithScan();
    AvoidDecision d = Avoid_GetDecision();
    assert(d.span_deg == 25U && d.center_deg == (sign > 0 ? 2 : -3));
    assert(d.paths[AVOID_STRAIGHT].clearance == AVOID_CLEAR);
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));
    /* A clipped contour can shrink below 25 while still in the corridor. */
    scan.distance_mm[(360 + sign * 15) % 360] = 2500U;
    StepWithScan();
    assert(Avoid_GetDecision().span_deg == 24U);
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));
    for (int a = -10; a <= 15; ++a) scan.distance_mm[(360 + sign * a) % 360] = 2500U;
    StepWithScan();
    d = Avoid_GetDecision();
    assert(d.rejoin_path != AVOID_PATH_COUNT && d.rejoin.clearance == AVOID_CLEAR);
    assert(left == 35 && right == 35);
    /* A temporarily invisible obstacle should not cause a turn back, even
     * when the IMU reports a large heading error toward the original goal. */
    imu.gyro_z = (int16_t)(131 + sign * 13100);
    for (unsigned n = 0; n < 10; ++n) {
      StepWithScan();
      assert(left == 35 && right == 35);
    }
    scan.distance_mm[sign > 0 ? 60 : 300] = 45U;
    StepWithScan();
    assert(Avoid_IsActive() && !strcmp(Avoid_GetStatus().state, "blocked") && left == 0 && right == 0);
  }
  Start(0, 0);
  for (int a = -15; a <= 15; ++a)
    scan.distance_mm[(360 + a) % 360] = a < 0 ? 600U : 900U;
  StepWithScan();
  assert(Avoid_GetDecision().span_deg < 18U && left == 35 && right == 35);
}

static void CheckBlockedRecovery(void)
{
  Start(0, 3000);
  scan.distance_mm[0] = 145U;
  for (unsigned n = 0; n < 200; ++n) {
    StepWithScan();
    assert(Avoid_IsActive() && !strcmp(Avoid_GetStatus().state, "blocked"));
    assert(left == 0 && right == 0);
  }
  scan.distance_mm[0] = 2500U;
  StepWithScan();
  Avoid_Process(now); /* repeated frame */
  assert(left == 0 && right == 0);
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  StepWithScan();
  assert(Avoid_IsActive() && left == 0 && right == 0);
  for (unsigned a = 0; a < RP_BINS; ++a) scan.distance_mm[a] = 2500U;
  StepWithScan();
  assert(left == 0 && right == 0);
  scan.distance_mm[0] = scan.distance_mm[1] = 300U; /* turning possible, straight still blocked */
  StepWithScan();
  scan.distance_mm[0] = scan.distance_mm[1] = 2500U;
  StepWithScan();
  assert(left == 0 && right == 0);
  StepWithScan();
  assert(left == 35 && right == 35 && Avoid_GetStatus().goal_x_mm == 3000);
  scan.distance_mm[0] = 145U;
  StepWithScan();
  Avoid_Stop();
  scan.distance_mm[0] = 2500U;
  for (unsigned i = 0; i < 5; ++i) StepWithScan();
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  Start(0, 0);
  scan.distance_mm[0] = 145U;
  StepWithScan();
  scan_online = false;
  StepWithScan();
  assert(!Avoid_IsActive() && !strcmp(Avoid_GetStatus().state, "radar_lost"));

  Start(0, 3000);
  scan.distance_mm[0] = 145U;
  StepWithScan();
  imu_online = false;
  StepWithScan();
  assert(!Avoid_IsActive() && !strcmp(Avoid_GetStatus().state, "imu_lost"));
  assert(left == 0 && right == 0);
}

static void CheckBlockedDetour(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    Start(0, 3000);
    scan.distance_mm[0] = 145U;
    StepWithScan();
    assert(!strcmp(Avoid_GetStatus().state, "blocked") && !left && !right);

    /* At +/-60 degrees a 160 mm echo excludes only the turn toward it. */
    scan.distance_mm[0] = 300U;
    unsigned side = sign > 0 ? 60 : 300, other = 360 - side;
    scan.distance_mm[side] = scan.distance_mm[other] = 160U;
    for (int n = 0; n < 4; ++n) StepWithScan();
    assert(!strcmp(Avoid_GetStatus().state, "blocked") && !left && !right);
    scan.distance_mm[side] = 2500U;
    StepWithScan();
    scan.distance_mm[side] = 160U;
    scan.distance_mm[other] = 2500U;
    StepWithScan(); /* switching sides restarts confirmation */
    Avoid_Process(now);
    assert(!left && !right && !strcmp(Avoid_GetStatus().state, "blocked"));
    StepWithScan();
    AvoidDecision d = Avoid_GetDecision();
    assert(!strcmp(d.state, "driving") && Avoid_GetStatus().goal_x_mm == 3000);
    assert(d.paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE);
    assert(d.paths[sign > 0 ? AVOID_RIGHT : AVOID_LEFT].clearance == AVOID_OBSTACLE);
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));

    /* Both arcs open, but the obstacle still exceeds the angular threshold. */
    Start(0, 0);
    scan.distance_mm[0] = 145U;
    StepWithScan();
    for (int a = -10; a <= 22; ++a) scan.distance_mm[(360 + sign * a) % 360] = 300U;
    StepWithScan();
    assert(!left && !right);
    StepWithScan();
    d = Avoid_GetDecision();
    assert(d.span_deg >= 30U && d.paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE);
    assert(d.paths[AVOID_LEFT].clearance == AVOID_CLEAR && d.paths[AVOID_RIGHT].clearance == AVOID_CLEAR);
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));
  }
}

static void CheckFarReturns(void)
{
  Start(0, 0);
  /* Previously a distant panel in front of a 2.5 m background caused a right turn. */
  for (int a = -10; a <= 25; ++a) scan.distance_mm[(360 + a) % 360] = 2000U;
  StepWithScan();
  assert(Avoid_GetDecision().span_deg == 0 && left == 35 && right == 35);
  for (int a = -60; a <= 60; ++a)
    scan.distance_mm[(360 + a) % 360] = (uint16_t)(2000.0f / cosf(a * 0.01745329252f));
  StepWithScan();
  assert(Avoid_GetDecision().span_deg == 0 && left == 35 && right == 35);
  for (int a = -25; a <= 10; ++a) scan.distance_mm[(360 + a) % 360] = 1001U;
  StepWithScan();
  assert(Avoid_GetDecision().span_deg == 0 && left == 35 && right == 35);
  for (int a = -25; a <= 10; ++a) scan.distance_mm[(360 + a) % 360] = 1000U;
  StepWithScan();
  assert(!strcmp(Avoid_GetDecision().reason, "span") && left == 100 && right == 0);
  assert(Avoid_GetDecision().left_deg == 25U && Avoid_GetDecision().right_deg == 10U);
  for (int a = -25; a <= 10; ++a) scan.distance_mm[(360 + a) % 360] = 1200U;
  StepWithScan();
  AvoidDecision d = Avoid_GetDecision();
  assert(!d.span_deg && !d.left_deg && !d.right_deg && !d.edge_near);
  assert(left == 35 && right == 35 && scan.distance_mm[0] == 1200U);
  assert(d.paths[AVOID_STRAIGHT].evidence == AVOID_OUT_OF_RANGE);
  for (int a = -25; a <= 10; ++a) scan.distance_mm[(360 + a) % 360] = 950U;
  StepWithScan();
  assert(Avoid_GetDecision().span_deg == 35U && left == 100 && right == 0);

  Start(0, 3000);
  imu.gyro_z = 131 + 131 * 50;
  for (unsigned n = 0; n < 5; ++n) StepWithScan();
  imu.gyro_z = 131;
  StepWithScan();
  assert(!strcmp(Avoid_GetDecision().reason, "goal") && left == 100 && right == 0);
  Start(-25, 0);
  assert(!strcmp(Avoid_GetDecision().reason, "heading") && left == 100 && right == 0);
}

static void SetPanel(int first, int last, unsigned distance)
{
  for (int a = -60; a <= 60; ++a)
    scan.distance_mm[(360 + a) % 360] = a >= first && a <= last ? distance : 2500U;
}

static void CheckHeldDirection(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    Start(0, 0);
    SetPanel(-15 + 4 * sign, 15 + 4 * sign, 708);
    StepWithScan();
    int l = left, r = right;
    assert(l == (sign > 0 ? 0 : 100) && r == (sign > 0 ? 100 : 0));
    SetPanel(-15 - 4 * sign, 15 - 4 * sign, 650);
    for (unsigned i = 1; i <= 3; ++i) {
      StepWithScan();
      Avoid_Process(now);
      assert(left == l && right == r && Avoid_GetDecision().switch_votes == i);
    }
    SetPanel(-15, 15, 600);
    StepWithScan();
    assert(left == l && right == r && Avoid_GetDecision().switch_votes == 0);
    SetPanel(-15 - 4 * sign, 15 - 4 * sign, 600);
    for (unsigned i = 1; i <= 3; ++i) {
      StepWithScan();
      assert(left == l && right == r);
    }
    StepWithScan();
    assert(left == r && right == l && Avoid_GetDecision().switch_votes == 4);
  }
  Start(0, 0);
  SetPanel(-13, 17, 708);
  StepWithScan();
  assert(left == 0 && right == 100);
  SetPanel(-22, 8, 600);
  StepWithScan();
  assert(Avoid_GetDecision().switch_votes == 1);
  ++scan.frame_id;
  StepWithScan();
  assert(Avoid_GetDecision().switch_votes == 1 && left == 0 && right == 100);

  /* Reconstruct the key bearings from recorded frames 25, 30, 31. */
  Start(0, 0);
  SetPanel(-16, 14, 403);
  StepWithScan();
  assert(left == 100 && !right);
  applied[0] = 100;
  SetPanel(-35, 14, 260);
  scan.distance_mm[330] = 241;
  StepWithScan();
  assert(Avoid_GetDecision().paths[AVOID_RIGHT].clearance == AVOID_CLEAR);
  assert(left == 100 && !right);
  scan.distance_mm[0] = 145;
  StepWithScan();
  assert(Avoid_GetDecision().paths[AVOID_RIGHT].clearance == AVOID_OBSTACLE);
  assert(!left && !right && !applied[0] && !strcmp(Avoid_GetStatus().state, "blocked"));
}

static void CheckStartupDirection(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    for (int scenario = 0; scenario < 5; ++scenario) {
      Start(0, 2000);
      assert(left == 40 && right == 40);
      Avoid_Stop();
      Avoid_Goto(2000, 0, now);
      if (scenario == 1) scan.distance_mm[(360 + sign * 47) % 360] = 300;
      if (scenario == 2) {
        for (int a = 6; a <= 36; ++a) scan.distance_mm[(360 + sign * a) % 360] = 950;
      }
      if (scenario == 3) scan.distance_mm[(360 + sign * 8) % 360] = 300;
      if (scenario == 4) {
        for (int a = 13; a <= 43; ++a) scan.distance_mm[(360 + sign * a) % 360] = 950;
      }
      for (unsigned i = 0; i < 21; ++i) StepWithScan();
      if (scenario == 1 || scenario == 3) StepWithScan();
      if (scenario == 0 || scenario == 4) assert(left == 40 && right == 40);
      else if (scenario == 1) assert(left == 35 && right == 35);
      else {
        assert(left == (sign < 0 ? 100 : 0) && right == (sign < 0 ? 0 : 100));
        assert(!strcmp(Avoid_GetDecision().reason, scenario == 3 ? "blocked" : "span"));
      }
    }
  }
}

static void CheckEchoSupport(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    unsigned a = (360 + sign) % 360;
    unsigned b = (360 - 2 * sign) % 360;
    unsigned c = (360 - 3 * sign) % 360;
    Start(0, 0);
    scan.distance_mm[a] = 300;
    scan.distance_mm[c] = 300; /* four degrees apart */
    StepWithScan();
    assert(left == 35 && right == 35 && scan.distance_mm[a] == 300);
    assert(!Avoid_GetDecision().left_deg && !Avoid_GetDecision().right_deg);
    Start(0, 0);
    scan.distance_mm[a] = 300;
    scan.distance_mm[b] = 401; /* outside distance tolerance */
    StepWithScan();
    assert(left == 35 && right == 35);
    Start(0, 0);
    scan.distance_mm[a] = 300;
    scan.distance_mm[b] = 400; /* three degrees across zero */
    StepWithScan();
    assert(left != right);

    Start(0, 0);
    scan.distance_mm[a] = 300;
    StepWithScan();
    Avoid_Process(now);
    assert(left == 35 && right == 35);
    scan.distance_mm[a] = 2500;
    scan.distance_mm[b] = 300;
    StepWithScan();
    assert(left != right);
    Start(0, 0);
    scan.distance_mm[a] = 300;
    StepWithScan();
    ++scan.frame_id; /* missing scan breaks confirmation */
    StepWithScan();
    assert(left == 35 && right == 35);
    StepWithScan();
    assert(left != right);
  }
  Start(0, 0);
  scan.distance_mm[60] = scan.distance_mm[61] = 300;
  StepWithScan();
  assert(!Avoid_GetDecision().right_deg);
  Start(0, 0);
  scan.distance_mm[313] = 300;
  StepWithScan();
  assert(left == 35 && right == 35);
  scan.distance_mm[313] = 2500;
  StepWithScan();
  assert(left == 35 && right == 35);
  scan.distance_mm[0] = 250;
  StepWithScan();
  assert(Avoid_GetDecision().paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE);
}

static void CheckTurnEdges(void)
{
  for (int sign = -1; sign <= 1; sign += 2) {
    Start(0, 3000);
    /* The main cluster favors turning toward sign, but that side contains
     * a second, larger obstacle. Count both before committing to the turn. */
    for (int a = -20; a <= 10; ++a) scan.distance_mm[(360 + sign * a) % 360] = 750U;
    for (int a = 32; a <= 55; ++a) scan.distance_mm[(360 + sign * a) % 360] = 900U;
    StepWithScan();
    AvoidDecision d = Avoid_GetDecision();
    assert(d.left_deg == (sign > 0 ? 20 : 34) && d.right_deg == (sign > 0 ? 34 : 20));
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));

    for (unsigned a = 0; a < RP_BINS; ++a) scan.distance_mm[a] = 2500U;
    /* Only a narrow fragment is left on the outside of the turn. */
    for (int a = 10; a <= 14; ++a) scan.distance_mm[(360 + sign * a) % 360] = 685U;
    StepWithScan();
    d = Avoid_GetDecision();
    assert(d.paths[AVOID_STRAIGHT].clearance == AVOID_CLEAR && d.edge_near);
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));
    for (int a = 10; a <= 14; ++a) scan.distance_mm[(360 + sign * a) % 360] = 697U;
    StepWithScan();
    assert(!Avoid_GetDecision().edge_near && left == 35 && right == 35);

    Start(0, 0);
    scan.distance_mm[(360 + sign * 8) % 360] = 300U;
    StepWithScan();
    assert(left == 35 && right == 35);
    StepWithScan();
    assert(left == (sign > 0 ? 0 : 100) && right == (sign > 0 ? 100 : 0));
    scan.distance_mm[(360 + sign * 8) % 360] = 2500U;
    scan.distance_mm[(360 + sign * 30) % 360] = 238U;
    scan.distance_mm[(360 + sign * 31) % 360] = 238U;
    StepWithScan();
    assert(Avoid_GetDecision().edge_near && left != right);
    /* At 30 degrees, 238 and 244 mm project to 119 and 122 mm. */
    assert(Avoid_GetDecision().paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE);
    scan.distance_mm[(360 + sign * 30) % 360] = 244U;
    scan.distance_mm[(360 + sign * 31) % 360] = 244U;
    StepWithScan();
    assert(!Avoid_GetDecision().edge_near && left == 35 && right == 35);
    scan.distance_mm[0] = 140U;
    StepWithScan();
    assert(!strcmp(Avoid_GetStatus().state, "blocked") && !left && !right);
  }
}

static void CheckNearObstacleTurns(void)
{
  Start(0, 0);
  scan.distance_mm[0] = 320U;
  StepWithScan();
  assert(left == 35 && right == 35);

  scan.distance_mm[8] = 300U;
  StepWithScan();
  assert(left == 35 && right == 35);
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "driving") == 0);
  assert((left == 0 && right == 100) || (left == 100 && right == 0));
  AvoidDecision report = Avoid_GetDecision();
  assert(report.has_frame && !report.combined && report.frame_id == scan.frame_id);
  assert(strcmp(report.action, left == 0 ? "left" : "right") == 0);
  AvoidPathReport straight = report.paths[AVOID_STRAIGHT];
  assert(straight.clearance == AVOID_OBSTACLE && straight.evidence == AVOID_ECHO);
  assert(straight.bearing_deg == 8 && straight.range_mm == 300U && straight.limit_mm >= 300U);
  assert(report.paths[left == 0 ? AVOID_LEFT : AVOID_RIGHT].clearance == AVOID_CLEAR);

  scan.distance_mm[8] = 2500U;
  StepWithScan();
  assert(left != right); /* central return at 320 mm still in the path */
  scan.distance_mm[0] = 2500U;
  StepWithScan();
  assert(left == 35 && right == 35);
}

static void CheckGapLimit(void)
{
  for (unsigned sampled = 0; sampled <= 1; ++sampled) {
    for (int count = 4; count <= 5; ++count) {
      Start(0, 2000);
      for (int a = -20; a <= 20; ++a) scan.distance_mm[(360 + a) % 360] = 600U;
      for (int a = -2; a < count - 2; ++a) {
        scan.distance_mm[(360 + a) % 360] = 0;
        scan.sampled[(360 + a) % 360] = sampled;
      }
      StepWithScan();
      AvoidDecision d = Avoid_GetDecision();
      if (count == 4) {
        assert(d.span_deg == 40 && left != right && !strcmp(d.reason, "span"));
      } else {
        assert(d.span_deg < 18);
        if (!sampled) assert(!strcmp(d.state, "scan_unknown") && !left && !right);
      }
    }
  }
  Start(0, 2000);
  for (int a = -15; a <= 15; ++a) scan.distance_mm[(360 + a) % 360] = 600U;
  scan.distance_mm[0] = 1500U; /* a real distant return is not a dropout */
  StepWithScan();
  assert(Avoid_GetDecision().span_deg < 18 && left == 35 && right == 35);
}

static void CheckStraightOdometer(void)
{
  Start(0, 2000);
  for (unsigned i = 0; i < 100; ++i) {
    applied[0] = applied[1] = 100;
    imu.accel_x = (int16_t)(120 + (i % 2 ? 46 : -46));
    StepWithScan();
  }
  assert(!strcmp(Avoid_GetStatus().state, "no_progress"));
  assert(Avoid_GetStatus().distance_mm == 0 && Avoid_GetStatus().remaining_mm == 2000);

  Start(0, 2000);
  unsigned ticks = 0;
  while (Avoid_IsActive() && ticks < 160U) {
    assert(left == (ticks ? 35 : 40) && right == left);
    ++ticks;
    /* Six samples of 1 m/s^2, then coast at 0.30 m/s. No motor feedback. */
    imu.accel_x = ticks <= 6 ? 120 + 1671 : 120;
    StepWithScan();
  }
  AvoidStatus result = Avoid_GetStatus();
  assert(!strcmp(result.state, "arrived") && !left && !right);
  assert(ticks >= 128 && ticks <= 130 && result.x_mm >= 1880 && result.x_mm < 1900);
}

static void CheckInertialTravel(void)
{
  /* Vertical board. Sensor Z points forward. X is up, Y is lateral. */
  Prepare((MPU6050_RawData){.accel_x = 16384});
  Avoid_Goto(3000, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  assert(Avoid_NeedsFastImu());
  for (unsigned t = 0; t < 1400U; ) {
    unsigned dt = t % 40U == 0 ? 10U : 30U;
    imu.accel_z = t < 200 ? 1671 : (t >= 1000 && t < 1200 ? -1671 : 0);
    imu.accel_x = (int16_t)(16384 + (t % 40U == 0 ? 310 : -310));
    if (t >= 200) imu.accel_y = 700;
    applied[0] = applied[1] = (int16_t)(t % 40U ? 0 : 100);
    t += dt;
    now += dt;
    imu_time = now;
    if (t % 80U == 0) PublishScan();
    ImuPose_Process(now);
    Avoid_Process(now);
    AvoidStatus s = Avoid_GetStatus();
    Avoid_Process(now);
    assert(Avoid_GetStatus().distance_mm == s.distance_mm);
    if (t == 200) assert(s.speed_mm_s == 200 && abs(s.x_mm - 20) <= 1);
    if (t == 1000) assert(s.speed_mm_s == 200 && abs(s.x_mm - 180) <= 1);
  }
  AvoidStatus s = Avoid_GetStatus();
  assert(!strcmp(s.odometry, "imu") && s.speed_mm_s == 0);
  assert(abs(s.x_mm - 200) <= 1 && !s.y_mm && s.remaining_mm == 2800);
  scan.distance_mm[0] = 145;
  StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state, "blocked") && !Avoid_NeedsFastImu());
  scan.distance_mm[0] = 2500;
  for (unsigned n = 0; n < 8; ++n) StepWithScan();
  assert(Avoid_GetStatus().distance_mm == s.distance_mm);
}

static void CheckGotoRejoinGates(int side)
{
  /* Mirror a 3 m goal run. Positive side means left bypass, right return. */
  AvoidPath back = side > 0 ? AVOID_RIGHT : AVOID_LEFT;
  Start(0, 3000);
  imu.accel_x = 120 + 1671;
  for (unsigned i = 0; i < 6; ++i) StepWithScan();
  imu.accel_x = 120;
  for (int a = -10; a <= 20; ++a) scan.distance_mm[(360 + side * a) % 360] = 800;
  StepWithScan();
  assert(right - left == side * 100);
  imu.gyro_z = (int16_t)(131 + side * 60 * 131);
  for (unsigned i = 0; i < 10; ++i) StepWithScan();
  imu.gyro_z = 131;
  for (unsigned a = 0; a < RP_BINS; ++a) scan.distance_mm[a] = 2500;
  for (int a = 40; a <= 45; ++a) scan.distance_mm[(360 + side * a) % 360] = 800;
  StepWithScan();
  assert(!strcmp(Avoid_GetDecision().reason, "pass_time"));
  for (unsigned i = 0; i < 8; ++i) StepWithScan();
  assert(!strcmp(Avoid_GetDecision().reason, "pass_distance"));
  assert(Avoid_GetDecision().pass_mm >= 119 && Avoid_GetDecision().pass_mm <= 121);
  for (unsigned i = 8; i < 23; ++i) {
    StepWithScan();
    assert(left == 35 && right == 35);
  }
  StepWithScan();
  AvoidDecision d = Avoid_GetDecision();
  assert(d.rejoin_path == back && d.rejoin.clearance == AVOID_CLEAR);
  assert(d.paths[back].clearance == AVOID_CLEAR && d.span_deg == 5);
  assert(!strcmp(d.reason, "goal") && left - right == side * 100);
  assert(d.pass_mm >= 359 && d.pass_mm <= 361);
  assert(Avoid_GetStatus().heading_deg == side * 30 && Avoid_GetStatus().target_deg * side < 0);
  /* A new obstacle enters the long arc while the short turn is still clear. */
  for (int a = 40; a <= 45; ++a) scan.distance_mm[(360 + side * a) % 360] = 300;
  StepWithScan();
  d = Avoid_GetDecision();
  assert(d.paths[back].clearance == AVOID_CLEAR && d.rejoin.clearance == AVOID_OBSTACLE);
  assert(!strcmp(d.reason, "rejoin_unsafe") && left == 35 && right == 35);
  for (int a = 40; a <= 45; ++a) scan.distance_mm[(360 + side * a) % 360] = 800;
  for (int a = 54; a <= 59; ++a) scan.distance_mm[(360 + side * a) % 360] = 0;
  for (unsigned i = 0; i < 10; ++i) StepWithScan();
  d = Avoid_GetDecision();
  assert(d.rejoin.clearance == AVOID_UNKNOWN && !strcmp(d.reason, "rejoin_unsafe"));
  assert(left == 35 && right == 35);
  for (int a = 54; a <= 59; ++a) scan.distance_mm[(360 + side * a) % 360] = 2500;
  StepWithScan();
  assert(left - right == side * 100);
  /* This gap also affects the forward corridor. Never turn into it. */
  for (int a = 40; a <= 45; ++a) scan.distance_mm[(360 + side * a) % 360] = 0;
  StepWithScan();
  d = Avoid_GetDecision();
  assert(d.paths[AVOID_STRAIGHT].clearance == AVOID_UNKNOWN && d.paths[back].clearance == AVOID_UNKNOWN);
  assert((left - right) * side <= 0);
}

static void CheckAlignmentSteering(void)
{
  Prepare((MPU6050_RawData){.accel_z = 16384});
  Avoid_Goto(2000, 0, now);
  for (unsigned i = 0; i < 21; ++i) StepWithScan();
  imu.gyro_z = 9 * 131;
  for (unsigned i = 0; i < 16; ++i) StepWithScan();
  imu.accel_x = 1000;
  for (unsigned i = 0; i < 3; ++i) StepWithScan();
  assert(Avoid_GetStatus().heading_deg == 8 && left == 35 && right == 35);
  for (unsigned i = 0; i < 8; ++i) StepWithScan();
  assert(!strcmp(Avoid_GetDecision().reason, "goal") && left == 100 && right == 0);
}

static void CheckMissingStart(void)
{
  Prepare((MPU6050_RawData){.accel_z = 16384});
  for (unsigned angle = 20U; angle <= 24U; ++angle) scan.distance_mm[angle] = 0U;
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 20U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "wait_clear") == 0);

  for (unsigned angle = 20U; angle <= 24U; ++angle) scan.distance_mm[angle] = 2500U;
  StepWithScan();
  Avoid_Process(now); /* a duplicate scan cannot confirm startup */
  assert(left == 0 && right == 0);

  for (unsigned angle = 20U; angle <= 24U; ++angle) scan.distance_mm[angle] = 0U;
  StepWithScan();
  assert(left == 0 && right == 0); /* newest scan still has a gap */
  for (unsigned angle = 20U; angle <= 24U; ++angle) scan.distance_mm[angle] = 2500U;
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "aligning") == 0 && left == 40 && right == 40);
  assert(Avoid_GetStatus().scan_period_ms == 100U);

  Prepare((MPU6050_RawData){.accel_z = 16384});
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 20U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "wait_clear") == 0);
  scan.distance_mm[0] = 145U;
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "blocked") == 0 && left == 0 && right == 0);

  Prepare((MPU6050_RawData){.accel_z = 16384});
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 60U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "scan_unknown") == 0 && left == 0 && right == 0);
  AvoidDecision report = Avoid_GetDecision();
  assert(report.has_frame && strcmp(report.action, "stop") == 0);
  assert(report.paths[AVOID_STRAIGHT].clearance == AVOID_UNKNOWN);
  assert(report.paths[AVOID_STRAIGHT].evidence == AVOID_GAP);
}

static void CheckScannedWithoutReturns(void)
{
  Prepare((MPU6050_RawData){.accel_z = 16384});
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  for (unsigned bearing = 0U; bearing < RP_BINS; ++bearing) {
    if (bearing <= 60U || bearing >= 300U) scan.sampled[bearing] = 1U;
  }
  Avoid_Start(0, now);
  for (unsigned i = 0; i < 20U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "wait_clear") == 0 && left == 0 && right == 0);
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "aligning") == 0 && left == 40 && right == 40);
  imu.accel_x = 800;
  for (unsigned i = 0; i < 3U; ++i) StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "driving") == 0 && left == 35 && right == 35);

  AvoidDecision report = Avoid_GetDecision();
  AvoidPathReport straight = report.paths[AVOID_STRAIGHT];
  assert(straight.clearance == AVOID_CLEAR && straight.evidence == AVOID_NO_RETURN);
  assert(straight.range_mm == 1000U && straight.limit_mm < 1000U);

  scan.distance_mm[0] = 145U;
  StepWithScan();
  assert(strcmp(Avoid_GetStatus().state, "blocked") == 0 && left == 0 && right == 0);
}

static float box_half_width = .20f;

static float RangeToBox(float x, float y, float heading)
{
  float dx = cosf(heading), dy = sinf(heading);
  float enter = 0.0f, exit = 2.5f;
  const float origin[] = {x, y}, direction[] = {dx, dy};
  const float lo[] = {1.6f, -box_half_width}, hi[] = {1.95f, box_half_width};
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

static void CheckBoxBypass(bool fixed_goal)
{
  Start(0, fixed_goal ? 3000 : 0);
  float x = 0.0f, y = 0.0f, yaw = 0.0f;
  const float rad = 0.01745329252f;
  bool turned = false, resumed = false;
  unsigned first_straight = 0, first_return = 0;
  int initial_turn = 0;
  /* Model the original 1% per 10 ms ramp with a 20 cm wheel track. */
  float prev_speed = 0.0f, v = 0.0f;
  for (unsigned i = 0; i < 520U && Avoid_IsActive() && (fixed_goal || x < 3.0f); ++i) {
    for (unsigned j = 0; j < 5U; ++j) {
      int actual_left = applied[0], actual_right = applied[1];
      if (left == 0) actual_left = 0;
      else if (actual_left != left) actual_left += actual_left < left ? 1 : -1;
      if (right == 0) actual_right = 0;
      else if (actual_right != right) actual_right += actual_right < right ? 1 : -1;
      applied[0] = actual_left;
      applied[1] = actual_right;
      v = (.30f / 35) * (actual_left + actual_right) * .5f;
      float w = (.30f / 35) * ((float)actual_right - actual_left) / .20f;
      x += .01f * v * cosf(yaw + .005f * w);
      y += .01f * v * sinf(yaw + .005f * w);
      yaw += .01f * w;
      imu.gyro_z = (int16_t)(131.0f + 131.0f * w / rad);
      float c = cosf(yaw), s = sinf(yaw), gap = 1.0f;
      for (int a = -1; a <= 1; a += 2) for (int b = -1; b <= 1; b += 2) {
        float bx = (a < 0 ? 1.6f : 1.95f) - x, by = b * box_half_width - y;
        float dx = fmaxf(fabsf(c * bx + s * by) - .125f, 0.0f);
        float dy = fmaxf(fabsf(-s * bx + c * by) - .100f, 0.0f);
        gap = fminf(gap, hypotf(dx, dy));
        float cx = x + a * .125f * c - b * .10f * s;
        float cy = y + a * .125f * s + b * .10f * c;
        dx = fmaxf(fmaxf(1.6f - cx, cx - 1.95f), 0.0f);
        dy = fmaxf(fabsf(cy) - box_half_width, 0.0f);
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
    imu.accel_x = (int16_t)(120L + lroundf((v - prev_speed) / .05f * 16384.0f / 9.80665f));
    prev_speed = v;
    if (i % 2U == 0U) {
      for (unsigned a = 0; a < RP_BINS; ++a) {
        scan.distance_mm[a] = (uint16_t)(1000.0f * RangeToBox(x + .075f * cosf(yaw),
          y + .075f * sinf(yaw), yaw - a * rad));
      }
      PublishScan();
    }
    Avoid_Process(now);
    if (Avoid_IsActive()) assert((left == 35 && right == 35) || (left == 0 && right == 100) || (left == 100 && right == 0));
    if (left != right && !turned) initial_turn = left - right;
    if (left != right) turned = true;
    if (turned && !first_straight && left == 35 && right == 35) first_straight = i;
    if (turned && !first_return && (left - right) * initial_turn < 0) {
      first_return = i;
      assert(first_straight && first_return - first_straight >= 6U);
    }
    if (turned && left == 35 && right == 35 && x > 2.25f) resumed = true;
  }
  if (!turned || !resumed)
    fprintf(stderr, "box bypass: state=%s sim=(%.3f,%.3f) yaw=%.3f turned=%d resumed=%d\n",
            Avoid_GetStatus().state, x, y, yaw, turned, resumed);
  assert(turned && resumed && first_return);
  if (fixed_goal) {
    AvoidStatus result = Avoid_GetStatus();
    if (strcmp(result.state, "arrived") != 0 || hypotf(x - 3.0f, y) >= .20f)
      fprintf(stderr, "goal: %s sim=(%.3f,%.3f) estimated=(%ld,%ld) remaining=%lu heading=%ld\n",
              result.state, x, y, (long)result.x_mm, (long)result.y_mm,
              (unsigned long)result.remaining_mm, (long)result.heading_deg);
    assert(strcmp(result.state, "arrived") == 0 && result.remaining_mm <= 120U);
    assert(hypotf(x - 3.0f, y) < .20f && left == 0 && right == 0);
  } else {
    assert(x >= 3.0f && fabsf(yaw) < 12.0f * rad);
  }
}

static void CheckStopBeforeWall(void)
{
  Start(0, 2000);
  float x = 0.0f, speed = 0.0f;
  for (unsigned i = 0; i < 300U && Avoid_IsActive(); ++i) {
    assert(left == (i ? 35 : 40) && right == left);
    applied[0] = applied[1] = i < 7U ? (i+1U)*5U : 35U;
    float next_speed = applied[0] * (.30f / 35);
    imu.accel_x = (int16_t)(120L + lroundf((next_speed - speed) / .05f * 16384.0f / 9.80665f));
    x += (speed + next_speed) * .025f;
    speed = next_speed;
    now += 50U;
    imu_time = now;
    for (unsigned a = 0; a < RP_BINS; ++a) {
      float cosine = cosf(a * .01745329252f);
      float ray = cosine > .01f ? fminf((2.40f - x - .075f) / cosine, 2.5f) : 2.5f;
      scan.distance_mm[a] = (uint16_t)(ray * 1000.0f);
    }
    PublishScan();
    Avoid_Process(now);
  }
  assert(strcmp(Avoid_GetStatus().state, "arrived") == 0);
  assert(fabsf(x - 2.0f) < .15f && left == 0 && right == 0);
}

static void CheckMovingAwayStops(void)
{
  Start(0, 2000);
  for (unsigned i = 0; i < 100U; ++i) {
    /* Mock a chassis that turns away and keeps moving despite commands. */
    applied[0] = applied[1] = i >= 21U ? 35 : 0;
    imu.gyro_z = i < 20U ? 131 + 180 * 131 : 131;
    imu.accel_x = i >= 21U && i < 26U ? 120 + 1002 : 120;
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
    if (i < 99U) assert(Avoid_IsActive());
  }
  AvoidStatus status = Avoid_GetStatus();
  assert(status.distance_mm >= 450U && status.remaining_mm > 2400U);
  assert(strcmp(status.state, "no_progress") == 0 && left == 0 && right == 0);
}

static void CheckDetourGraceExpires(void)
{
  Start(0, 2000);
  scan.distance_mm[0] = scan.distance_mm[1] = 300U; /* Straight preview is blocked, both arcs fit. */
  for (unsigned i = 0; i < 200U; ++i) {
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
    if (i < 199U) assert(Avoid_IsActive() && left != right);
  }
  assert(strcmp(Avoid_GetStatus().state, "no_progress") == 0);
  assert(left == 0 && right == 0);
}

static void CheckMissionRoute(void)
{
  Start(0,2000);
  for (int side=-1;side<=1;side+=2) {
    Avoid_Stop();
    Avoid_MissionGoto(-2000,(int16_t)(side*1000),180,now);
    for(int i=0;i<22;i++) StepWithScan();
    assert(left==(side>0?0:100) && right==(side>0?100:0));
  }
  Avoid_Stop();
  Avoid_MissionGoto(160,0,180,now);
  for(int i=0;i<22;i++) StepWithScan();
  assert(!strcmp(Avoid_GetStatus().state,"arrived") && !left && !right);
}

int main(void)
{
#ifdef _MSC_VER
  _set_error_mode(_OUT_TO_STDERR);
  _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
  Avoid_Init();
  Avoid_Start(0, now);
  assert(lidar_requested && left == 0 && right == 0);
  Avoid_Stop();

  Start(0, 0);
  assert(left == 35 && right == 35);
  scan.distance_mm[180] = 1U; /* rear blind region */
  applied[0] = applied[1] = 35;
  imu.accel_x += 1638;
  imu.gyro_z += 1310;
  for (unsigned i = 0; i < 20U; ++i) {
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
  }
  AvoidStatus status = Avoid_GetStatus();
  /* 0.1g for one second, s = a*t*t/2. */
  assert(status.heading_deg == 10 && status.distance_mm >= 485 && status.distance_mm <= 491);
  for (unsigned i = 0; i < 6U; ++i) {
    now += 50U;
    imu_time = now;
    Avoid_Process(now);
  }
  assert(!Avoid_IsActive() && left == 0 && right == 0);
  assert(strcmp(Avoid_GetStatus().state, "radar_lost") == 0);

  Start(-25, 0);
  assert(left == 100 && right == 0);
  imu_online = false;
  Avoid_Process(now);
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  Start(25, 0);
  assert(left == 0 && right == 100);

  Start(0, 0);
  scan.distance_mm[0] = 145U; /* 95 mm in front of the bumper */
  PublishScan();
  Avoid_Process(now);
  assert(Avoid_IsActive() && !strcmp(Avoid_GetStatus().state, "blocked") && left == 0 && right == 0);

  Start(0, 0);
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  PublishScan();
  Avoid_Process(now);
  assert(!Avoid_IsActive() && left == 0 && right == 0);

  CheckBoxBypass(false);
  CheckBoxBypass(true);
  box_half_width = .11f; /* narrower panel like the field test */
  CheckBoxBypass(false);
  CheckBoxBypass(true);
  CheckStopBeforeWall();
  CheckMovingAwayStops();
  CheckDetourGraceExpires();
  Start(0, 2000);
  for (unsigned i = 0; i < 100U; ++i) {
    now += 50U;
    imu_time = now;
    PublishScan();
    Avoid_Process(now);
  }
  assert(strcmp(Avoid_GetStatus().state, "no_progress") == 0);
  assert(left == 0 && right == 0);
  CheckAutoAlignment();
  CheckInertialTravel();
  CheckGotoRejoinGates(1);
  CheckGotoRejoinGates(-1);
  CheckGotoLaunch();
  CheckForwardSector();
  CheckBlockedRecovery();
  CheckBlockedDetour();
  CheckAngularBypass();
  CheckFarReturns();
  CheckHeldDirection();
  CheckStartupDirection();
  CheckEchoSupport();
  CheckTurnEdges();
  CheckNearObstacleTurns();
  CheckGapLimit();
  CheckStraightOdometer();
  CheckAlignmentSteering();
  CheckMissingStart();
  CheckScannedWithoutReturns();
  CheckMissionRoute();
  return 0;
}
