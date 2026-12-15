#undef NDEBUG
#include "vision_pick.h"
#include "arm.h"
#include "arm_pwm.h"
#include "lidar_link.h"
#include "mx1919.h"
#include "mpu6050.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static RpScan scan;
static uint32_t tick;
static uint16_t seq;
static int16_t motors[2];
static bool online = true;
static char report[300], packet[96];
static bool have_imu;
static int16_t rate;

bool MPU6050_GetSample(uint32_t now, MPU6050_RawData *s, uint32_t *age)
{
  (void)now;
  *age = 0;
  memset(s, 0, sizeof(*s));
  s->accel_z = -16384;
  s->gyro_z = rate;
  return have_imu;
}

const RpScan *Lidar_FreshScan(uint32_t ms) { (void)ms; return online ? &scan : NULL; }
void Lidar_Request(bool start) { assert(start); }
void MX1919_StartDuty(int16_t l, int16_t r) { motors[0] = l; motors[1] = r; }
void MX1919_Stop(void) { motors[0] = motors[1] = 0; }
int16_t MX1919_GetTarget(uint8_t i) { return motors[i]; }
int16_t MX1919_GetApplied(uint8_t i) { return motors[i]; }
void ArmPwm_Start(const uint16_t p[SERVO_COUNT]) { (void)p; }
void ArmPwm_Set(const uint16_t p[SERVO_COUNT]) { (void)p; assert(!motors[0] && !motors[1]); }
void ArmPwm_Stop(void) {}

static void Check(const char *key)
{
  Vision_Status(report, sizeof(report), tick);
  if (!strstr(report, key)) fprintf(stderr, "expected %s in %s", key, report);
  assert(strstr(report, key));
}
static void Begin(bool pick)
{
  Vision_Stop();
  online = true;
  Arm_Disable();
  if (pick) Arm_Enable();
  assert(!strcmp(Vision_Begin(117, 0, pick, tick), "OK VISION\r\n"));
}
static void Frame(int lock, int x, int age)
{
  int n = snprintf(packet, sizeof(packet), "V1 %u %d %d %d %d %d", (unsigned)++seq, lock, x,
                   x / 4, lock ? 168 : 0, age);
  unsigned crc = 65535;
  for (int i = 0; i < n; ++i) {
    crc ^= (unsigned)packet[i] << 8;
    for (int k = 0; k < 8; ++k) crc = ((crc << 1) ^ ((crc >> 15) * 0x1021U)) & 65535U;
  }
  snprintf(packet + n, sizeof(packet) - n, " %04X", crc);
  char reply[48];
  Vision_Receive(packet, tick, reply, sizeof(reply));
  assert(strstr(reply, "OK V1"));
}
static void AgedStep(int x, uint16_t mm, uint16_t side_mm, int age)
{
  tick += 100;
  Frame(2, x, age);
  memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
  memset(scan.sampled, 1, sizeof(scan.sampled));
  for (int a = -4; a <= 4; ++a) scan.distance_mm[(360 + x / 40 + a) % 360] = mm;
  scan.distance_mm[40] = side_mm;
  scan.valid = (mm ? 9U : 0U) + (side_mm ? 1U : 0U);
  scan.completed_ms = tick;
  scan.period_ms = 100;
  ++scan.frame_id;
  Arm_Process(tick);
  Vision_Process(tick);
}
static void ScanStep(int x, uint16_t mm, uint16_t side_mm)
{
  AgedStep(x, mm, side_mm, 40);
}
static void Step(int x, uint16_t mm)
{
  ScanStep(x, mm, 0);
}
static void Acquire(int x, uint16_t mm)
{
  for (int i = 0; i < 4; ++i) Step(x, mm);
}
static void Miss(unsigned ms, int mm)
{
  tick += ms;
  Frame(0, 0, 40);
  if (mm >= 0) {
    ++scan.frame_id;
    scan.completed_ms = tick;
    for (int a = -4; a <= 4; ++a) scan.distance_mm[(360 + a) % 360] = (uint16_t)mm;
  }
  Vision_Process(tick);
}
static void Dropouts(void)
{
  Begin(false);
  for (int i = 0; i < 8; ++i) Miss(35, 1000);
  Check("reason=wait_camera");
  assert(!motors[0] && !motors[1]);
  Acquire(0, 1000);
  for (int i = 1; i <= 5; ++i) {
    Miss(33, i % 3 ? -1 : 960);
    Check("reason=vision_hold");
    Check("lock=0 fresh=0");
    assert(motors[0] == 35 && motors[1] == 35);
  }
  tick += 33;
  Frame(2, 0, 40);
  Vision_Process(tick);
  Step(0, 930);
  Check("reason=forward");
  Check("misses=0 missed_total=5");
  assert(motors[0] == 35 && motors[1] == 35);
  for (int i = 0; i < 6; ++i) Miss(20, 900);
  Check("reason=vision_lost");
  assert(!motors[0] && !motors[1]);
  Begin(true);
  Acquire(0, 850);
  Miss(110, 810);
  tick += 101; /* no more data, image age 251 ms */
  Vision_Process(tick);
  Check("reason=vision_lost");
  assert(!motors[0] && !motors[1] && !Arm_IsBusy());
  Begin(false);
  Acquire(0, 1000);
  Miss(40, -1);
  online = false;
  Vision_Process(tick);
  Check("reason=lidar_lost");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 1000);
  Miss(50, 0);
  Check("reason=no_echo");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 1000);
  Miss(40, 980);
  Step(300, 960);
  assert(!motors[0] && !motors[1]); /* recovery must correct a new bearing */
  Begin(false);
  Acquire(0, 400);
  Miss(40, 330);
  Check("reason=relock");
  assert(!motors[0] && !motors[1]);
  Step(0, 325);
  Check("state=creep");
  Begin(false);
  Acquire(-240, 1600);
  Miss(10, -1);
  Check("reason=relock");
  assert(!motors[0] && !motors[1]);
  Begin(true);
  Acquire(0, 200);
  Miss(10, -1);
  Check("reason=relock");
  assert(!motors[0] && !motors[1] && !Arm_IsBusy());
  Begin(true);
  Acquire(0, 140);
  for (int i = 0; i < 7; ++i) Step(0, 117);
  Check("stable=2");
  Miss(30, 117);
  Check("stable=0");
  Step(0, 117);
  assert(!Arm_IsBusy());
  Check("stable=1");
  Step(0, 117);
  Step(0, 117);
  assert(Arm_IsBusy());
  Vision_Stop();
  Begin(false);
  Acquire(0, 1000);
  Miss(25, 970);
  Vision_Stop();
  Step(0, 950);
  assert(!Vision_Active() && !motors[0] && !motors[1]);
}
static void MissingEcho(void)
{
  /* Live scan nodes with zero returns everywhere: launch, then steer. */
  Begin(true);
  Acquire(-350, 0);
  Check("reason=echo_forward");
  Check("range_mm=0 nearest_mm=0");
  assert(motors[0] == 35 && motors[1] == 35 && !Arm_IsBusy());
  Step(-350, 0);
  assert(motors[0] == 35 && motors[1] == 35);
  Step(-350, 0);
  assert(!motors[0] && !motors[1]);
  Step(-350, 0);
  Step(-350, 0);
  Check("reason=left");
  assert(!motors[0] && motors[1] > 0);
  Begin(false);
  Acquire(0, 0);
  memset(scan.sampled, 0, sizeof(scan.sampled));
  ++scan.frame_id;
  Vision_Process(tick);
  Check("reason=scan_gap");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 0);
  Miss(35, -1);
  Check("reason=no_echo");
  assert(!motors[0] && !motors[1]);
  /* Real failure: x=-117, previous background at 3858 mm, nearest 592 mm.
   * The target disappears from the scan just after a short left pivot. */
  Begin(true);
  Acquire(-117, 3858);
  tick += 100;
  Frame(2, -117, 40);
  Vision_Process(tick);
  ScanStep(-117, 0, 592);
  assert(Vision_Active() && !motors[0] && !motors[1]);
  ScanStep(-117, 0, 592);
  Check("reason=echo_forward");
  Check("range_mm=0 nearest_mm=592");
  assert(motors[0] == 35 && motors[1] == 35 && !Arm_IsBusy());
  Step(-30, 1500);
  Check("reason=forward");
  /* May start from live, sampled scans with no target return. */
  Begin(false);
  for (int i = 0; i < 4; ++i) ScanStep(0, 0, 1200);
  Check("reason=echo_forward");
  assert(motors[0] == 35 && motors[1] == 35);
  for (int i = 0; i < 14; ++i) ScanStep(0, 0, 1200);
  tick += 100;
  Vision_Process(tick); /* deadline also enforced between scans */
  Check("reason=echo_timeout");
  assert(!motors[0] && !motors[1]);
  Begin(true);
  Acquire(0, 560);
  ScanStep(0, 0, 1500);
  ScanStep(0, 0, 1500);
  tick += 150;
  Vision_Process(tick);
  Check("reason=echo_timeout");
  assert(!motors[0] && !Arm_IsBusy());
  Begin(true);
  Acquire(0, 850);
  ScanStep(0, 0, 320);
  Check("reason=wait_echo");
  assert(!motors[0] && !motors[1]);
  Begin(true);
  Acquire(0, 185);
  ScanStep(0, 0, 1000);
  Check("reason=wait_echo");
  assert(!motors[0] && !Arm_IsBusy());
  Begin(true);
  Acquire(0, 117);
  ScanStep(0, 0, 1200);
  assert(!Arm_IsBusy() && !motors[0] && !motors[1]);
  Check("stable=0");
  Begin(false);
  Acquire(0, 1100);
  ScanStep(0, 0, 1200);
  Step(0, 3000);
  Check("reason=range_jump");
  Begin(false);
  Acquire(0, 1100);
  ScanStep(0, 0, 1200);
  online = false;
  Vision_Process(tick);
  Check("reason=lidar_lost");
  assert(!motors[0] && !motors[1]);
}
static void Faults(void)
{
  char reply[48];
  Begin(false);
  Acquire(0, 1200);
  assert(motors[0] && motors[1]);
  Vision_Receive(packet, tick, reply, sizeof(reply));
  Check("reason=sequence");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 1000);
  packet[3] = packet[3] == '8' ? '7' : '8';
  Vision_Receive(packet, tick, reply, sizeof(reply));
  Check("reason=bad_packet");
  Begin(false);
  Acquire(0, 1000);
  Frame(0, 0, 999); /* Invalid capture time does not qualify for grace. */
  Check("reason=vision_lost");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 1000);
  online = false;
  Vision_Process(tick);
  Check("reason=lidar_lost");
  Begin(false);
  Acquire(0, 1000);
  tick += 251;
  scan.completed_ms = tick;
  Vision_Process(tick);
  Check("reason=vision_lost");
  Begin(false);
  Acquire(0, 1000);
  Step(0, 0);
  Check("reason=echo_forward");
  assert(motors[0] == 35 && motors[1] == 35);
  Begin(false);
  Acquire(0, 400);
  Step(0, 2800);
  Check("reason=range_jump");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  Acquire(0, 900);
  for (int i = 0; i < 79; ++i) Step(0, 900);
  assert(Vision_Active());
  Step(0, 900);
  Check("reason=no_progress");
  Begin(false);
  Acquire(0, 900);
  Frame(1, 0, 40);
  Vision_Process(tick);
  Check("reason=partial_far");
  Begin(false);
  Acquire(0, 250);
  Frame(1, 0, 40);
  Vision_Process(tick);
  assert(Vision_Active());
  Vision_Stop();
  assert(!motors[0] && !motors[1]);
  Begin(true);
  Acquire(0, 100);
  Check("reason=too_close");
  assert(!Arm_IsBusy());
  Begin(true);
  Acquire(70, 117);
  Check("reason=off_center");
  assert(!Arm_IsBusy());
  Begin(true);
  Acquire(0, 117);
  for (unsigned i = 0; i < 20; ++i) {
    tick += 10;
    Frame(2, 0, 40);
    Vision_Process(tick); /* duplicate radar scans cannot certify rest */
  }
  assert(!Arm_IsBusy());
  Frame(2, 0, 999);
  Vision_Process(tick);
  assert(!Arm_IsBusy());
  Vision_Stop();
}
static void Timing(void)
{
  Begin(false);
  for (int i = 0; i < 10; ++i) AgedStep(0, 1300, 0, 220);
  Check("lock=2 fresh=1");
  Check("age_ms=220");
  assert(motors[0] == 35 && motors[1] == 35);
  AgedStep(0, 1300, 0, 501);
  Check("lock=2 fresh=0");
  Check("reason=vision_lost");
  assert(!motors[0] && !motors[1]);
  Begin(false);
  for (int i = 0; i < 6; ++i) AgedStep(0, 1300, 0, 999);
  Check("lock=2 fresh=0");
  assert(!motors[0] && !motors[1]);
  /* No gyro: nominal duration is fully delivered when the box stays off-axis. */
  const int error[] = {-117, 246, -451, 720};
  const unsigned length[] = {100, 130, 180, 250};
  for (int i = 0; i < 4; ++i) {
    Begin(false);
    Acquire(error[i], 3800);
    tick += length[i] - 1;
    Frame(2, error[i], 40);
    Vision_Process(tick);
    assert(motors[error[i] > 0 ? 0 : 1] == 60 && motors[error[i] > 0 ? 1 : 0] == 0);
    ++tick;
    Vision_Process(tick);
    assert(!motors[0] && !motors[1]);
  }
  /* A turn can improve for >4 s with constant range. Driving afterwards
   * gets its own 8 s window, independent of the earlier turn. */
  Begin(false);
  Acquire(500, 3800);
  for (int i = 0; i < 60; ++i) Step(500 - i * 6, 3800);
  assert(Vision_Active());
  for (int i = 0; i < 6; ++i) Step(0, 3800);
  Check("state=approach");
  for (int i = 0; i < 60; ++i) Step(0, 3800);
  assert(Vision_Active());
  Step(0, 3780);
  for (int i = 0; i < 79; ++i) Step(0, 3780);
  assert(Vision_Active());
  Step(0, 3780);
  Check("reason=no_progress");
  Begin(false);
  Acquire(246, 3836);
  for (int i = 1; i <= 40; ++i) Step(246, (uint16_t)(3836 - i * 30));
  Check("reason=turn_no_progress");
  assert(!motors[0] && !motors[1]);
}
static void Approach(bool pick, int x)
{
  Begin(pick);
  Acquire(x, 1700);
  Check("state=align");
  assert(motors[x > 0 ? 0 : 1] == 60 && motors[x > 0 ? 1 : 0] == 0);
  for (int i = 0; i < 5; ++i) Step(0, 1650);
  Check("state=approach");
  assert(motors[0] == 35 && motors[1] == 35);
  for (int d = 1620; d >= 300; d -= 30) Step(0, (uint16_t)d);
  Check("state=creep");
  for (int d = 300; d > 120; d -= 10) {
    for (int i = 0; i < 3; ++i) Step(0, (uint16_t)d);
    assert(!Arm_IsBusy());
  }
  Step(0, 120);
  assert(!motors[0] && !motors[1] && !Arm_IsBusy());
  for (int i = 0; i < 8; ++i) Step(0, 117);
  if (!pick) {
    Check("state=docked");
    assert(!Arm_IsBusy());
    return;
  }
  Check("state=picking");
  Frame(0, 0, 30); /* arm may block the lens */
  for (int i = 0; i < 750; ++i) {
    tick += 20;
    Arm_Process(tick);
    Vision_Process(tick);
  }
  int16_t pose[SERVO_COUNT];
  Arm_GetPose(pose);
  assert(pose[5] == 80 && !Arm_IsBusy());
  Check("state=done");
  Step(0, 117);
  assert(!Arm_IsBusy());
}
static void Simulate(double offset, double gain)
{
  /* Independent differential-drive plant. A fresh image arrives every
   * 40 ms with 40 ms delay. The range scan is updated every 100 ms. */
  Begin(true);
  have_imu = true;
  double x = 0, y = 0, theta = 0, range = 0, error = 0;
  int image = 0, dropout = 0, gaps = 0;
  for (unsigned i = 0; i < 3000; ++i) {
    double l = motors[0] * gain, r = motors[1] * gain;
    rate = (int16_t)lround((l - r) / 200.0 * 57.29578 * 131.0);
    theta += (r - l) / 200.0 * 0.01;
    x += (l + r) * 0.005 * cos(theta);
    y += (l + r) * 0.005 * sin(theta);
    double dx = 1800 - x, dy = offset - y;
    error = theta - atan2(dy, dx);
    range = hypot(dx, dy) - 75;
    tick += 10;
    if (i % 4 == 0) {
      if (!dropout && motors[0] == 35 && motors[1] == 35 && range > 800 && range < 1300)
        dropout = 1;
      if (dropout >= 1 && dropout <= 4) {
        Frame(0, 0, 40);
        ++dropout;
      } else Frame(2, image, 40);
      image = (int)lround(tan(error) / tan(24.0 * 3.14159265 / 180.0) * 1000);
    }
    if (i % 10 == 0) {
      int center = (int)lround(error * 180.0 / 3.14159265);
      memset(scan.distance_mm, 0, sizeof(scan.distance_mm));
      memset(scan.sampled, 1, sizeof(scan.sampled));
      scan.distance_mm[40] = 1700;
      scan.valid = 1;
      if (range < 950 && range > 700 && gaps < 3) {
        ++gaps;
      } else {
        for (int a = center - 2; a <= center + 2; ++a)
          scan.distance_mm[(360 + a) % 360] = (uint16_t)lround(range);
        scan.valid += 5;
      }
      scan.completed_ms = tick;
      scan.period_ms = 100;
      ++scan.frame_id;
    }
    Vision_Process(tick);
    if (!Vision_Active() || Arm_IsBusy()) break;
  }
  Vision_Status(report, sizeof(report), tick);
  fprintf(stderr, "offset=%.0f gain=%.1f range=%.1f heading_error=%.2f %s", offset, gain, range, error * 57.29578, report);
  assert(dropout == 5 && gaps == 3);
  have_imu = false;
  Check("missed_total=4");
  assert(Arm_IsBusy() && fabs(range - 117) <= 8.5 && fabs(error) < 0.017);
  assert(!motors[0] && !motors[1]);
  Vision_Stop();
  assert(!Arm_IsBusy());
}

int main(void)
{
#ifdef _MSC_VER
  _set_error_mode(_OUT_TO_STDERR);
  _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
  seq = 65533U;
  Approach(false, -250);
  Approach(true, 250);
  Dropouts();
  MissingEcho();
  Faults();
  Timing();
  Simulate(400, 7.0);
  Simulate(-400, 7.0);
  Simulate(240, 8.5);
  Simulate(-240, 8.5);
  puts("vision approach, pick and failures passed");
  return 0;
}
