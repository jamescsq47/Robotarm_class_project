#include "vision_pick.h"
#include "arm.h"
#include "lidar_link.h"
#include "mx1919.h"
#include "mpu6050.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Camera reports right-positive offsets in thousandths of half-image width.
 * RPLIDAR C1 bearings increase clockwise. Motor order is left, right. */
#define SENSOR_MS 250U
#define IMAGE_LIFETIME_MS 500U
#define MAX_MISSES 5U
#define TASK_MS 45000U
#define DRIVE_PROGRESS_MS 8000U
#define TURN_PROGRESS_MS 4000U
#define TURN_PROGRESS_X 10
#define TURN_PWM 60
#define WAIT_MS 9000U
#define PICK_TOL_MM 8
#define CENTER_FINE 35
#define CENTER_CREEP 25
#define CENTER_FAR 85
#define CENTER_NO_ECHO 150
#define ECHO_GAP_MS 1500U
#define ECHO_LAUNCH_MS 200U
#define ECHO_CAUTION_MS 250U
#define NEAR_MM 220
#define FORWARD_PWM 35
#define STOP_SETTLE_MS 450U
#define PULSE_SETTLE_MS 180U

typedef enum { IDLE, WATCH, WAIT, ALIGN, APPROACH, CREEP, VERIFY, PICK, DOCKED, DONE, FAULT } Phase;
static const char *const names[] = {
  "idle", "watch", "wait", "align", "approach", "creep", "verify", "picking", "docked", "done", "fault"
};
static struct {
  uint32_t rx;
  uint16_t seq, age;
  int lock, error, angle10, width;
  bool valid;
} cam;
static struct {
  Phase phase;
  const char *reason;
  bool pick, moved, acquired, have_scan, pulsing, settling, box;
  uint32_t start, last_frame, stopped, pulse_start, pulse_ms, progress;
  uint16_t goal, width, best_mm, range, nearest;
  uint16_t last_echo;
  uint32_t echo_start, echo_limit;
  bool echo_gap, echo_launch;
  unsigned locks, stable, pairs;
  unsigned misses, missed_total;
  uint32_t last_capture, last_lock_rx;
  int last_angle10, best_error;
  bool turning;
  bool gyro_ready;
  MPU6050_RawData reference;
  uint32_t gyro_tick;
  float turn_deg, limit_deg;
  uint16_t last_seq;
  int stable_mm;
} run;

bool Vision_Active(void) { return run.phase >= WATCH && run.phase <= PICK; }
bool Vision_Docked(void) { return run.phase == DOCKED; }
const char *Vision_Reason(void) { return run.reason ? run.reason : "idle"; }

static void Brake(uint32_t now)
{
  if (MX1919_GetTarget(0) || MX1919_GetTarget(1) || run.pulsing) run.stopped = now;
  MX1919_Stop();
  run.pulsing = false;
}

static void Fail(const char *why)
{
  MX1919_Stop();
  if (run.phase == PICK) Arm_Stop();
  run.phase = FAULT;
  run.reason = why;
}

void Vision_Stop(void)
{
  if (!Vision_Active()) return;
  MX1919_Stop();
  if (run.phase == PICK) Arm_Stop();
  run.phase = IDLE;
  run.reason = "cancelled";
}

static bool ArmReady(void)
{
  int16_t angles[SERVO_COUNT];
  if (!Arm_IsEnabled() || Arm_IsBusy()) return false;
  Arm_GetPose(angles);
  for (unsigned i = 0; i < SERVO_COUNT; ++i)
    if (angles[i] != servo_zero_pose[i]) return false;
  return true;
}

const char *Vision_Begin(uint16_t stop_mm, uint16_t width_px, bool pick, uint32_t now)
{
  if (Vision_Active() && run.phase != WATCH) return "ERR VISION_BUSY\r\n";
  if (pick && !ArmReady()) return "ERR ARM_ENABLE_AND_ZERO\r\n";
  if (pick && !stop_mm) return "ERR RANGE\r\n";
  memset(&run, 0, sizeof(run));
  run.phase = stop_mm ? WAIT : WATCH;
  run.reason = "wait_sensor";
  run.goal = stop_mm;
  run.width = width_px;
  run.pick = pick;
  run.start = run.stopped = run.progress = now;
  run.best_mm = UINT16_MAX;
  run.last_seq = cam.seq;
  if (!Lidar_FreshScan(now)) Lidar_Request(true);
  return "OK VISION\r\n";
}

bool Vision_BeginBox(uint16_t mm, uint32_t now)
{
  if (mm < 105 || mm > 300 || Vision_Begin(mm, 0, false, now)[0] != 'O') return false;
  run.box = true;
  cam.valid = false; /* new session, not the standalone V1 sequence */
  return true;
}

static uint16_t Crc(const char *s, const char *end)
{
  uint16_t crc = 0xffffU;
  while (s < end) {
    crc ^= (uint16_t)(uint8_t)*s++ << 8;
    for (unsigned i = 0; i < 8; ++i)
      crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
  }
  return crc;
}

/* V1 sequence lock error bearing_ddeg width_px age_ms CRC16, ASCII. */
static bool Decode(char *line, long fields[6])
{
  if (strncmp(line, "V1 ", 3)) return false;
  char *end = strrchr(line, ' ');
  if (!end || strlen(end + 1) != 4 || strspn(end + 1, "0123456789ABCDEF") != 4 ||
      Crc(line, end) != strtoul(end + 1, NULL, 16)) return false;
  static const long lo[] = {0, 0, -1500, -700, 0, 0};
  static const long hi[] = {65535, 2, 1500, 700, 960, 999};
  char *p = line + 3;
  for (unsigned i = 0; i < 6; ++i) {
    if (p >= end || (*p != '-' && (*p < '0' || *p > '9'))) return false;
    char *q;
    fields[i] = strtol(p, &q, 10);
    if (p == q || *q != ' ' || fields[i] < lo[i] || fields[i] > hi[i]) return false;
    p = q + 1;
  }
  return p == end + 1 && (!fields[1] || (fields[4] && fields[2] * fields[3] >= 0));
}

static void Observe(const long f[6], bool navigating, uint32_t now)
{
  cam.seq = (uint16_t)f[0];
  cam.lock = (int)f[1];
  cam.error = (int)f[2];
  cam.angle10 = (int)f[3];
  cam.width = (int)f[4];
  cam.age = (uint16_t)f[5];
  cam.rx = now;
  cam.valid = true;
  if (navigating) {
    /* Missing reports are live UART traffic, not new target observations.
     * A later report cannot extend the last real image's age limit. */
    if (run.moved && (now - run.last_lock_rx > SENSOR_MS ||
                      now - run.last_capture > IMAGE_LIFETIME_MS || cam.age > IMAGE_LIFETIME_MS)) {
      Fail("vision_lost");
    } else if (run.moved && !cam.lock) {
      run.stable = 0;
      ++run.missed_total;
      if (++run.misses > MAX_MISSES) Fail("vision_lost");
    } else if (cam.age <= IMAGE_LIFETIME_MS && (cam.lock == 2 || (cam.lock && run.acquired))) {
      run.last_capture = now - cam.age;
      run.last_lock_rx = now;
      run.last_angle10 = cam.angle10;
      run.misses = 0;
      if (run.locks < 3) ++run.locks;
    } else {
      run.locks = 0;
      run.pairs = run.stable = 0;
    }
  }
}

void Vision_Receive(char *line, uint32_t now, char *reply, size_t size)
{
  long f[6];
  bool navigating = run.phase >= WAIT && run.phase <= VERIFY;
  if (!Decode(line, f)) {
    if (navigating) Fail("bad_packet");
    (void)snprintf(reply, size, "ERR V1_FORMAT\r\n");
    return;
  }
  uint16_t seq = (uint16_t)f[0], delta = (uint16_t)(seq - cam.seq);
  /* A restarted sender may resync when idle. Duplicates never refresh age. */
  if (cam.valid && (navigating || now - cam.rx <= 500U) && (!delta || delta >= 0x8000U)) {
    if (navigating) Fail("sequence");
    (void)snprintf(reply, size, "ERR V1_SEQUENCE\r\n");
    return;
  }
  Observe(f,navigating,now);
  (void)snprintf(reply, size, "OK V1 %u\r\n", (unsigned)seq);
}

void Vision_Box(uint16_t seq, int lock, int x, int angle10, int width, unsigned age, uint32_t now)
{
  /* Mission_Camera has already checked the P1 checksum, fields, task and sequence. */
  if (!run.box || !Vision_Active()) return;
  const long f[6] = {seq, lock, x, angle10, width, (long)age};
  Observe(f,true,now);
}

static bool Fresh(uint32_t now)
{
  return cam.valid && cam.lock && cam.age <= IMAGE_LIFETIME_MS &&
         now - cam.rx <= SENSOR_MS && now - cam.rx <= IMAGE_LIFETIME_MS - cam.age;
}

static int Ray(const RpScan *scan, int angle)
{
  return scan->distance_mm[(angle + 360) % 360];
}

/* Select a coherent surface close to the optical bearing, never a no-return
 * or a lone reflection. Use the median of adjacent consistent returns. */
static unsigned RangeAt(const RpScan *scan, int center, int radius)
{
  int best = 0, score = 100;
  for (int a = center - radius; a <= center + radius; ++a) {
    if (a < -59 || a > 59) continue;
    int mid = Ray(scan, a);
    if (mid < 50 || mid > 5000) continue;
    int l = Ray(scan, a - 1), r = Ray(scan, a + 1);
    int tolerance = 25 + mid / 50;
    bool left = l >= 50 && abs(l - mid) <= tolerance;
    bool right = r >= 50 && abs(r - mid) <= tolerance;
    if (!left && !right) continue;
    int rank = 2 * abs(a - center) + !(left && right);
    int candidate;
    if (left && right) {
      int low = l < r ? l : r, high = l > r ? l : r;
      candidate = mid < low ? low : mid > high ? high : mid;
    } else candidate = (mid + (left ? l : r)) / 2;
    /* In this single-object demo the box can be a few degrees off the
     * camera ray. Prefer its nearer surface over a distant background. */
    if (best && (candidate > best + 60 || (abs(candidate - best) <= 60 && rank >= score))) continue;
    best = candidate;
    score = rank;
  }
  return (unsigned)best;
}

/* Suppress an early handover when a different surface cuts across
 * the corridor to the box. Keep obstacle avoidance in control. */
unsigned Vision_BoxRange(int angle10, uint32_t now)
{
  const RpScan *scan = Lidar_FreshScan(now);
  if (!scan || now-scan->completed_ms > SENSOR_MS || scan->period_ms > SENSOR_MS) return 0;
  int center = (angle10 + (angle10 < 0 ? -5 : 5)) / 10;
  unsigned range = (unsigned)RangeAt(scan,center,3);
  if (!range) return 0;
  for (int a=-55; a<=55; ++a) {
    unsigned d = Ray(scan,a);
    if (d && d+70 < range && d < 900 &&
        fabsf(d*sinf((a-center)*0.017453293f)) < 120.0f) return 0;
  }
  return range;
}

static bool Measure(const RpScan *scan, int angle10)
{
  unsigned nearest = UINT16_MAX, count = 0, gap = 0, longest = 0;
  for (int a = -60; a <= 60; ++a) {
    unsigned mm = (unsigned)Ray(scan, a);
    if (mm && mm < nearest) nearest = mm;
    if (abs(a) > 30) continue;
    if (mm || scan->sampled[(360 + a) % 360]) {
      ++count;
      gap = 0;
    } else if (++gap > longest) longest = gap;
  }
  run.nearest = nearest == UINT16_MAX ? 0 : (uint16_t)nearest;
  int center = (angle10 + (angle10 < 0 ? -5 : 5)) / 10;
  run.range = (uint16_t)RangeAt(scan, center, 4);
  return longest <= 4 && count >= 46;
}

static void Pulse(int left, int right, unsigned ms, uint32_t now)
{
  MX1919_StartDuty((int16_t)left, (int16_t)right);
  run.pulsing = true;
  run.pulse_start = now;
  run.pulse_ms = ms;
}

/* Limit overshoot on a fast floor. Project gyro change on gravity measured
 * just before this pivot. No absolute heading or installation sign needed. */
static void StartTurn(uint32_t now)
{
  uint32_t age;
  MPU6050_RawData *r = &run.reference;
  run.gyro_ready = false;
  run.gyro_tick = now;
  run.turn_deg = 0;
  run.limit_deg = abs(cam.angle10) * 0.09f;
  if (!run.limit_deg || !MPU6050_GetSample(now, r, &age) || age > 30U) return;
  float norm2 = (float)r->accel_x * r->accel_x + (float)r->accel_y * r->accel_y +
                (float)r->accel_z * r->accel_z;
  run.gyro_ready = norm2 > 13000.0f * 13000.0f && norm2 < 19500.0f * 19500.0f;
}

static bool TurnReached(uint32_t now)
{
  if (run.phase != ALIGN) return false;
  /* A post-command camera observation can also end a turn early. */
  if (cam.lock == 2 && now - run.pulse_start > now - run.last_capture &&
      (abs(cam.error) <= CENTER_CREEP || (cam.error > 0) != (MX1919_GetTarget(0) > 0))) return true;
  if (!run.gyro_ready || now == run.gyro_tick) return false;
  MPU6050_RawData sample;
  uint32_t age;
  if (!MPU6050_GetSample(now, &sample, &age) || age > 30U) {
    run.gyro_ready = false;
    return false;
  }
  if (now - run.pulse_start <= age) return false;
  const MPU6050_RawData *r = &run.reference;
  float dot = (float)r->accel_x * (sample.gyro_x - r->gyro_x) +
              (float)r->accel_y * (sample.gyro_y - r->gyro_y) +
              (float)r->accel_z * (sample.gyro_z - r->gyro_z);
  run.turn_deg += dot * (now - run.gyro_tick) / (16384.0f * 131.0f * 1000.0f);
  run.gyro_tick = now;
  return run.turn_deg >= run.limit_deg || run.turn_deg <= -run.limit_deg;
}

static bool GoodWidth(void)
{
  if (!run.width) return true;
  /* Use apparent width only as a plausibility check for radar association. */
  long observed = (long)cam.width * run.range;
  long reference = (long)run.width * run.goal;
  int pct = abs((int)run.range - run.goal) <= PICK_TOL_MM ? 25 : 65;
  return labs(observed - reference) * 100 <= reference * pct;
}

/* A sampled ray with no coherent target surface is not a measured distance.
 * Keep the last measurement for proximity and jump checks, never for picking. */
static bool EchoExpired(uint32_t now)
{
  return run.echo_gap && now - run.echo_start >= run.echo_limit;
}

/* Turning can change the lidar surface without moving closer to the box.
 * Start a new reference on a change of motion, never on each motor pulse. */
static void TrackProgress(bool turning, int err, uint32_t now)
{
  if (!run.moved || run.turning != turning) {
    run.turning = turning;
    run.best_mm = UINT16_MAX;
    run.best_error = err;
    run.progress = now;
  }
  if (turning) {
    if (err + TURN_PROGRESS_X <= run.best_error) {
      run.best_error = err;
      run.progress = now;
    }
  } else if (run.range && run.range + 20 <= run.best_mm) {
    run.best_mm = run.range;
    run.progress = now;
  }
}

void Vision_Process(uint32_t now)
{
  if (!Vision_Active()) return;
  if (run.phase == PICK) {
    /* The arm itself can occlude both sensors. No chassis restart. */
    if (!Arm_IsBusy()) {
      run.phase = DONE;
      run.reason = "sequence_finished";
    }
    return;
  }
  const RpScan *scan = Lidar_FreshScan(now);
  bool radar = scan && now - scan->completed_ms <= SENSOR_MS && scan->period_ms <= SENSOR_MS;
  if (run.phase == WATCH) {
    if (radar) {
      bool covered = Measure(scan, cam.angle10);
      run.reason = !Fresh(now) ? "wait_camera" : !covered ? "scan_gap" :
                   !run.range ? "no_echo" : "observe";
    } else {
      run.range = run.nearest = 0;
      run.reason = "wait_lidar";
    }
    return;
  }
  if (now - run.start >= TASK_MS) { Fail("task_timeout"); return; }
  if (run.pick && !ArmReady()) { Fail("arm_not_ready"); return; }
  if (!run.acquired && now - run.start >= WAIT_MS) { Fail("acquire_timeout"); return; }
  bool missing = run.misses != 0;
  bool grace = missing && now - run.last_capture <= SENSOR_MS;
  if (!radar || (!grace && !Fresh(now)) || run.locks < 3) {
    Brake(now);
    run.stable = run.pairs = 0;
    run.reason = !radar ? "wait_lidar" : "wait_camera";
    if (run.moved) Fail(!radar ? "lidar_lost" : "vision_lost");
    return;
  }

  if (run.pulsing && (now - run.pulse_start >= run.pulse_ms || TurnReached(now))) {
    Brake(now);
    run.settling = true;
  }
  if (run.settling && now - run.stopped >= PULSE_SETTLE_MS &&
      now - run.stopped >= now - run.last_capture) run.settling = false;
  if (run.moved && run.phase != VERIFY &&
      now - run.progress >= (run.turning ? TURN_PROGRESS_MS : DRIVE_PROGRESS_MS)) {
    Fail(run.turning ? "turn_no_progress" : "no_progress");
    return;
  }
  if (run.echo_launch && now - run.echo_start >= ECHO_LAUNCH_MS) run.echo_launch = false;
  if (run.phase == APPROACH && !missing && !run.echo_launch &&
      abs(cam.error) > (run.echo_gap ? CENTER_NO_ECHO : CENTER_FAR)) Brake(now);
  if (run.phase == VERIFY && abs(cam.error) > CENTER_FINE) run.stable = 0;
  if (cam.lock == 1 && (!run.acquired || !run.last_echo || run.last_echo > run.goal + NEAR_MM)) {
    Fail("partial_far");
    return;
  }
  bool new_scan = !run.have_scan || scan->frame_id != run.last_frame;
  if (!new_scan && !missing) {
    if (EchoExpired(now)) Fail("echo_timeout");
    return;
  }
  uint16_t previous_mm = run.last_echo;
  if (new_scan) {
    run.have_scan = true;
    run.last_frame = scan->frame_id;
    if (!Measure(scan, run.last_angle10)) { Fail("scan_gap"); return; }
  }
  if (run.nearest && run.nearest < run.goal - PICK_TOL_MM) { Fail("too_close"); return; }
  if (run.moved && previous_mm && run.range > previous_mm + 100U + previous_mm / 8U) {
    Fail("range_jump");
    return;
  }
  if (!run.range) {
    run.stable = 0;
    if (missing) { Fail("no_echo"); return; }
    if (!run.echo_gap) {
      run.echo_gap = true;
      run.echo_start = now;
      run.echo_limit = ECHO_GAP_MS;
    }
    if ((previous_mm && previous_mm <= run.goal + 500U) ||
        (run.nearest && run.nearest <= run.goal + 500U)) run.echo_limit = ECHO_CAUTION_MS;
    if (EchoExpired(now)) { Fail("echo_timeout"); return; }
    /* Measure confirmed coverage: even a whole turn of sampled zeroes is
     * allowed. A missing scan, nearby return or lost camera is not. */
    if (cam.lock != 2 ||
        (run.width && cam.width * (run.goal + NEAR_MM) >= run.width * run.goal) ||
        (previous_mm && previous_mm <= run.goal + NEAR_MM) ||
        (run.nearest && run.nearest <= run.goal + NEAR_MM) ||
        run.phase == VERIFY) {
      Brake(now);
      run.echo_launch = false;
      run.reason = "wait_echo";
      return;
    }
  } else if ((!missing && !GoodWidth()) || (run.nearest && run.nearest + 50 < run.range && run.nearest < 350)) {
    Brake(now);
    run.stable = run.pairs = 0;
    run.reason = "range_mismatch";
    if (run.moved) Fail(run.reason);
    return;
  } else {
    run.last_echo = run.range;
    run.echo_gap = false;
    run.echo_launch = false;
  }
  if (missing) {
    /* Only preserve an existing straight drive. No blind start, steering,
     * extra creep pulse or votes towards picking on a missing image. */
    if (run.phase == APPROACH && MX1919_GetTarget(0) == FORWARD_PWM && MX1919_GetTarget(1) == FORWARD_PWM &&
        run.range > run.goal + NEAR_MM && run.nearest > run.goal + NEAR_MM) {
      run.reason = "vision_hold";
    } else {
      if (run.pulsing) run.settling = true;
      Brake(now);
      run.reason = "relock";
    }
    return;
  }
  /* New range votes need distinct camera frames as well as distinct scans. */
  if (run.pairs && run.last_seq == cam.seq) {
    /* React to a close echo even if the camera has not delivered a new vote. */
    if (run.range && run.range <= run.goal + NEAR_MM) Brake(now);
    return;
  }
  run.last_seq = cam.seq;
  if (run.pairs < 2) ++run.pairs;
  if (run.pairs < 2) { run.reason = "confirm"; return; }
  run.acquired = true;
  if (!run.moved && run.echo_gap) {
    run.echo_start = now;
    run.echo_launch = !run.nearest && !run.last_echo;
  }
  int gap = (int)run.range - run.goal;
  int err = abs(cam.error);
  /* Leave headroom for lateral error to grow during the final step. */
  bool far = run.echo_gap || gap > NEAR_MM;
  bool aligned = run.echo_launch || err <= (run.echo_gap ? CENTER_NO_ECHO : far ? CENTER_FAR : CENTER_CREEP);

  if (run.range && gap <= PICK_TOL_MM) {
    Brake(now);
    run.settling = false;
    if (err > CENTER_FINE) { Fail("off_center"); return; }
    unsigned front = RangeAt(scan, 0, 1);
    if (!front || abs((int)front - run.goal) > PICK_TOL_MM ||
        abs((int)front - run.range) > 8 || cam.width < 40) {
      Fail("front_mismatch");
      return;
    }
    run.phase = VERIFY;
    run.reason = "settle";
    if (now - run.stopped < STOP_SETTLE_MS || now - run.stopped < now - run.last_capture) {
      run.stable = 0;
      return;
    }
    if (run.stable && abs((int)run.range - run.stable_mm) > 5) run.stable = 0;
    if (!run.stable) run.stable_mm = run.range;
    if (++run.stable < 3) return;
    if (!run.pick) {
      run.phase = DOCKED;
      run.reason = "aligned";
    } else if (Arm_Pick(now) == ARM_OK) {
      run.phase = PICK;
      run.reason = "arm_pick";
    } else Fail("arm_rejected");
    return;
  }

  run.stable = 0;
  if (run.phase == VERIFY && now - run.stopped < STOP_SETTLE_MS) return;
  if (run.pulsing || run.settling) return;
  if (run.phase == APPROACH && (!aligned || !far)) {
    Brake(now);
    run.settling = true;
    run.phase = CREEP;
    run.reason = "coast";
    return;
  }
  TrackProgress(!aligned, err, now);
  run.moved = true;
  if (!aligned) {
    /* Short one-wheel pivots, then wait for a scan after coasting. */
    unsigned ms = err > 600 ? 250U : err > 350 ? 180U : err > 200 ? 130U : 100U;
    run.phase = ALIGN;
    run.reason = cam.error > 0 ? "right" : "left";
    StartTurn(now);
    Pulse(cam.error > 0 ? TURN_PWM : 0, cam.error < 0 ? TURN_PWM : 0, ms, now);
  } else if (far) {
    run.phase = APPROACH;
    run.reason = run.echo_gap ? "echo_forward" : "forward";
    MX1919_StartDuty(FORWARD_PWM, FORWARD_PWM);
  } else {
    run.phase = CREEP;
    run.reason = "step";
    Pulse(FORWARD_PWM, FORWARD_PWM, gap > 100 ? 100U : gap > 45 ? 55U : 30U, now);
  }
}

void Vision_Status(char *out, size_t size, uint32_t now)
{
  (void)snprintf(out, size,
    "DATA VISION state=%s reason=%s seq=%u lock=%d fresh=%u x=%d bearing_ddeg=%d width_px=%d "
    "range_mm=%u nearest_mm=%u goal_mm=%u stable=%u pwm=%d,%d misses=%u missed_total=%u age_ms=%u rx_ms=%lu\r\n",
    names[run.phase], run.reason ? run.reason : "idle", (unsigned)cam.seq, cam.lock,
    (unsigned)Fresh(now), cam.error, cam.angle10, cam.width, (unsigned)run.range,
    (unsigned)run.nearest, (unsigned)run.goal, run.stable,
    (int)MX1919_GetApplied(0U), (int)MX1919_GetApplied(1U), run.misses, run.missed_total,
    (unsigned)cam.age, (unsigned long)(cam.valid ? now - cam.rx : 0U));
}
