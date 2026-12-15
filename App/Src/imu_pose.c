#include "imu_pose.h"
#include <math.h>

#define GRAVITY_COUNTS 16384.0f
#define GYRO_COUNTS_PER_DPS 131.0f
#define SAMPLE_GAP_MS 150U
#define CAL_TIMEOUT_MS 8000U
#define STILL_SAMPLES 20U
#define FORWARD_SAMPLES 3U
#define REST_SAMPLES 3U
#define PUSH_COUNTS (0.06f * GRAVITY_COUNTS)
#define REST_COUNTS (0.03f * GRAVITY_COUNTS)
#define AUTO_WINDOW_MS 350U
#define AUTO_CAPACITY 36U /* 100 Hz, including the end points */
#define AUTO_MIN_G 0.006f
#define AUTO_CLIP_G 0.080f
#define AUTO_MIN_DV_MM_S 38.0f
#define AUTO_MIN_COHERENCE 0.72f
#define LAUNCH_MIN_DV_MM_S 15.0f
#define LAUNCH_MIN_COHERENCE 0.50f

typedef struct {float x, y, z;} Vector;
typedef enum { IDLE, STILL, FORWARD, READY, FAILED, CANCELLED } Calibration;
typedef enum { NONE, WAIT_PUSH, PUSH_UNSTABLE, STILL_ACCEL, STILL_GYRO, IMU_GAP, WEAK_PUSH, TURNING } Detail;

static Calibration calibration;
static Detail detail;
static uint32_t calibration_start, sample_ms;
static unsigned count, rest_count;
static Vector acc_mean, gyro_mean, push_sum;
static Vector up, forward, left, gyro_bias, launch_axis;
static bool up_known, forward_known, have_sample, yaw_valid, wait_for_rest, auto_forward;
static float yaw_deg, yaw_rate, forward_mg, left_mg;
static struct { Vector dv; float weight; uint32_t ms; } window[AUTO_CAPACITY];
static unsigned next_slot, window_size;
static float peak_dv, peak_coherence;

static bool LaunchDetected(float dv, float coherence)
{
  return dv >= LAUNCH_MIN_DV_MM_S && coherence >= LAUNCH_MIN_COHERENCE;
}

static Vector Add(Vector a, Vector b) { return (Vector){a.x + b.x, a.y + b.y, a.z + b.z}; }
static Vector Subtract(Vector a, Vector b) { return (Vector){a.x - b.x, a.y - b.y, a.z - b.z}; }
static Vector Scale(Vector a, float n) { return (Vector){a.x * n, a.y * n, a.z * n}; }
static float Dot(Vector a, Vector b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static float Length(Vector a) { return sqrtf(Dot(a, a)); }

static Vector Cross(Vector a, Vector b)
{
  return (Vector){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static Vector Accel(const MPU6050_RawData *sample)
{
  return (Vector){sample->accel_x, sample->accel_y, sample->accel_z};
}

static Vector Gyro(const MPU6050_RawData *sample)
{
  return (Vector){sample->gyro_x, sample->gyro_y, sample->gyro_z};
}

static Vector Horizontal(Vector v) { return Subtract(v, Scale(up, Dot(up, v))); }

static void Begin(Calibration phase, uint32_t now)
{
  calibration = phase;
  detail = phase == FORWARD ? WAIT_PUSH : NONE;
  calibration_start = now;
  count = 0U;
  rest_count = 0U;
  push_sum = (Vector){0};
  wait_for_rest = false;
  auto_forward = false;
  next_slot = window_size = 0U;
  peak_dv = peak_coherence = 0.0f;
}

void ImuPose_CalibrateStill(uint32_t now) { Begin(STILL, now); }

bool ImuPose_CalibrateForward(uint32_t now)
{
  if (!up_known || !have_sample || now - sample_ms > SAMPLE_GAP_MS) return false;
  Begin(FORWARD, now);
  return true;
}

void ImuPose_CalibrateForwardAuto(uint32_t now)
{
  Begin(FORWARD, now);
  auto_forward = true;
}

bool ImuPose_AutoActive(void) { return auto_forward && calibration == FORWARD; }

void ImuPose_EndAuto(void)
{
  /* Keep the diagnostic after the controller's shorter timeout. */
  if (ImuPose_AutoActive()) calibration = FAILED;
}

bool ImuPose_IsCalibrating(void) { return calibration == STILL || calibration == FORWARD; }

void ImuPose_CancelCalibration(void)
{
  if (ImuPose_IsCalibrating()) {
    calibration = CANCELLED;
    detail = NONE;
  }
}

static void SetStillReference(Vector accel, Vector gyro)
{
  up = Scale(accel, 1.0f / Length(accel));
  gyro_bias = gyro;
  up_known = true;
  forward_known = false;
  forward_mg = left_mg = 0.0f;
  peak_dv = peak_coherence = 0.0f;
  yaw_deg = yaw_rate = 0.0f;
  yaw_valid = true;
  calibration = READY;
  detail = NONE;
}

void ImuPose_SetStillReference(const MPU6050_RawData *reference)
{
  SetStillReference(Accel(reference), Gyro(reference));
}

bool ImuPose_RefreshStillReference(const MPU6050_RawData *reference)
{
  Vector old_up = up;
  bool reuse = forward_known;
  ImuPose_SetStillReference(reference);
  /* Reuse a mounted axis only for small changes (<5 degrees) in level. */
  if (!reuse || Dot(old_up, up) < 0.996195f) return false;
  Vector projected = Horizontal(forward);
  forward = Scale(projected, 1.0f / Length(projected));
  left = Cross(up, forward);
  forward_known = true;
  return true;
}

static void CalibrateStill(Vector accel, Vector gyro)
{
  float g = Length(accel);
  if (g < 0.8f * GRAVITY_COUNTS || g > 1.2f * GRAVITY_COUNTS ||
      (count != 0U && Length(Subtract(accel, acc_mean)) > 0.05f * GRAVITY_COUNTS)) {
    count = 0U;
    detail = STILL_ACCEL;
    return;
  }
  if (Length(gyro) > 8.0f * GYRO_COUNTS_PER_DPS) {
    count = 0U;
    detail = STILL_GYRO;
    return;
  }
  if (count++ == 0U) {
    acc_mean = accel;
    gyro_mean = gyro;
  } else {
    acc_mean = Add(acc_mean, Scale(Subtract(accel, acc_mean), 1.0f / count));
    gyro_mean = Add(gyro_mean, Scale(Subtract(gyro, gyro_mean), 1.0f / count));
  }
  if (count != STILL_SAMPLES) return;

  SetStillReference(acc_mean, gyro_mean);
}

static void RejectPush(Detail reason)
{
  count = 0U;
  rest_count = 0U;
  push_sum = (Vector){0};
  wait_for_rest = true;
  detail = reason;
}

static void AcceptForward(Vector direction)
{
  forward = Scale(direction, 1.0f / Length(direction));
  left = Cross(up, forward);
  forward_known = true;
  calibration = READY;
  detail = NONE;
}

static void AutoForward(Vector accel, float rate, uint32_t elapsed)
{
  /* Integrate only the horizontal launch pulse, never the whole trip.
   * A late first read must not include time before the start command. */
  uint32_t age = sample_ms - calibration_start;
  if (elapsed > age) elapsed = age;
  if (!elapsed) return;
  if (elapsed > 50U) elapsed = 50U;
  Vector horizontal = Horizontal(accel);
  float g = Length(horizontal) / GRAVITY_COUNTS;
  if (fabsf(rate) > 15.0f || fabsf(Dot(accel, up) / GRAVITY_COUNTS - 1.0f) > 0.25f) {
    detail = fabsf(rate) > 15.0f ? TURNING : PUSH_UNSTABLE;
    return;
  }
  if (g < AUTO_MIN_G) return;

  /* g * 9.80665 * milliseconds gives mm/s. Clip wheel shocks. */
  float weight = fminf(g, AUTO_CLIP_G) * 9.80665f * elapsed;
  window[next_slot].dv = Scale(horizontal, weight / (g * GRAVITY_COUNTS));
  window[next_slot].weight = weight;
  window[next_slot].ms = sample_ms;
  next_slot = (next_slot + 1U) % AUTO_CAPACITY;
  if (window_size < AUTO_CAPACITY) ++window_size;

  Vector sum = {0};
  float total = 0.0f, largest = 0.0f;
  unsigned used = 0U;
  for (unsigned i = 0U; i < window_size; ++i) {
    unsigned k = (next_slot + AUTO_CAPACITY - 1U - i) % AUTO_CAPACITY;
    if (sample_ms - window[k].ms >= AUTO_WINDOW_MS) break;
    sum = Add(sum, window[k].dv);
    total += window[k].weight;
    largest = fmaxf(largest, window[k].weight);
    ++used;
  }
  /* A single spike must not establish either an axis or motion evidence. */
  if (used < FORWARD_SAMPLES || largest > total * 0.5f) {
    detail = WEAK_PUSH;
    return;
  }
  float dv = Length(sum), coherence = dv / total;
  /* Do not let a later burst of vibration displace a coherent launch. */
  bool qualified = LaunchDetected(dv, coherence);
  bool previous = LaunchDetected(peak_dv, peak_coherence);
  bool aligned = dv >= AUTO_MIN_DV_MM_S && coherence >= AUTO_MIN_COHERENCE;
  if (aligned || (qualified && !previous) || (qualified == previous && dv > peak_dv)) {
    peak_dv = dv;
    peak_coherence = coherence;
    if (qualified) launch_axis = Scale(sum, 1.0f / dv);
  }
  if (coherence < AUTO_MIN_COHERENCE) detail = PUSH_UNSTABLE;
  else if (dv < AUTO_MIN_DV_MM_S) detail = WEAK_PUSH;
  else AcceptForward(sum);
}

bool ImuPose_GetTravelAxis(float axis[3])
{
  if (!forward_known && !(auto_forward && LaunchDetected(peak_dv, peak_coherence))) return false;
  Vector v = forward_known ? forward : launch_axis;
  axis[0] = v.x;
  axis[1] = v.y;
  axis[2] = v.z;
  return true;
}

static void CalibrateForward(Vector accel, float rate)
{
  /* Use the first straight acceleration pulse from rest, before braking. */
  Vector horizontal = Horizontal(accel);
  float magnitude = Length(horizontal);
  if (wait_for_rest) {
    /* Wait for quiet samples before accepting another push. */
    if (magnitude > REST_COUNTS || fabsf(rate) > 5.0f) {
      rest_count = 0U;
    } else if (++rest_count == REST_SAMPLES) {
      wait_for_rest = false;
    }
    return;
  }
  if (fabsf(rate) > 10.0f ||
      (count != 0U && Dot(horizontal, push_sum) < 0.8f * magnitude * Length(push_sum))) {
    RejectPush(PUSH_UNSTABLE);
    return;
  }
  if (magnitude < PUSH_COUNTS) {
    if (count != 0U) RejectPush(PUSH_UNSTABLE);
    return;
  }
  push_sum = Add(push_sum, horizontal);
  if (++count != FORWARD_SAMPLES) return;
  AcceptForward(push_sum);
}

void ImuPose_Process(uint32_t now)
{
  if (ImuPose_IsCalibrating() && now - calibration_start >= CAL_TIMEOUT_MS) {
    calibration = FAILED;
    if (!have_sample || now - sample_ms > SAMPLE_GAP_MS) detail = IMU_GAP;
  }
  if (have_sample && now - sample_ms > SAMPLE_GAP_MS) yaw_valid = false;

  MPU6050_RawData sample;
  uint32_t age;
  if (!MPU6050_GetSample(now, &sample, &age) || age > SAMPLE_GAP_MS) return;
  uint32_t measured = now - age;
  if (have_sample && measured == sample_ms) return;
  uint32_t elapsed = have_sample ? measured - sample_ms : 0U;
  sample_ms = measured;
  have_sample = true;
  if (elapsed > SAMPLE_GAP_MS) {
    yaw_valid = false;
    if (calibration == STILL) {
      count = 0U;
      detail = IMU_GAP;
    }
    if (ImuPose_AutoActive()) {
      detail = IMU_GAP;
      ImuPose_EndAuto();
    } else if (calibration == FORWARD) RejectPush(IMU_GAP);
  }

  Vector accel = Accel(&sample), gyro = Gyro(&sample);
  float rate = Dot(Subtract(gyro, gyro_bias), up) / GYRO_COUNTS_PER_DPS;
  if (yaw_valid) yaw_deg = remainderf(yaw_deg + (yaw_rate + rate) * (elapsed * 0.0005f), 360.0f);
  yaw_rate = rate;
  if ((int32_t)(measured - calibration_start) >= 0) {
    if (calibration == STILL) CalibrateStill(accel, gyro);
    if (ImuPose_AutoActive()) AutoForward(accel, rate, elapsed);
    else if (calibration == FORWARD) CalibrateForward(accel, rate);
  }
  if (forward_known) {
    forward_mg = Dot(accel, forward) * (1000.0f / GRAVITY_COUNTS);
    left_mg = Dot(accel, left) * (1000.0f / GRAVITY_COUNTS);
  }
}

ImuPoseStatus ImuPose_GetStatus(uint32_t now)
{
  static const char *const names[] = {"idle", "still", "forward", "ready", "failed", "cancelled"};
  static const char *const details[] = {
    "none", "wait_push", "push_unstable", "still_accel", "still_gyro", "imu_gap", "weak_push", "turning"
  };
  bool fresh = have_sample && now - sample_ms <= SAMPLE_GAP_MS;
  return (ImuPoseStatus){
    .calibration = names[calibration], .detail = details[detail],
    .up_known = up_known, .forward_known = forward_known,
    .yaw_valid = yaw_valid && fresh, .fresh = fresh,
    .launch_detected = LaunchDetected(peak_dv, peak_coherence),
    .peak_dv_mm_s = (uint32_t)lroundf(peak_dv), .coherence_pct = (uint32_t)lroundf(peak_coherence * 100.0f),
    .yaw_cdeg = (int32_t)lroundf(yaw_deg * 100.0f), .yaw_rate_mdps = (int32_t)lroundf(yaw_rate * 1000.0f),
    .forward_mg = (int32_t)lroundf(forward_mg), .left_mg = (int32_t)lroundf(left_mg),
    .up_z_milli = (int32_t)lroundf(up.z * 1000.0f)
  };
}

static int16_t Counts(float value)
{
  return (int16_t)lroundf(fminf(fmaxf(value, INT16_MIN), INT16_MAX));
}

void ImuPose_TransformSample(MPU6050_RawData *sample)
{
  if (!up_known) return;
  Vector gyro = Subtract(Gyro(sample), gyro_bias);
  sample->gyro_z = Counts(Dot(gyro, up));
  if (!forward_known) return;
  Vector accel = Accel(sample);
  sample->accel_x = Counts(Dot(accel, forward));
  sample->accel_y = Counts(Dot(accel, left));
  sample->accel_z = Counts(Dot(accel, up));
  sample->gyro_x = Counts(Dot(gyro, forward));
  sample->gyro_y = Counts(Dot(gyro, left));
}
