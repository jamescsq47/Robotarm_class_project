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
#define AUTO_PUSH_COUNTS (0.02f * GRAVITY_COUNTS)
#define AUTO_REST_COUNTS (0.01f * GRAVITY_COUNTS)

typedef struct {float x, y, z;} Vector;
typedef enum { IDLE, STILL, FORWARD, READY, FAILED, CANCELLED } Calibration;
typedef enum { NONE, WAIT_PUSH, PUSH_UNSTABLE, STILL_ACCEL, STILL_GYRO, IMU_GAP } Detail;

static Calibration calibration;
static Detail detail;
static uint32_t calibration_start, sample_ms;
static unsigned count, rest_count;
static Vector acc_mean, gyro_mean, push_sum;
static Vector up, forward, left, gyro_bias;
static bool up_known, forward_known, have_sample, yaw_valid, wait_for_rest, auto_forward;
static float yaw_deg, yaw_rate, forward_mg, left_mg;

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
  yaw_deg = yaw_rate = 0.0f;
  yaw_valid = true;
  calibration = READY;
  detail = NONE;
}

void ImuPose_SetStillReference(const MPU6050_RawData *reference)
{
  SetStillReference(Accel(reference), Gyro(reference));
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

static void CalibrateForward(Vector accel, float rate)
{
  /* Use the first straight acceleration pulse from rest, before braking. */
  Vector horizontal = Horizontal(accel);
  float magnitude = Length(horizontal);
  if (wait_for_rest) {
    /* Wait for quiet samples before accepting another push. */
    if (magnitude > (auto_forward ? AUTO_REST_COUNTS : REST_COUNTS) || fabsf(rate) > 5.0f) {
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
  if (magnitude < (auto_forward ? AUTO_PUSH_COUNTS : PUSH_COUNTS)) {
    if (count != 0U) RejectPush(PUSH_UNSTABLE);
    return;
  }
  push_sum = Add(push_sum, horizontal);
  if (++count != FORWARD_SAMPLES) return;
  forward = Scale(push_sum, 1.0f / Length(push_sum));
  left = Cross(up, forward);
  forward_known = true;
  calibration = READY;
  detail = NONE;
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
    if (calibration == FORWARD) RejectPush(IMU_GAP);
  }

  Vector accel = Accel(&sample), gyro = Gyro(&sample);
  float rate = Dot(Subtract(gyro, gyro_bias), up) / GYRO_COUNTS_PER_DPS;
  if (yaw_valid) yaw_deg = remainderf(yaw_deg + (yaw_rate + rate) * (elapsed * 0.0005f), 360.0f);
  yaw_rate = rate;
  if ((int32_t)(measured - calibration_start) >= 0) {
    if (calibration == STILL) CalibrateStill(accel, gyro);
    if (calibration == FORWARD) CalibrateForward(accel, rate);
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
    "none", "wait_push", "push_unstable", "still_accel", "still_gyro", "imu_gap"
  };
  bool fresh = have_sample && now - sample_ms <= SAMPLE_GAP_MS;
  return (ImuPoseStatus){
    .calibration = names[calibration], .detail = details[detail],
    .up_known = up_known, .forward_known = forward_known,
    .yaw_valid = yaw_valid && fresh, .fresh = fresh,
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
