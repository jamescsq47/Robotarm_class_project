#include "avoid.h"
#include "lidar_link.h"
#include "mpu6050.h"
#include "mx1919.h"
#include <math.h>

#define RAD_PER_DEG 0.01745329252f
#define HALF_LENGTH_MM 125.0f
#define HALF_WIDTH_MM 100.0f
#define LIDAR_FORWARD_MM (HALF_LENGTH_MM - 50.0f)
#define SAFETY_MM 100.0f
/* Covers discrete poses and the 1-degree radar binning in the local corridor. */
#define GEOMETRY_MARGIN_MM 20.0f
#define LOOKAHEAD_MM 450U
#define STRAIGHT_LOOKAHEAD_MM 900U
#define PATH_STEP_MM 15U
#define ARC_RADIUS_MM 650.0f
#define SCAN_MAX_AGE_MS 250U
#define IMU_MAX_AGE_MS 150U
#define START_TIMEOUT_MS 8000U
#define BIAS_SAMPLES 20U
#define STRAIGHT_DUTY 50
#define INNER_DUTY 37
#define FRONT_RAYS 181U

typedef enum { IDLE, CALIBRATING, WAIT_RADAR, DRIVING, BLOCKED, RADAR_LOST, IMU_LOST } State;
typedef enum { STRAIGHT, LEFT, RIGHT, PATH_COUNT } Path;

/* For each path and bearing, the farthest point reached by the safety
 * envelope. A separate limit for the starting footprint identifies newly
 * swept space, where the scan must provide evidence of clearance. */
static uint16_t start_limit[FRONT_RAYS], limit[PATH_COUNT][FRONT_RAYS];
static State state;
static Path previous_path;
static uint32_t started_ms, sample_ms, frame_id;
static bool has_sample;
static unsigned bias_count;
static float bias_x, bias_y, bias_z;
static float heading, target_heading, velocity_x, velocity_y, distance;
static float previous_ax, previous_ay, previous_yaw_rate;

static uint16_t RayLimit(float px, float py, float dx, float dy)
{
  const float half_x = HALF_LENGTH_MM + SAFETY_MM + GEOMETRY_MARGIN_MM;
  const float half_y = HALF_WIDTH_MM + SAFETY_MM + GEOMETRY_MARGIN_MM;
  float enter = 0.0f, exit = 2000.0f;
  const float origin[] = {px, py}, ray[] = {dx, dy}, half[] = {half_x, half_y};
  for (unsigned i = 0; i < 2U; ++i) {
    if (fabsf(ray[i]) < 0.00001f) {
      if (fabsf(origin[i]) > half[i]) return 0U;
      continue;
    }
    float a = (-half[i] - origin[i]) / ray[i];
    float b = (half[i] - origin[i]) / ray[i];
    enter = fmaxf(enter, fminf(a, b));
    exit = fminf(exit, fmaxf(a, b));
  }
  return enter <= exit ? (uint16_t)(exit + 1.0f) : 0U;
}

void Avoid_Init(void)
{
  for (unsigned i = 0; i < FRONT_RAYS; ++i) {
    /* RPLIDAR C1 bearings increase clockwise. Chassis +y points left. */
    float angle = (90.0f - (float)i) * RAD_PER_DEG;
    start_limit[i] = RayLimit(LIDAR_FORWARD_MM, 0.0f, cosf(angle), sinf(angle));
    for (unsigned path = 0; path < PATH_COUNT; ++path) limit[path][i] = start_limit[i];
  }
  for (unsigned path = 0; path < PATH_COUNT; ++path) {
    unsigned horizon = path == STRAIGHT ? STRAIGHT_LOOKAHEAD_MM : LOOKAHEAD_MM;
    for (unsigned travel = PATH_STEP_MM; travel <= horizon; travel += PATH_STEP_MM) {
      float turn = path == STRAIGHT ? 0.0f : (float)travel / ARC_RADIUS_MM;
      float side = path == RIGHT ? -1.0f : 1.0f;
      float x = path == STRAIGHT ? (float)travel : ARC_RADIUS_MM * sinf(turn);
      float y = side * ARC_RADIUS_MM * (1.0f - cosf(turn));
      float h = side * turn, c = cosf(h), s = sinf(h);
      float rx = LIDAR_FORWARD_MM - x;
      for (unsigned i = 0; i < FRONT_RAYS; ++i) {
        float angle = (90.0f - (float)i) * RAD_PER_DEG - h;
        uint16_t reach = RayLimit(c * rx - s * y, -s * rx - c * y, cosf(angle), sinf(angle));
        if (reach > limit[path][i]) limit[path][i] = reach;
      }
    }
  }
}

static uint16_t ReadRay(const RpScan *scan, unsigned ray)
{
  return scan->distance_mm[(ray + RP_BINS - 90U) % RP_BINS];
}

static bool PathClear(Path path, const RpScan *scan, uint16_t *space)
{
  *space = UINT16_MAX;
  for (unsigned i = 0; i < FRONT_RAYS; ++i) {
    uint16_t reach = limit[path][i];
    uint16_t measured = ReadRay(scan, i);
    if (measured != 0U && measured <= reach) return false;
    if (reach <= start_limit[i]) continue;
    if (measured == 0U) {
      /* Bridge only a few missing one-degree bins with valid measurements
       * on both sides. An unsupported direction remains unknown. */
      unsigned left = i, right = i;
      while (left > 0U && i - left < 3U && ReadRay(scan, left) == 0U) --left;
      while (right + 1U < FRONT_RAYS && right - i < 3U && ReadRay(scan, right) == 0U) ++right;
      uint16_t a = ReadRay(scan, left), b = ReadRay(scan, right);
      measured = a < b ? a : b;
      if (measured <= reach) return false;
    }
    uint16_t slack = measured - reach;
    if (slack < *space) *space = slack;
  }
  return true;
}

static float Wrap(float radians)
{
  const float pi = 180.0f * RAD_PER_DEG;
  if (radians > pi) return radians - 2.0f * pi;
  if (radians < -pi) return radians + 2.0f * pi;
  return radians;
}

static bool ChoosePath(const RpScan *scan, Path *chosen)
{
  float error = Wrap(target_heading - heading) / RAD_PER_DEG;
  float best = -100000.0f;
  bool found = false;
  uint16_t straight_space;
  bool straight_clear = PathClear(STRAIGHT, scan, &straight_space);
  if (!straight_clear && previous_path != STRAIGHT) {
    uint16_t space;
    if (PathClear(previous_path, scan, &space)) {
      *chosen = previous_path;
      return true;
    }
  }
  for (unsigned path = 0; path < PATH_COUNT; ++path) {
    uint16_t space;
    if (path == STRAIGHT) {
      if (!straight_clear) continue;
      space = straight_space;
    } else if (!PathClear((Path)path, scan, &space)) {
      continue;
    }
    /* Score a short piece of the path for heading, reserve full lookahead
     * for the obstacle check. Prefer continuing the same side in a tie. */
    float change = path == LEFT ? 18.0f : (path == RIGHT ? -18.0f : 0.0f);
    float score = -fabsf(error - change);
    if (path != STRAIGHT) score -= 2.0f;
    if (path == previous_path) score += 1.5f;
    score += .004f * fminf(space, 500.0f);
    if (!found || score > best) {
      best = score;
      *chosen = (Path)path;
      found = true;
    }
  }
  return found;
}

static void Halt(State next)
{
  MX1919_Stop();
  state = next;
}

void Avoid_Start(int16_t heading_deg, uint32_t now)
{
  state = CALIBRATING;
  started_ms = now;
  bias_count = 0U;
  bias_x = bias_y = bias_z = 0.0f;
  heading = distance = velocity_x = velocity_y = 0.0f;
  previous_ax = previous_ay = previous_yaw_rate = 0.0f;
  target_heading = heading_deg * RAD_PER_DEG;
  has_sample = false;
  previous_path = STRAIGHT;
  if (Lidar_FreshScan(now) == NULL) Lidar_Request(true);
}

bool Avoid_IsActive(void)
{
  return state == CALIBRATING || state == WAIT_RADAR || state == DRIVING;
}

void Avoid_Stop(void)
{
  if (Avoid_IsActive()) Halt(IDLE);
}

static void Integrate(const MPU6050_RawData *imu, float dt)
{
  float yaw_rate = (imu->gyro_z - bias_z) * (RAD_PER_DEG / 131.0f);
  float turn = (previous_yaw_rate + yaw_rate) * (0.5f * dt);
  float mid = heading + 0.5f * turn;
  heading = Wrap(heading + turn);
  previous_yaw_rate = yaw_rate;

  /* Flat-floor estimate. The stationary average subtracts horizontal gravity
   * leakage and zero offset at startup. Distance never enters ChoosePath. */
  float ax = (imu->accel_x - bias_x) * (9.80665f / 16384.0f);
  float ay = (imu->accel_y - bias_y) * (9.80665f / 16384.0f);
  if (fabsf(ax) < 0.06f) ax = 0.0f;
  if (fabsf(ay) < 0.06f) ay = 0.0f;
  float c = cosf(mid), s = sinf(mid);
  float wx = c * ax - s * ay, wy = s * ax + c * ay;
  float speed = sqrtf(velocity_x * velocity_x + velocity_y * velocity_y);
  velocity_x += (previous_ax + wx) * (0.5f * dt);
  velocity_y += (previous_ay + wy) * (0.5f * dt);
  float next_speed = sqrtf(velocity_x * velocity_x + velocity_y * velocity_y);
  distance += (speed + next_speed) * (0.5f * dt);
  previous_ax = wx;
  previous_ay = wy;
}

void Avoid_Process(uint32_t now)
{
  if (!Avoid_IsActive()) return;
  MPU6050_RawData imu;
  uint32_t age;
  bool imu_ready = MPU6050_GetSample(now, &imu, &age) && age <= IMU_MAX_AGE_MS;
  if (!imu_ready) {
    if (state == DRIVING || now - started_ms >= START_TIMEOUT_MS) Halt(IMU_LOST);
    return;
  }
  uint32_t measured_ms = now - age;
  if ((!has_sample && (int32_t)(measured_ms - started_ms) >= 0) ||
      (has_sample && measured_ms != sample_ms)) {
    uint32_t elapsed = has_sample ? measured_ms - sample_ms : 0U;
    sample_ms = measured_ms;
    has_sample = true;
    if (state == CALIBRATING) {
      if (fabsf(imu.gyro_z) > 5.0f * 131.0f ||
          (bias_count != 0U && (elapsed > IMU_MAX_AGE_MS ||
           fabsf(imu.accel_x - bias_x) > 400.0f ||
           fabsf(imu.accel_y - bias_y) > 400.0f))) {
        bias_count = 0U;
      } else {
        ++bias_count;
        bias_x += (imu.accel_x - bias_x) / bias_count;
        bias_y += (imu.accel_y - bias_y) / bias_count;
        bias_z += (imu.gyro_z - bias_z) / bias_count;
        if (bias_count == BIAS_SAMPLES) state = WAIT_RADAR;
      }
    } else if (state == DRIVING) {
      if (elapsed > IMU_MAX_AGE_MS) {
        Halt(IMU_LOST);
        return;
      }
      Integrate(&imu, elapsed * 0.001f);
    }
  }
  if (state == CALIBRATING) {
    if (now - started_ms >= START_TIMEOUT_MS) Halt(IMU_LOST);
    return;
  }
  const RpScan *scan = Lidar_FreshScan(now);
  if (scan == NULL || now - scan->completed_ms > SCAN_MAX_AGE_MS ||
      scan->period_ms > SCAN_MAX_AGE_MS) {
    if (state == DRIVING || now - started_ms >= START_TIMEOUT_MS) Halt(RADAR_LOST);
    return;
  }
  if (state == DRIVING && frame_id == scan->frame_id) return;
  frame_id = scan->frame_id;
  Path path;
  if (!ChoosePath(scan, &path)) {
    Halt(BLOCKED);
    return;
  }
  MX1919_SetDuty(path == LEFT ? INNER_DUTY : STRAIGHT_DUTY,
                 path == RIGHT ? INNER_DUTY : STRAIGHT_DUTY);
  previous_path = path;
  state = DRIVING;
}

AvoidStatus Avoid_GetStatus(void)
{
  static const char *const names[] = {
    "idle", "calibrating", "wait_radar", "driving", "blocked", "radar_lost", "imu_lost"
  };
  return (AvoidStatus){names[state], (int32_t)roundf(heading / RAD_PER_DEG),
                       (int32_t)roundf(target_heading / RAD_PER_DEG),
                       (uint32_t)fminf(distance * 1000.0f, 4000000000.0f)};
}
