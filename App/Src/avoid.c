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
#define STRAIGHT_DUTY 25
#define INNER_DUTY 19
#define FRONT_RAYS 181U
#define ARRIVAL_RADIUS_M 0.12f
#define MIN_STRAIGHT_PREVIEW_MM 150.0f
#define PROGRESS_PERIOD_MS 5000U
#define DETOUR_GRACE_MS 5000U
#define MIN_PROGRESS_M 0.025f
#define GOAL_STRAIGHT_DEG 7.0f
#define MAX_DETOUR_M 3.0f

typedef enum {
  IDLE, CALIBRATING, WAIT_RADAR, DRIVING, BLOCKED, RADAR_LOST, IMU_LOST,
  ARRIVED, NO_PROGRESS, GOAL_MISSED
} State;
typedef enum { STRAIGHT, LEFT, RIGHT, PATH_COUNT } Path;

/* For each path and bearing, the farthest point reached by the safety
 * envelope. A separate limit for the starting footprint identifies newly
 * swept space, where the scan must provide evidence of clearance. */
static uint16_t start_limit[FRONT_RAYS], limit[PATH_COUNT][FRONT_RAYS];
static float forward_cos[FRONT_RAYS], side_limit[FRONT_RAYS];
static State state;
static Path previous_path;
static uint32_t started_ms, sample_ms, frame_id;
static bool has_sample;
static unsigned bias_count;
static float bias_x, bias_y, bias_z;
static float heading, target_heading, speed, distance;
static float previous_ax, previous_yaw_rate;
static bool has_goal;
static int16_t goal_x_mm, goal_y_mm;
static float x_m, y_m, remaining, travel_limit, progress_remaining;
static bool detour_grace;
static uint32_t progress_ms;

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
    forward_cos[i] = fmaxf(cosf(angle), 0.00001f);
    side_limit[i] = (HALF_WIDTH_MM + SAFETY_MM + GEOMETRY_MARGIN_MM) /
                    fmaxf(fabsf(sinf(angle)), 0.00001f);
    start_limit[i] = RayLimit(LIDAR_FORWARD_MM, 0.0f, forward_cos[i], sinf(angle));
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
    if (has_goal && path == STRAIGHT && remaining * 1000.0f < STRAIGHT_LOOKAHEAD_MM) {
      float preview = fmaxf(remaining * 1000.0f, MIN_STRAIGHT_PREVIEW_MM);
      float front = preview + HALF_LENGTH_MM + SAFETY_MM + GEOMETRY_MARGIN_MM - LIDAR_FORWARD_MM;
      reach = (uint16_t)(fminf(front / forward_cos[i], side_limit[i]) + 1.0f);
    }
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
  if (has_goal) {
    if (!straight_clear) {
      detour_grace = true;
    } else {
      /* Once the forward corridor opens, rejoin the goal bearing as soon
       * as the corresponding turn is clear. Then finish driving straight. */
      Path toward_goal = error > 0.0f ? LEFT : RIGHT;
      uint16_t space;
      *chosen = fabsf(error) > GOAL_STRAIGHT_DEG && PathClear(toward_goal, scan, &space)
                ? toward_goal : STRAIGHT;
      return true;
    }
  }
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
    float steer_deg = has_goal ? 10.0f : 18.0f;
    float change = path == LEFT ? steer_deg : (path == RIGHT ? -steer_deg : 0.0f);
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

static void Begin(uint32_t now)
{
  state = CALIBRATING;
  started_ms = now;
  bias_count = 0U;
  bias_x = bias_y = bias_z = 0.0f;
  heading = distance = speed = x_m = y_m = 0.0f;
  previous_ax = previous_yaw_rate = 0.0f;
  has_sample = false;
  previous_path = STRAIGHT;
  detour_grace = false;
  if (Lidar_FreshScan(now) == NULL) Lidar_Request(true);
}

void Avoid_Start(int16_t heading_deg, uint32_t now)
{
  has_goal = false;
  target_heading = heading_deg * RAD_PER_DEG;
  Begin(now);
}

static void UpdateGoal(void)
{
  float dx = goal_x_mm * 0.001f - x_m, dy = goal_y_mm * 0.001f - y_m;
  target_heading = atan2f(dy, dx);
  remaining = hypotf(dx, dy);
}

void Avoid_Goto(int16_t x_mm, int16_t y_mm, uint32_t now)
{
  has_goal = true;
  goal_x_mm = x_mm;
  goal_y_mm = y_mm;
  Begin(now);
  UpdateGoal();
  travel_limit = remaining + MAX_DETOUR_M;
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

  /* Estimate forward speed from bias-corrected longitudinal acceleration.
   * Project each increment along the integrated mid-sample heading. */
  float ax = (imu->accel_x - bias_x) * (9.80665f / 16384.0f);
  if (fabsf(ax) < 0.06f) ax = 0.0f;
  float next_speed = fmaxf(0.0f, speed + (previous_ax + ax) * (0.5f * dt));
  float advance = (speed + next_speed) * (0.5f * dt);
  distance += advance;
  x_m += advance * cosf(mid);
  y_m += advance * sinf(mid);
  speed = next_speed;
  previous_ax = ax;
}

static bool CheckGoal(uint32_t now)
{
  UpdateGoal();
  if (remaining <= ARRIVAL_RADIUS_M) {
    Halt(ARRIVED);
  } else if (distance > travel_limit ||
             (remaining < 0.35f && fabsf(Wrap(target_heading - heading)) > 90.0f * RAD_PER_DEG)) {
    Halt(GOAL_MISSED);
  } else if (progress_remaining - remaining >= MIN_PROGRESS_M) {
    /* Keep the best accepted checkpoint. Retreating and coming back to
     * the same range does not count as new progress. */
    progress_remaining = remaining;
    progress_ms = now;
    detour_grace = false;
  } else if (now - progress_ms >= PROGRESS_PERIOD_MS + (detour_grace ? DETOUR_GRACE_MS : 0U)) {
    Halt(NO_PROGRESS);
  }
  return Avoid_IsActive();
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
      if (has_goal && !CheckGoal(now)) return;
    }
  }
  if (state == CALIBRATING) {
    if (now - started_ms >= START_TIMEOUT_MS) Halt(IMU_LOST);
    return;
  }
  if (state == WAIT_RADAR && has_goal && remaining <= ARRIVAL_RADIUS_M) {
    Halt(ARRIVED);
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
  if (state != DRIVING) {
    progress_ms = now;
    progress_remaining = remaining;
  }
  MX1919_SetDuty(path == LEFT ? INNER_DUTY : STRAIGHT_DUTY,
                 path == RIGHT ? INNER_DUTY : STRAIGHT_DUTY);
  previous_path = path;
  state = DRIVING;
}

AvoidStatus Avoid_GetStatus(void)
{
  static const char *const names[] = {
    "idle", "calibrating", "wait_radar", "driving", "blocked", "radar_lost", "imu_lost",
    "arrived", "no_progress", "goal_missed"
  };
  return (AvoidStatus){
    .state = names[state], .heading_deg = (int32_t)roundf(heading / RAD_PER_DEG),
    .target_deg = (int32_t)roundf(target_heading / RAD_PER_DEG),
    .distance_mm = (uint32_t)fminf(distance * 1000.0f, 4000000000.0f),
    .has_goal = has_goal,
    .x_mm = (int32_t)roundf(fmaxf(-2.0e9f, fminf(x_m * 1000.0f, 2.0e9f))),
    .y_mm = (int32_t)roundf(fmaxf(-2.0e9f, fminf(y_m * 1000.0f, 2.0e9f))),
    .goal_x_mm = has_goal ? goal_x_mm : 0, .goal_y_mm = has_goal ? goal_y_mm : 0,
    .remaining_mm = has_goal ? (uint32_t)roundf(remaining * 1000.0f) : 0U
  };
}
