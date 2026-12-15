#include "avoid.h"
#include "imu_pose.h"
#include "lidar_link.h"
#include "mpu6050.h"
#include "mx1919.h"
#include <math.h>

#define RAD_PER_DEG 0.01745329252f
#define HALF_LENGTH_MM 125.0f
#define HALF_WIDTH_MM 100.0f
#define LIDAR_FORWARD_MM (HALF_LENGTH_MM - 50.0f)
#define LONGITUDINAL_SAFETY_MM 100.0f
#define LATERAL_SAFETY_MM 20.0f
#define LATERAL_LIMIT_MM (HALF_WIDTH_MM + LATERAL_SAFETY_MM)
/* Longitudinal allowances for the sampled poses. */
#define GEOMETRY_MARGIN_MM 20.0f
#define TURN_GEOMETRY_MARGIN_MM 5.0f
#define STRAIGHT_LOOKAHEAD_MM 135U
#define PATH_STEP_MM 15U
#define WHEEL_TRACK_MM 200.0f
#define TURN_CHECK_DEG 15U
/* Include the residual turn while the two PWM outputs ramp back to straight duty. */
#define REJOIN_CHECK_DEG 105U
#define TURN_STEP_DEG 3U
#define SCAN_MAX_AGE_MS 250U
#define IMU_MAX_AGE_MS 150U
#define START_TIMEOUT_MS 8000U
#define CLEARANCE_TIMEOUT_MS 2000U
#define CLEARANCE_FRAMES 2U
#define START_HISTORY_FRAMES 2U
#define BIAS_SAMPLES 20U
#define ALIGN_TIMEOUT_MS 1200U
#define GOTO_ALIGN_TIMEOUT_MS 1800U
#define GOTO_TURN_GRACE_MS 400U
#define ALIGN_DUTY 40
#define ACCEL_TO_MPS2 (9.80665f / 16384.0f)
#define ACCEL_DEADBAND_COUNTS (0.004f * 16384.0f)
#define START_SPEED_MPS 0.015f
#define STOP_SPEED_MPS 0.010f
#define LAUNCH_HISTORY_SIZE (GOTO_ALIGN_TIMEOUT_MS / 10U + 2U)
#define MAX_GAP_DEG 4U
#define STRAIGHT_DUTY 35
#define TURN_OUTER_DUTY 100
#define SWITCH_FRAMES 4U
#define SWITCH_MARGIN_DEG 5U
#define SCAN_CENTER 180U
#define SECTOR_FIRST (SCAN_CENTER - 60U)
#define SECTOR_LAST (SCAN_CENTER + 60U)
#define TURN_SPAN_DEG 25U
#define PASS_DISTANCE_M 0.35f
#define PASS_CONFIRM_MS 300U
#define RADAR_PASS_MS 1800U
#define YAW_COAST_S 0.20f
#define STEER_SETTLE_MS 450U
#define CLUSTER_STEP_MM 100U
#define SUPPORT_DEG 3U
#define UNFILTERED_NEAR_MM 250U
#define OBSTACLE_RANGE_MM 1000U
#define ARRIVAL_RADIUS_M 0.12f
static float arrival_radius = ARRIVAL_RADIUS_M;
static bool mission_path;
#define PROGRESS_PERIOD_MS 5000U
#define DETOUR_GRACE_MS 5000U
#define MIN_PROGRESS_M 0.025f
#define GOAL_STRAIGHT_DEG 10.0f
#define MAX_DETOUR_M 3.0f

typedef enum {
  IDLE, CALIBRATING, WAIT_RADAR, WAIT_CLEAR, ALIGNING, DRIVING, BLOCKED, SCAN_UNKNOWN, RADAR_LOST, IMU_LOST,
  ALIGN_FAILED, ARRIVED, NO_PROGRESS, GOAL_MISSED
} State;
static const char *const state_names[] = {
  "idle", "calibrating", "wait_radar", "wait_clear", "aligning", "driving", "blocked", "scan_unknown", "radar_lost", "imu_lost",
  "align_failed", "arrived", "no_progress", "goal_missed"
};
typedef struct {
  const uint16_t *distance_mm;
  const uint8_t *sampled;
} PathRanges;

/* For each path and bearing, the farthest point reached by the safety
 * envelope. A separate limit for the starting footprint identifies newly
 * swept space, where the scan must provide evidence of clearance. */
static uint16_t start_limit[RP_BINS], limit[AVOID_PATH_COUNT][RP_BINS];
static unsigned switch_votes;
static uint16_t rejoin_limit[2][RP_BINS];
static float ray_cos[RP_BINS], ray_sin[RP_BINS];
static State state;
static AvoidPath previous_path, bypass_path;
static bool passing, settling, returning_to_goal;
static uint32_t settle_started_ms;
static float pass_start_m;
static uint32_t pass_start_ms;
static AvoidDecision decision;
static uint32_t started_ms, sample_ms, frame_id, scan_period_ms;
static uint32_t clearance_started_ms;
static unsigned clearance_count, history_count, history_next;
static AvoidPath clearance_path;
static bool clearance_align;
static struct { uint16_t distance[RP_BINS]; uint32_t completed_ms; } start_history[START_HISTORY_FRAMES];
static uint16_t combined_scan[RP_BINS];
static uint16_t filtered_mm[RP_BINS], previous_mm[RP_BINS];
static bool filter_valid;
static uint32_t filter_frame, filter_ms;
static bool has_sample;
static unsigned bias_count;
static float bias_z;
static float mean_accel[3], mean_gyro[3];
static MPU6050_RawData stationary;
static uint32_t align_started_ms;
static bool needs_alignment, radar_only, weak_axis;
static float heading, target_heading;
static float previous_yaw_rate;
typedef struct {
  float speed, distance, x, y;
  float pending_dv, pending_m, pending_time;
  unsigned positive_samples;
} Travel;
typedef struct {
  int16_t x, y, z;
  uint16_t elapsed_ms;
  float mid_heading;
} MotionSample;
static Travel travel, before_alignment;
static MotionSample launch_history[LAUNCH_HISTORY_SIZE];
static unsigned launch_count;
static float travel_axis[3];
static bool axis_valid;
static uint32_t motion_started_ms;
static bool has_goal;
static int16_t goal_x_mm, goal_y_mm;
static float remaining, travel_limit, progress_remaining;
static bool detour_grace;
static uint32_t progress_ms;

static uint16_t RayLimit(float px, float py, float dx, float dy, float clearance)
{
  /* Keep forward braking clearance independent of the lateral corridor. */
  const float diagonal = HALF_LENGTH_MM + HALF_WIDTH_MM + hypotf(clearance, LATERAL_SAFETY_MM);
  const float half[] = {HALF_LENGTH_MM + clearance, LATERAL_LIMIT_MM, diagonal, diagonal};
  const float origin[] = {px, py, px + py, px - py}, ray[] = {dx, dy, dx + dy, dx - dy};
  float enter = 0.0f, exit = 2000.0f;
  for (unsigned i = 0; i < 4U; ++i) {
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

static void IncludeFootprint(uint16_t *envelope, float x, float y, float pose_heading, float clearance)
{
  float c = cosf(pose_heading), s = sinf(pose_heading), rx = LIDAR_FORWARD_MM - x;
  for (unsigned i = 0; i < RP_BINS; ++i) {
    float dx = c * ray_cos[i] + s * ray_sin[i];
    float dy = -s * ray_cos[i] + c * ray_sin[i];
    uint16_t reach = RayLimit(c * rx - s * y, -s * rx - c * y, dx, dy, clearance);
    if (reach > envelope[i]) envelope[i] = reach;
  }
}

void Avoid_Init(void)
{
  const float straight_clearance = LONGITUDINAL_SAFETY_MM + GEOMETRY_MARGIN_MM;
  const float turn_clearance = LONGITUDINAL_SAFETY_MM + TURN_GEOMETRY_MARGIN_MM;
  for (unsigned i = 0; i < RP_BINS; ++i) {
    /* RPLIDAR C1 bearings increase clockwise. Chassis +y points left. */
    float angle = ((float)SCAN_CENTER - (float)i) * RAD_PER_DEG;
    ray_cos[i] = cosf(angle);
    ray_sin[i] = sinf(angle);
    start_limit[i] = RayLimit(LIDAR_FORWARD_MM, 0.0f, ray_cos[i], ray_sin[i], turn_clearance);
    for (unsigned path = 0; path < AVOID_PATH_COUNT; ++path) limit[path][i] = start_limit[i];
    for (AvoidPath path = AVOID_LEFT; path <= AVOID_RIGHT; ++path)
      rejoin_limit[path - AVOID_LEFT][i] = start_limit[i];
  }
  for (unsigned step_mm = PATH_STEP_MM; step_mm <= STRAIGHT_LOOKAHEAD_MM; step_mm += PATH_STEP_MM) {
    IncludeFootprint(limit[AVOID_STRAIGHT], (float)step_mm, 0.0f, 0.0f, straight_clearance);
  }
  for (AvoidPath path = AVOID_LEFT; path <= AVOID_RIGHT; ++path) {
    /* The inside wheel coasts. Cover the nominal pivot and a wider sweep. */
    for (unsigned angle = TURN_STEP_DEG; angle <= REJOIN_CHECK_DEG; angle += TURN_STEP_DEG) {
      float turn = angle * RAD_PER_DEG;
      float side = path == AVOID_RIGHT ? -1.0f : 1.0f;
      for (float radius = 0.5f * WHEEL_TRACK_MM; radius <= WHEEL_TRACK_MM; radius += 0.5f * WHEEL_TRACK_MM) {
        float x = radius * sinf(turn), y = side * radius * (1.0f - cosf(turn));
        if (angle <= TURN_CHECK_DEG) IncludeFootprint(limit[path], x, y, side * turn, turn_clearance);
        IncludeFootprint(rejoin_limit[path - AVOID_LEFT], x, y, side * turn, turn_clearance);
      }
    }
  }
}

static bool MatchesEcho(unsigned r, unsigned other)
{
  return other && other <= OBSTACLE_RANGE_MM &&
         r <= other + CLUSTER_STEP_MM && other <= r + CLUSTER_STEP_MM;
}

/* Keep the raw scan intact. Only compare independent scans and never
 * use a side/rear return to validate a point on the edge of the sector. */
static void FilterScan(const RpScan *scan)
{
  if (filter_valid && filter_frame == scan->frame_id) return;
  bool consecutive = filter_valid && scan->frame_id - filter_frame == 1U &&
                     scan->completed_ms - filter_ms <= SCAN_MAX_AGE_MS;
  for (unsigned i = SECTOR_FIRST; i <= SECTOR_LAST; ++i) {
    unsigned bin = (i + RP_BINS - SCAN_CENTER) % RP_BINS;
    unsigned r = scan->distance_mm[bin];
    filtered_mm[bin] = r;
    if (r <= UNFILTERED_NEAR_MM || r <= start_limit[i] || r > OBSTACLE_RANGE_MM) continue;
    bool supported = false;
    for (unsigned j = i - SUPPORT_DEG; j <= i + SUPPORT_DEG; ++j) {
      if (j < SECTOR_FIRST || j > SECTOR_LAST) continue;
      unsigned k = (j + RP_BINS - SCAN_CENTER) % RP_BINS;
      if ((j != i && MatchesEcho(r, scan->distance_mm[k])) ||
          (consecutive && MatchesEcho(r, previous_mm[k]))) {
        supported = true;
        break;
      }
    }
    if (!supported) filtered_mm[bin] = UINT16_MAX; /* excluded from local planning */
  }
  for (unsigned i = 0; i < RP_BINS; ++i) previous_mm[i] = scan->distance_mm[i];
  filter_frame = scan->frame_id;
  filter_ms = scan->completed_ms;
  filter_valid = true;
}

static uint16_t PlanningRange(PathRanges ranges, unsigned bin)
{
  if (bin > SECTOR_LAST - SCAN_CENTER && bin < RP_BINS + SECTOR_FIRST - SCAN_CENTER) return 0U;
  uint16_t distance_mm = ranges.distance_mm[bin];
  /* Far returns confirm local clearance but must not bias path scores. */
  if (distance_mm > OBSTACLE_RANGE_MM) return OBSTACLE_RANGE_MM;
  if (distance_mm == 0U && ranges.sampled != NULL && ranges.sampled[bin])
    return OBSTACLE_RANGE_MM;
  return distance_mm;
}

static uint16_t ReadRay(PathRanges ranges, unsigned ray)
{
  return PlanningRange(ranges, (ray + RP_BINS - SCAN_CENTER) % RP_BINS);
}

static AvoidPathReport CheckEnvelope(const uint16_t *envelope, PathRanges ranges)
{
  AvoidPathReport best = {.clearance = AVOID_CLEAR, .space_mm = UINT16_MAX};
  AvoidPathReport gap = {.clearance = AVOID_UNKNOWN};
  const unsigned first = SECTOR_FIRST, end = SECTOR_LAST + 1U;
  for (unsigned i = first; i < end; ++i) {
    uint16_t reach = envelope[i];
    unsigned bin = (i + RP_BINS - SCAN_CENTER) % RP_BINS;
    uint16_t measured = ReadRay(ranges, i);
    AvoidPathReport ray = {
      .clearance = AVOID_CLEAR, .bearing_deg = (int16_t)((int)i - (int)SCAN_CENTER), .limit_mm = reach,
      .range_mm = measured, .evidence = AVOID_ECHO
    };
    if (measured == OBSTACLE_RANGE_MM) {
      if (ranges.sampled == NULL) ray.evidence = AVOID_HISTORY_RANGE;
      else if (ranges.distance_mm[bin] == 0U) ray.evidence = AVOID_NO_RETURN;
      else if (ranges.distance_mm[bin] == UINT16_MAX) ray.evidence = AVOID_FILTERED;
      else if (ranges.distance_mm[bin] > OBSTACLE_RANGE_MM) ray.evidence = AVOID_OUT_OF_RANGE;
    }
    if (measured != 0U && measured <= reach) {
      ray.clearance = AVOID_OBSTACLE;
      return ray;
    }
    if (reach <= start_limit[i]) continue;
    if (measured == 0U) {
      /* A small gap can borrow the bounded clearance on either side. */
      unsigned left = i, right = i;
      while (left > first && i - left < MAX_GAP_DEG && ReadRay(ranges, left) == 0U) --left;
      while (right + 1U < end && right - i < MAX_GAP_DEG && ReadRay(ranges, right) == 0U) ++right;
      uint16_t a = ReadRay(ranges, left), b = ReadRay(ranges, right);
      measured = right - left > MAX_GAP_DEG + 1U ? 0U : (a < b ? a : b);
      if (measured <= reach) {
        if (gap.evidence == AVOID_NO_EVIDENCE) {
          gap.bearing_deg = ray.bearing_deg;
          gap.limit_mm = reach;
          gap.evidence = AVOID_GAP;
        }
        continue;
      }
      ray.range_mm = measured;
      ray.evidence = AVOID_INTERPOLATED;
    }
    ray.space_mm = measured - reach;
    if (ray.space_mm < best.space_mm) best = ray;
  }
  return gap.evidence != AVOID_NO_EVIDENCE ? gap : best;
}

/* Group real echoes across the 359/0 seam. Never turn a no-return
 * placeholder into a wall. History is used only for geometric clearance. */
static void MeasureObstacle(AvoidDecision *report)
{
  unsigned first = 0U, last = 0U, previous = 0U, nearest = UINT16_MAX;
  unsigned best = UINT16_MAX;
  for (unsigned i = SECTOR_FIRST; i <= SECTOR_LAST + 1U; ++i) {
    unsigned r = i <= SECTOR_LAST ? filtered_mm[(i + RP_BINS - SCAN_CENTER) % RP_BINS] : 0U;
    /* Clip before grouping, so a distant surface cannot trigger or widen
     * a turn. Keep raw ranges intact for collision checks and diagnostics. */
    bool far = r > OBSTACLE_RANGE_MM;
    if (far) r = 0U;
    if (!r && !far && i <= SECTOR_LAST) continue;
    /* Count actual one-degree echoes, not the full span between separate
     * objects. The center ray is shared, so it cannot favor either side. */
    if (r) {
      if (i < SCAN_CENTER) ++report->left_deg;
      if (i > SCAN_CENTER) ++report->right_deg;
      /* During a right turn track the left edge (and vice versa). The
       * angle needed to clear the chassis grows as the range shrinks. */
      bool inside = (bypass_path == AVOID_RIGHT && i <= SCAN_CENTER) ||
                    (bypass_path == AVOID_LEFT && i >= SCAN_CENTER);
      if (inside && !passing && r * fabsf(ray_sin[i]) < LATERAL_LIMIT_MM)
        report->edge_near = true;
    }
    if (first && (!r || i - last > MAX_GAP_DEG + 1U || r > previous + CLUSTER_STEP_MM || previous > r + CLUSTER_STEP_MM)) {
      /* A farther surface behind a closer edge is background. */
      unsigned before = first > SECTOR_FIRST
                        ? filtered_mm[(first - 1U + RP_BINS - SCAN_CENTER) % RP_BINS] : 0U;
      unsigned after = last + 1U == i ? r : 0U;
      bool background = (before && before + CLUSTER_STEP_MM < nearest) ||
                        (after && after + CLUSTER_STEP_MM < nearest);
      bool beyond = has_goal && nearest > remaining * 1000.0f + HALF_LENGTH_MM - LIDAR_FORWARD_MM + LONGITUDINAL_SAFETY_MM;
      float offset = first > SCAN_CENTER ? -ray_sin[first] : (last < SCAN_CENTER ? ray_sin[last] : 0.0f);
      bool in_path = offset * nearest < LATERAL_LIMIT_MM;
      bool alongside = (bypass_path == AVOID_LEFT && last > SCAN_CENTER) ||
                       (bypass_path == AVOID_RIGHT && first < SCAN_CENTER);
      /* A narrow pole must not hide a wider obstacle in a different cluster. */
      bool wide = last - first >= TURN_SPAN_DEG;
      bool best_wide = report->span_deg >= TURN_SPAN_DEG;
      bool prefer = in_path != report->in_path ? in_path :
                    (wide != best_wide ? wide : nearest < best);
      if (!background && !beyond && prefer && (in_path || alongside)) {
        report->in_path = in_path;
        best = nearest;
        report->span_deg = (uint16_t)(last - first);
        report->center_deg = (int16_t)(((int)first + (int)last) / 2 - (int)SCAN_CENTER);
      }
      first = 0U;
      nearest = UINT16_MAX;
    }
    if (!r) continue; /* A real distant return separates two near surfaces. */
    if (!first) first = i;
    if (r < nearest) nearest = r;
    previous = r;
    last = i;
  }
}

static void EvaluatePaths(AvoidDecision *report, const RpScan *scan, PathRanges ranges)
{
  *report = (AvoidDecision){
    .has_frame = true, .combined = ranges.distance_mm == combined_scan, .rejoin_path = AVOID_PATH_COUNT,
    .frame_id = scan->frame_id, .completed_ms = scan->completed_ms
  };
  for (AvoidPath path = AVOID_STRAIGHT; path < AVOID_PATH_COUNT; ++path)
    report->paths[path] = CheckEnvelope(limit[path], ranges);
  MeasureObstacle(report);
}

static float Wrap(float radians)
{
  const float pi = 180.0f * RAD_PER_DEG;
  if (radians > pi) return radians - 2.0f * pi;
  if (radians < -pi) return radians + 2.0f * pi;
  return radians;
}

/* Called once per fresh driving frame, never by the stationary history check. */
static AvoidClearance HoldBypass(AvoidDecision *report, AvoidPath *chosen)
{
  AvoidPath current = bypass_path;
  AvoidPath other = current == AVOID_LEFT ? AVOID_RIGHT : AVOID_LEFT;
  AvoidClearance here = report->paths[current].clearance;
  AvoidClearance there = report->paths[other].clearance;
  int advantage = (int)report->left_deg - (int)report->right_deg;
  if (current == AVOID_RIGHT) advantage = -advantage;
  bool better = there == AVOID_CLEAR &&
                (here == AVOID_OBSTACLE || (here == AVOID_CLEAR && advantage >= (int)SWITCH_MARGIN_DEG));
  switch_votes = better ? switch_votes + 1U : 0U;
  report->switch_votes = switch_votes;
  if (switch_votes >= SWITCH_FRAMES) {
    switch_votes = 0U;
    *chosen = bypass_path = other;
    return AVOID_CLEAR;
  }
  *chosen = current;
  if (here == AVOID_CLEAR) return AVOID_CLEAR;
  if (report->paths[AVOID_STRAIGHT].clearance == AVOID_CLEAR) {
    *chosen = AVOID_STRAIGHT;
    return AVOID_CLEAR;
  }
  return here == AVOID_UNKNOWN || there == AVOID_UNKNOWN ? AVOID_UNKNOWN : AVOID_OBSTACLE;
}

static AvoidClearance ChoosePath(PathRanges ranges, AvoidDecision *report, AvoidPath *chosen)
{
  float error = Wrap(target_heading - heading) / RAD_PER_DEG;
  float best = -100000.0f;
  bool found = false;
  AvoidClearance straight = report->paths[AVOID_STRAIGHT].clearance;
  bool wide = report->in_path && report->span_deg >= TURN_SPAN_DEG;
  /* The projected channel must clear the obstacle edge. Losing a few
   * degrees at the edge of the sensor field does not imply a safe tangent. */
  bool turning = wide || report->edge_near;
  bool straight_clear = straight == AVOID_CLEAR && !turning;
  if (!straight_clear) returning_to_goal = false;
  if (bypass_path != AVOID_STRAIGHT) {
    /* Once the forward path opens, commit to straight travel. Recheck
     * the collision envelope every scan, even during the hold. */
    if (!straight_clear) {
      passing = false;
      if (has_goal) detour_grace = true;
      return HoldBypass(report, chosen);
    }
    switch_votes = 0U;
  }
  if ((wide || straight == AVOID_OBSTACLE) && bypass_path == AVOID_STRAIGHT) {
    AvoidPath away;
    if (report->left_deg != report->right_deg)
      away = report->left_deg < report->right_deg ? AVOID_LEFT : AVOID_RIGHT;
    else if (report->paths[AVOID_LEFT].space_mm != report->paths[AVOID_RIGHT].space_mm)
      away = report->paths[AVOID_LEFT].space_mm > report->paths[AVOID_RIGHT].space_mm ? AVOID_LEFT : AVOID_RIGHT;
    else
      away = report->center_deg < 0 ? AVOID_RIGHT : AVOID_LEFT;
    if (report->paths[away].clearance == AVOID_CLEAR) {
      *chosen = away;
      if (state == DRIVING || state == ALIGNING) bypass_path = away;
      if (has_goal) detour_grace = true;
      return AVOID_CLEAR;
    }
  }
  if (straight_clear && bypass_path != AVOID_STRAIGHT) {
    /* For goto, a side echo only matters if it intersects the swept path.
     * Continuous avoidance retains its original side-visibility check. */
    AvoidPath rejoin = bypass_path == AVOID_LEFT ? AVOID_RIGHT : AVOID_LEFT;
    if (has_goal && fabsf(error) > GOAL_STRAIGHT_DEG)
      rejoin = error > 0.0f ? AVOID_LEFT : AVOID_RIGHT;
    report->rejoin_path = rejoin;
    report->rejoin = CheckEnvelope(rejoin_limit[rejoin - AVOID_LEFT], ranges);
    bool still_visible = !has_goal && report->span_deg > 0U &&
                         (bypass_path == AVOID_LEFT ? report->center_deg > 0 : report->center_deg < 0);
    if (!passing) {
      passing = true;
      pass_start_m = travel.distance;
      pass_start_ms = report->completed_ms;
    }
    uint32_t elapsed = report->completed_ms - pass_start_ms;
    report->pass_mm = (uint32_t)fminf((travel.distance - pass_start_m) * 1000.0f, 4000000000.0f);
    bool passed = radar_only ? elapsed >= RADAR_PASS_MS :
                  elapsed >= PASS_CONFIRM_MS && travel.distance - pass_start_m >= PASS_DISTANCE_M;
    if (!passed || report->rejoin.clearance != AVOID_CLEAR || still_visible) {
      if (!passed)
        report->reason = radar_only || elapsed < PASS_CONFIRM_MS ? "pass_time" : "pass_distance";
      else report->reason = report->rejoin.clearance != AVOID_CLEAR ? "rejoin_unsafe" : "side_echo";
      *chosen = AVOID_STRAIGHT;
      return AVOID_CLEAR;
    }
    passing = false;
    returning_to_goal = has_goal;
    bypass_path = AVOID_STRAIGHT;
  }
  /* Wait for the inner motor to ramp back to 35% before another
   * heading correction. Obstacles always preempt this interval. */
  if (straight_clear && settling && report->completed_ms - settle_started_ms < STEER_SETTLE_MS) {
    report->reason = "settling";
    *chosen = AVOID_STRAIGHT;
    return AVOID_CLEAR;
  }
  if (straight_clear && !radar_only && error * previous_yaw_rate > 0.0f) {
    float predicted = Wrap(target_heading - heading - previous_yaw_rate * YAW_COAST_S) / RAD_PER_DEG;
    error = predicted * error <= 0.0f ? 0.0f : predicted;
  }
  if (has_goal) {
    if (!straight_clear) {
      detour_grace = true;
    } else {
      /* Once the forward corridor opens, rejoin the goal bearing as soon
       * as the corresponding turn is clear. Then finish driving straight. */
      AvoidPath toward_goal = error > 0.0f ? AVOID_LEFT : AVOID_RIGHT;
      if (fabsf(error) <= GOAL_STRAIGHT_DEG) returning_to_goal = false;
      if (returning_to_goal && report->rejoin_path != toward_goal) {
        /* Keep checking the long arc on later scans until aligned. */
        report->rejoin_path = toward_goal;
        report->rejoin = CheckEnvelope(rejoin_limit[toward_goal - AVOID_LEFT], ranges);
        if (report->rejoin.clearance != AVOID_CLEAR) {
          report->reason = "rejoin_unsafe";
          *chosen = AVOID_STRAIGHT;
          return AVOID_CLEAR;
        }
      }
      *chosen = fabsf(error) > GOAL_STRAIGHT_DEG && report->paths[toward_goal].clearance == AVOID_CLEAR
                ? toward_goal : AVOID_STRAIGHT;
      if (*chosen == AVOID_STRAIGHT)
        report->reason = fabsf(error) <= GOAL_STRAIGHT_DEG ? "goal_band" : "goal_turn_blocked";
      return AVOID_CLEAR;
    }
  }
  AvoidPath preferred = bypass_path != AVOID_STRAIGHT ? bypass_path : previous_path;
  if (!straight_clear && preferred != AVOID_STRAIGHT) {
    if (report->paths[preferred].clearance == AVOID_CLEAR) {
      *chosen = preferred;
      if (state == DRIVING && (turning || straight == AVOID_OBSTACLE)) bypass_path = preferred;
      return AVOID_CLEAR;
    }
  }
  bool uncertain = straight == AVOID_UNKNOWN;
  for (AvoidPath path = AVOID_STRAIGHT; path < AVOID_PATH_COUNT; ++path) {
    if (turning && path == AVOID_STRAIGHT) continue;
    AvoidPathReport candidate = report->paths[path];
    if (candidate.clearance == AVOID_UNKNOWN) uncertain = true;
    if (candidate.clearance != AVOID_CLEAR) continue;
    /* Score a short piece of the path for heading, reserve full lookahead
     * for the obstacle check. Prefer continuing the same side in a tie. */
    float steer_deg = has_goal ? 10.0f : 18.0f;
    float change = path == AVOID_LEFT ? steer_deg : (path == AVOID_RIGHT ? -steer_deg : 0.0f);
    float score = -fabsf(error - change);
    if (path != AVOID_STRAIGHT) score -= 2.0f;
    if (path == previous_path) score += 1.5f;
    score += .004f * fminf(candidate.space_mm, 500.0f);
    if (!found || score > best) {
      best = score;
      *chosen = path;
      found = true;
    }
  }
  if (found) {
    if (state == DRIVING && (turning || straight == AVOID_OBSTACLE)) bypass_path = *chosen;
    return AVOID_CLEAR;
  }
  return uncertain ? AVOID_UNKNOWN : AVOID_OBSTACLE;
}

static void Halt(State next)
{
  switch_votes = 0U;
  MX1919_Stop();
  travel.speed = travel.pending_dv = travel.pending_m = travel.pending_time = 0.0f;
  travel.positive_samples = 0U;
  if (state == ALIGNING) ImuPose_CancelCalibration();
  if (next == BLOCKED) {
    /* Keep pose and destination, but discard motion and stale scan votes. */
    frame_id = decision.frame_id;
    history_count = history_next = clearance_count = 0U;
    previous_yaw_rate = 0.0f;
    settling = passing = returning_to_goal = detour_grace = false;
    previous_path = bypass_path = AVOID_STRAIGHT;
  }
  state = next;
}

static void Begin(uint32_t now)
{
  mission_path = false;
  arrival_radius = ARRIVAL_RADIUS_M;
  ImuPose_CancelCalibration();
  switch_votes = 0U;
  state = CALIBRATING;
  started_ms = now;
  filter_valid = false;
  frame_id = scan_period_ms = 0U;
  decision = (AvoidDecision){.rejoin_path = AVOID_PATH_COUNT};
  history_count = history_next = 0U;
  clearance_count = 0U;
  bias_count = 0U;
  bias_z = 0.0f;
  needs_alignment = !ImuPose_GetStatus(now).forward_known;
  weak_axis = axis_valid = false;
  radar_only = false;
  heading = 0.0f;
  travel = (Travel){0};
  previous_yaw_rate = 0.0f;
  has_sample = false;
  settling = passing = returning_to_goal = false;
  previous_path = bypass_path = AVOID_STRAIGHT;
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
  float dx = goal_x_mm * 0.001f - travel.x, dy = goal_y_mm * 0.001f - travel.y;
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

void Avoid_MissionGoto(int16_t x_mm, int16_t y_mm, uint16_t radius_mm, uint32_t now)
{
  Avoid_Goto(x_mm,y_mm,now);
  arrival_radius = radius_mm * 0.001f;
  mission_path = true;
}

bool Avoid_IsActive(void)
{
  return state == CALIBRATING || state == WAIT_RADAR || state == WAIT_CLEAR || state == ALIGNING ||
         state == DRIVING || state == BLOCKED;
}

void Avoid_Stop(void)
{
  if (Avoid_IsActive()) Halt(IDLE);
}

bool Avoid_NeedsFastImu(void)
{
  return !radar_only && (state == ALIGNING || state == DRIVING);
}

static void IntegrateTravel(const MotionSample *sample)
{
  /* Ground vehicle, forward only. The axis is orthogonal to measured up.
   * Subtract the three-axis stationary mean before projecting. */
  float counts = (sample->x - mean_accel[0]) * travel_axis[0] +
                 (sample->y - mean_accel[1]) * travel_axis[1] +
                 (sample->z - mean_accel[2]) * travel_axis[2];
  float dt = sample->elapsed_ms * 0.001f;
  float dv = fabsf(counts) < ACCEL_DEADBAND_COUNTS ? 0.0f : counts * ACCEL_TO_MPS2 * dt;
  float next_speed = travel.speed + dv;
  float advance;
  if (travel.speed == 0.0f) {
    /* Reject a lone shock and alternating vibration at rest. */
    if (travel.pending_time + dt > 0.3501f) {
      travel.pending_time = travel.pending_dv = travel.pending_m = 0.0f;
      travel.positive_samples = 0U;
    }
    if (!travel.positive_samples && dv <= 0.0f) return;
    travel.pending_time += dt;
    travel.pending_m += (travel.pending_dv + 0.5f * dv) * dt;
    travel.pending_dv += dv;
    if (travel.pending_dv <= 0.0f) {
      travel.pending_time = travel.pending_dv = travel.pending_m = 0.0f;
      travel.positive_samples = 0U;
      return;
    }
    if (dv > 0.0f) ++travel.positive_samples;
    if (travel.pending_dv < START_SPEED_MPS || travel.positive_samples < 2U) return;
    next_speed = travel.pending_dv;
    advance = fmaxf(travel.pending_m, 0.0f);
    travel.pending_time = travel.pending_dv = travel.pending_m = 0.0f;
    travel.positive_samples = 0U;
  } else {
    /* Zero longitudinal acceleration also occurs at constant speed. */
    if (next_speed < STOP_SPEED_MPS) next_speed = 0.0f;
    advance = (travel.speed + next_speed) * (0.5f * dt);
  }
  travel.distance += advance;
  travel.x += advance * cosf(sample->mid_heading);
  travel.y += advance * sinf(sample->mid_heading);
  travel.speed = next_speed;
}

static void Integrate(MPU6050_RawData imu, uint32_t elapsed)
{
  /* The first interval may straddle the stationary start checks. */
  if (elapsed > sample_ms - motion_started_ms) elapsed = sample_ms - motion_started_ms;
  if (!elapsed) return;
  float dt = elapsed * 0.001f;
  MotionSample motion = {imu.accel_x, imu.accel_y, imu.accel_z, (uint16_t)elapsed, 0.0f};
  ImuPose_TransformSample(&imu);
  float yaw_rate = (imu.gyro_z - bias_z) * (RAD_PER_DEG / 131.0f);
  float turn = (previous_yaw_rate + yaw_rate) * (0.5f * dt);
  motion.mid_heading = heading + 0.5f * turn;
  heading = Wrap(heading + turn);
  previous_yaw_rate = yaw_rate;

  if (state == ALIGNING) {
    /* A better launch axis can arrive after the acceleration pulse.
     * Replay from the same origin, never adding the launch twice. */
    if (launch_count >= LAUNCH_HISTORY_SIZE) {
      Halt(IMU_LOST);
      return;
    }
    launch_history[launch_count++] = motion;
    axis_valid = ImuPose_GetTravelAxis(travel_axis);
    if (!axis_valid) return;
    travel = before_alignment;
    for (unsigned i = 0; i < launch_count; ++i) IntegrateTravel(&launch_history[i]);
  } else if (axis_valid) {
    IntegrateTravel(&motion);
  }
}

static bool CheckGoal(uint32_t now)
{
  UpdateGoal();
  if (remaining <= arrival_radius) {
    Halt(ARRIVED);
  } else if (travel.distance > travel_limit ||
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

static void SetBias(void)
{
  MPU6050_RawData body = stationary;
  ImuPose_TransformSample(&body);
  bias_z = body.gyro_z;
}

static void CollectBias(const MPU6050_RawData *imu, uint32_t elapsed)
{
  const float accel[] = {imu->accel_x, imu->accel_y, imu->accel_z};
  const float gyro[] = {imu->gyro_x, imu->gyro_y, imu->gyro_z};
  float g2 = 0.0f, gyro2 = 0.0f;
  bool stable = bias_count == 0U || elapsed <= IMU_MAX_AGE_MS;
  for (unsigned i = 0; i < 3U; ++i) {
    g2 += accel[i] * accel[i];
    gyro2 += gyro[i] * gyro[i];
    if (bias_count != 0U && (fabsf(accel[i] - mean_accel[i]) > 400.0f ||
        fabsf(gyro[i] - mean_gyro[i]) > 3.0f * 131.0f)) stable = false;
  }
  if (!stable || g2 < (0.8f * 16384.0f) * (0.8f * 16384.0f) ||
      g2 > (1.2f * 16384.0f) * (1.2f * 16384.0f) ||
      gyro2 > (12.0f * 131.0f) * (12.0f * 131.0f)) {
    bias_count = 0U;
    return;
  }
  ++bias_count;
  for (unsigned i = 0; i < 3U; ++i) {
    mean_accel[i] += (accel[i] - mean_accel[i]) / bias_count;
    mean_gyro[i] += (gyro[i] - mean_gyro[i]) / bias_count;
  }
  if (bias_count != BIAS_SAMPLES) return;
  stationary = (MPU6050_RawData){
    .accel_x = (int16_t)lroundf(mean_accel[0]), .accel_y = (int16_t)lroundf(mean_accel[1]),
    .accel_z = (int16_t)lroundf(mean_accel[2]), .gyro_x = (int16_t)lroundf(mean_gyro[0]),
    .gyro_y = (int16_t)lroundf(mean_gyro[1]), .gyro_z = (int16_t)lroundf(mean_gyro[2])
  };
  needs_alignment = !ImuPose_RefreshStillReference(&stationary);
  axis_valid = ImuPose_GetTravelAxis(travel_axis);
  SetBias();
  state = WAIT_RADAR;
}

static bool AllowsRadarOnly(void)
{
  return !has_goal && target_heading == 0.0f;
}

static void UseRadarOnly(void)
{
  if (state == ALIGNING) ImuPose_CancelCalibration();
  radar_only = true;
  axis_valid = false;
  travel.speed = 0.0f;
  heading = 0.0f;
  state = WAIT_RADAR;
}

static void ApplyPath(AvoidPath path, uint32_t now)
{
  if (state != DRIVING) {
    progress_ms = now;
    progress_remaining = remaining;
  }
  int16_t duty = path == AVOID_STRAIGHT ? STRAIGHT_DUTY : TURN_OUTER_DUTY;
  /* With cached axes, use the same launch duty until the next scan. */
  if (has_goal && state == WAIT_CLEAR && path == AVOID_STRAIGHT) duty = ALIGN_DUTY;
  int16_t left = path == AVOID_LEFT ? 0 : duty;
  int16_t right = path == AVOID_RIGHT ? 0 : duty;
  if (mission_path && path != previous_path) MX1919_Stop();
  if (mission_path || state == WAIT_CLEAR || state == BLOCKED) MX1919_StartDuty(left, right);
  else MX1919_SetDuty(left, right);
  if (path != AVOID_STRAIGHT) settling = false;
  else if (previous_path != AVOID_STRAIGHT) {
    settling = true;
    settle_started_ms = decision.completed_ms;
  } else if (settling && decision.completed_ms - settle_started_ms >= STEER_SETTLE_MS) settling = false;
  previous_path = path;
  state = DRIVING;
}

static AvoidClearance ChooseStartup(PathRanges ranges, AvoidDecision *report, AvoidPath *path, bool *align)
{
  *align = false;
  if (needs_alignment && !radar_only) {
    AvoidClearance straight = report->paths[AVOID_STRAIGHT].clearance;
    bool start_turn = AllowsRadarOnly() && report->span_deg >= TURN_SPAN_DEG;
    if (straight == AVOID_CLEAR && !start_turn) {
      *path = AVOID_STRAIGHT;
      *align = true;
      return AVOID_CLEAR;
    }
    if (straight == AVOID_UNKNOWN || !AllowsRadarOnly()) return straight;
  }
  return ChoosePath(ranges, report, path);
}

static void CombineStationaryScans(PathRanges ranges, uint32_t completed_ms, uint32_t now)
{
  for (unsigned i = 0; i < RP_BINS; ++i) combined_scan[i] = PlanningRange(ranges, i);
  for (unsigned k = 0; k < history_count; ++k) {
    if (now - start_history[k].completed_ms > SCAN_MAX_AGE_MS) continue;
    for (unsigned i = 0; i < RP_BINS; ++i) {
      uint16_t earlier = start_history[k].distance[i];
      if (earlier != 0U && (combined_scan[i] == 0U || earlier < combined_scan[i])) combined_scan[i] = earlier;
    }
  }
  for (unsigned i = 0; i < RP_BINS; ++i) start_history[history_next].distance[i] = PlanningRange(ranges, i);
  start_history[history_next].completed_ms = completed_ms;
  history_next = (history_next + 1U) % START_HISTORY_FRAMES;
  if (history_count < START_HISTORY_FRAMES) ++history_count;
}

static void CheckStartup(const RpScan *scan, uint32_t now)
{
  if (state != BLOCKED && now - clearance_started_ms >= CLEARANCE_TIMEOUT_MS) {
    Halt(SCAN_UNKNOWN);
    return;
  }
  if (frame_id == scan->frame_id) return;
  frame_id = scan->frame_id;
  scan_period_ms = scan->period_ms;

  AvoidPath latest_path = AVOID_STRAIGHT, path = AVOID_STRAIGHT;
  bool latest_align, align;
  PathRanges ranges = {filtered_mm, scan->sampled};
  EvaluatePaths(&decision, scan, ranges);
  AvoidClearance latest = ChooseStartup(ranges, &decision, &latest_path, &latest_align);
  if (latest == AVOID_OBSTACLE) {
    Halt(BLOCKED);
    return;
  }
  if (state == BLOCKED) {
    /* Vote on each new scan independently. A previously blocked straight
     * corridor must not veto a clear arc or count as a new turn vote. */
    if (latest != AVOID_CLEAR) {
      clearance_count = 0U;
      return;
    }
    path = latest_path;
    align = latest_align;
  } else {
    CombineStationaryScans(ranges, scan->completed_ms, now);
    PathRanges history = {.distance_mm = combined_scan};
    AvoidDecision combined;
    EvaluatePaths(&combined, scan, history);
    AvoidClearance combined_result = ChooseStartup(history, &combined, &path, &align);
    if (latest == AVOID_CLEAR && (combined_result != AVOID_CLEAR || latest_path != path || latest_align != align))
      decision = combined;
    if (combined_result != AVOID_CLEAR) {
      clearance_count = 0U;
      return;
    }
  }
  if (clearance_count == 0U || clearance_path != path || clearance_align != align) {
    clearance_path = path;
    clearance_align = align;
    clearance_count = 1U;
    return;
  }
  if (clearance_count < CLEARANCE_FRAMES) ++clearance_count;
  if (clearance_count < CLEARANCE_FRAMES || latest != AVOID_CLEAR || latest_path != path || latest_align != align) return;

  motion_started_ms = now;
  if (align) {
    align_started_ms = now;
    before_alignment = travel;
    launch_count = 0U;
    axis_valid = false;
    ImuPose_CalibrateForwardAuto(now);
    MX1919_StartDuty(ALIGN_DUTY, ALIGN_DUTY);
    state = ALIGNING;
  } else {
    if (needs_alignment && !radar_only) UseRadarOnly();
    if (path != AVOID_STRAIGHT && (decision.span_deg >= TURN_SPAN_DEG ||
        decision.paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE)) bypass_path = path;
    ApplyPath(path, now);
  }
}

void Avoid_Process(uint32_t now)
{
  if (!Avoid_IsActive()) return;
  MPU6050_RawData imu;
  uint32_t age;
  bool imu_ready = MPU6050_GetSample(now, &imu, &age) && age <= IMU_MAX_AGE_MS;
  bool start_expired = now - started_ms >= START_TIMEOUT_MS;
  const RpScan *scan = Lidar_FreshScan(now);
  bool radar_ready = scan != NULL && now - scan->completed_ms <= SCAN_MAX_AGE_MS &&
                     scan->period_ms <= SCAN_MAX_AGE_MS;
  if (!radar_ready && (state == WAIT_CLEAR || state == ALIGNING || state == DRIVING || state == BLOCKED)) {
    Halt(RADAR_LOST);
    return;
  }
  if (state == CALIBRATING && start_expired && AllowsRadarOnly()) UseRadarOnly();
  if (!radar_only && !imu_ready) {
    if (state == DRIVING || state == ALIGNING || state == BLOCKED || start_expired) Halt(IMU_LOST);
    return;
  }
  uint32_t measured_ms = imu_ready ? now - age : 0U;
  if (!radar_only && ((!has_sample && (int32_t)(measured_ms - started_ms) >= 0) ||
      (has_sample && measured_ms != sample_ms))) {
    uint32_t elapsed = has_sample ? measured_ms - sample_ms : 0U;
    sample_ms = measured_ms;
    has_sample = true;
    if (state == CALIBRATING) {
      CollectBias(&imu, elapsed);
    } else if (state == ALIGNING || state == DRIVING) {
      /* The vertical gyro axis is already known during forward alignment. */
      if (elapsed > IMU_MAX_AGE_MS) {
        Halt(IMU_LOST);
        return;
      }
      Integrate(imu, elapsed);
      if (!Avoid_IsActive()) return;
      if (state == DRIVING && has_goal && !CheckGoal(now)) return;
    }
  }
  if (state == CALIBRATING) {
    if (start_expired) Halt(IMU_LOST);
    return;
  }
  if (state == WAIT_RADAR && has_goal && remaining <= arrival_radius) {
    Halt(ARRIVED);
    return;
  }
  if (!radar_ready) {
    if (start_expired) Halt(RADAR_LOST);
    return;
  }
  FilterScan(scan);
  if (state == WAIT_RADAR) {
    state = WAIT_CLEAR;
    clearance_started_ms = now;
  }
  if (state == WAIT_CLEAR || state == BLOCKED) {
    CheckStartup(scan, now);
    return;
  }
  if (state == ALIGNING) {
    ImuPoseStatus pose = ImuPose_GetStatus(now);
    if (has_goal) {
      UpdateGoal();
      if (!pose.yaw_valid) {
        Halt(IMU_LOST);
        return;
      }
    }
    if (!decision.has_frame || decision.frame_id != scan->frame_id)
      EvaluatePaths(&decision, scan, (PathRanges){filtered_mm, scan->sampled});
    AvoidClearance straight = decision.paths[AVOID_STRAIGHT].clearance;
    bool start_turn = AllowsRadarOnly() && decision.span_deg >= TURN_SPAN_DEG;
    if (straight != AVOID_CLEAR || start_turn) {
      if (straight != AVOID_UNKNOWN && AllowsRadarOnly()) {
        UseRadarOnly();
      } else {
        Halt(straight == AVOID_UNKNOWN ? SCAN_UNKNOWN : BLOCKED);
        return;
      }
    } else if (pose.forward_known) {
      needs_alignment = false;
      SetBias();
    } else if (has_goal) {
      /* Do not drive straight past a short goal or a developing obstacle
       * just to finish identifying the accelerometer's forward axis. */
      bool near_goal = remaining <= arrival_radius ||
                       (remaining < 0.35f && fabsf(Wrap(target_heading - heading)) > 90.0f * RAD_PER_DEG);
      bool turn_needed = (decision.in_path && decision.span_deg >= TURN_SPAN_DEG) ||
                         fabsf(heading) > GOAL_STRAIGHT_DEG * RAD_PER_DEG ||
                         (now - align_started_ms >= GOTO_TURN_GRACE_MS &&
                          fabsf(Wrap(target_heading - heading)) > GOAL_STRAIGHT_DEG * RAD_PER_DEG);
      bool launch_seen = pose.launch_detected && axis_valid && travel.speed > 0.0f;
      if (!near_goal && now - align_started_ms < GOTO_ALIGN_TIMEOUT_MS &&
          !(turn_needed && launch_seen)) return;
      ImuPose_EndAuto();
      if (!launch_seen) {
        Halt(ALIGN_FAILED);
        return;
      }
      /* Use the best measured launch direction for this trip only. */
      weak_axis = true;
      needs_alignment = false;
    } else if (now - align_started_ms >= ALIGN_TIMEOUT_MS) {
      if (!AllowsRadarOnly()) {
        ImuPose_EndAuto();
        Halt(ALIGN_FAILED);
        return;
      }
      UseRadarOnly();
    } else {
      return;
    }
    if (has_goal) {
      progress_ms = now;
      progress_remaining = remaining;
      if (!CheckGoal(now)) return;
    }
  }
  if (state == DRIVING && frame_id == scan->frame_id) return;
  if (scan->frame_id - frame_id != 1U) switch_votes = 0U;
  frame_id = scan->frame_id;
  scan_period_ms = scan->period_ms;
  AvoidPath path;
  PathRanges ranges = {filtered_mm, scan->sampled};
  if (!decision.has_frame || decision.frame_id != scan->frame_id || decision.combined)
    EvaluatePaths(&decision, scan, ranges);
  AvoidClearance result = ChoosePath(ranges, &decision, &path);
  if (result != AVOID_CLEAR) {
    Halt(result == AVOID_UNKNOWN ? SCAN_UNKNOWN : BLOCKED);
    return;
  }
  ApplyPath(path, now);
}

AvoidDecision Avoid_GetDecision(void)
{
  static const char *const actions[AVOID_PATH_COUNT] = {"straight", "left", "right"};
  AvoidDecision report = decision;
  report.state = state_names[state];
  report.action = state == DRIVING ? actions[previous_path] : (state == ALIGNING ? "align" : "stop");
  report.reason = report.state;
  if (state == DRIVING) {
    if (report.switch_votes >= SWITCH_FRAMES) report.reason = "switch";
    else if (previous_path == AVOID_STRAIGHT) report.reason = decision.reason ? decision.reason : "straight";
    else if (report.paths[AVOID_STRAIGHT].clearance == AVOID_OBSTACLE) report.reason = "blocked";
    else if (report.in_path && report.span_deg >= TURN_SPAN_DEG) report.reason = "span";
    else if (report.edge_near) report.reason = "edge";
    else if (report.paths[AVOID_STRAIGHT].clearance == AVOID_UNKNOWN) report.reason = "gap";
    else report.reason = has_goal ? "goal" : "heading";
  }
  return report;
}

AvoidStatus Avoid_GetStatus(void)
{
  return (AvoidStatus){
    .state = state_names[state], .mode = radar_only ? "radar" : weak_axis ? "imu_weak" : needs_alignment ? "auto" : "imu",
    .heading_deg = (int32_t)roundf(heading / RAD_PER_DEG),
    .target_deg = (int32_t)roundf(target_heading / RAD_PER_DEG),
    .distance_mm = (uint32_t)fminf(travel.distance * 1000.0f, 4000000000.0f),
    .speed_mm_s = (uint32_t)lroundf(travel.speed * 1000.0f),
    .odometry = axis_valid ? "imu" : "none",
    .scan_period_ms = scan_period_ms,
    .has_goal = has_goal,
    .x_mm = (int32_t)roundf(fmaxf(-2.0e9f, fminf(travel.x * 1000.0f, 2.0e9f))),
    .y_mm = (int32_t)roundf(fmaxf(-2.0e9f, fminf(travel.y * 1000.0f, 2.0e9f))),
    .goal_x_mm = has_goal ? goal_x_mm : 0, .goal_y_mm = has_goal ? goal_y_mm : 0,
    .remaining_mm = has_goal ? (uint32_t)roundf(remaining * 1000.0f) : 0U
  };
}
