#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  const char *state, *mode;
  int32_t heading_deg;
  int32_t target_deg;
  uint32_t distance_mm;
  uint32_t speed_mm_s;
  const char *odometry;
  uint32_t scan_period_ms;
  bool has_goal;
  int32_t x_mm, y_mm;
  int16_t goal_x_mm, goal_y_mm;
  uint32_t remaining_mm;
} AvoidStatus;

typedef enum { AVOID_STRAIGHT, AVOID_LEFT, AVOID_RIGHT, AVOID_PATH_COUNT } AvoidPath;
typedef enum { AVOID_CLEAR, AVOID_UNKNOWN, AVOID_OBSTACLE } AvoidClearance;
typedef enum {
  AVOID_NO_EVIDENCE, AVOID_ECHO, AVOID_NO_RETURN, AVOID_INTERPOLATED, AVOID_GAP, AVOID_HISTORY_RANGE, AVOID_OUT_OF_RANGE,
  AVOID_FILTERED
} AvoidEvidence;

typedef struct {
  AvoidClearance clearance;
  AvoidEvidence evidence;
  int16_t bearing_deg;
  uint16_t range_mm, limit_mm, space_mm;
} AvoidPathReport;

typedef struct {
  AvoidPathReport paths[AVOID_PATH_COUNT], rejoin;
  AvoidPath rejoin_path;
  uint32_t frame_id, completed_ms;
  uint32_t pass_mm;
  uint16_t span_deg, left_deg, right_deg;
  int16_t center_deg;
  unsigned switch_votes;
  bool has_frame, combined, in_path, edge_near;
  const char *state, *action, *reason;
} AvoidDecision;

void Avoid_Init(void);
void Avoid_Start(int16_t heading_deg, uint32_t now);
void Avoid_Goto(int16_t x_mm, int16_t y_mm, uint32_t now);
void Avoid_MissionGoto(int16_t x_mm, int16_t y_mm, uint16_t radius_mm, uint32_t now);
void Avoid_Stop(void);
void Avoid_Process(uint32_t now);
bool Avoid_IsActive(void);
bool Avoid_NeedsFastImu(void);
AvoidStatus Avoid_GetStatus(void);
AvoidDecision Avoid_GetDecision(void);
