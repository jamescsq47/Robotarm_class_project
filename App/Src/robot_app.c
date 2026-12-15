#include "robot_app.h"
#include "arm.h"
#include "avoid.h"
#include "bmm150.h"
#include "command.h"
#include "i2c.h"
#include "imu_pose.h"
#include "iwdg.h"
#include "lidar_link.h"
#include "mpu6050.h"
#include "mx1919.h"
#include "serial_link.h"
#include "vision_pick.h"
#include "mission.h"
#include <stdio.h>
#include <string.h>

#define FRAME_BATCH 30U
#define PI_MONITOR_DEPTH 4U
#define AVOID_MONITOR_INTERVAL_MS 200U

typedef struct {
  uint16_t distance[RP_BINS];
  uint16_t next;
  uint32_t id;
  bool active;
} FrameExport;

static FrameExport exports[LINK_PI + 1U];
static bool car_active, watchdog_reset;
static uint32_t car_started, car_duration;
static uint8_t stop_ack;
static uint32_t zigbee_lines, zigbee_bad_lines, zigbee_rx_ms;
static char zigbee_last[SERIAL_LINE_SIZE];
static char pi_last[SERIAL_LINE_SIZE];
static char pi_monitor_queue[PI_MONITOR_DEPTH][SERIAL_LINE_SIZE];
static uint8_t pi_monitor_head, pi_monitor_count;
static uint32_t pi_monitor_dropped;
static bool pi_monitor_enabled;
static bool avoid_monitor_enabled;
static bool vision_monitor;
static uint32_t vision_report_ms;
static uint32_t avoid_report_ms;
static unsigned avoid_report_votes;
static const char *avoid_report_state, *avoid_report_action;

static void RecordPiLine(const char *line)
{
  strcpy(pi_last, line);
  if (!pi_monitor_enabled) return;
  if (pi_monitor_count == PI_MONITOR_DEPTH) {
    ++pi_monitor_dropped;
    return;
  }
  unsigned tail = (pi_monitor_head + pi_monitor_count) % PI_MONITOR_DEPTH;
  strcpy(pi_monitor_queue[tail], line);
  ++pi_monitor_count;
}

static void ProcessPiMonitor(void)
{
  if (pi_monitor_count == 0U || !Serial_CanWrite(LINK_PC)) return;
  char text[SERIAL_LINE_SIZE + 24U];
  (void)snprintf(text, sizeof(text), "DATA PI_RX text=%s\r\n", pi_monitor_queue[pi_monitor_head]);
  if (Serial_Send(LINK_PC, text)) {
    pi_monitor_head = (uint8_t)((pi_monitor_head + 1U) % PI_MONITOR_DEPTH);
    --pi_monitor_count;
  }
}

static void PiMonitorCommand(SerialLink link, CommandKind kind)
{
  if (link != LINK_PC) {
    (void)Serial_Send(link, "ERR PC_ONLY\r\n");
    return;
  }
  if (kind == CMD_PI_LAST) {
    char text[SERIAL_LINE_SIZE + 64U];
    (void)snprintf(text, sizeof(text), "DATA PI_LAST monitor=%s dropped=%lu text=%s\r\n",
                   pi_monitor_enabled ? "on" : "off", (unsigned long)pi_monitor_dropped, pi_last);
    (void)Serial_Send(link, text);
    return;
  }
  pi_monitor_enabled = kind == CMD_PI_ON;
  if (!pi_monitor_enabled) {
    pi_monitor_head = 0U;
    pi_monitor_count = 0U;
  }
  (void)Serial_Send(link, pi_monitor_enabled ? "OK PI_MONITOR ON\r\n" : "OK PI_MONITOR OFF\r\n");
}

static void CarStop(void)
{
  Mission_Stop();
  Vision_Stop();
  car_active = false;
  ImuPose_CancelCalibration();
  if (Avoid_IsActive()) Avoid_Stop();
  else MX1919_Stop();
}

static void StopMotion(void)
{
  CarStop();
  Arm_Stop();
}

static void ReplyArm(SerialLink link, ArmResult result)
{
  static const char *const replies[] = {
    "OK ARM\r\n", "ERR ARM_DISABLED\r\n", "ERR ARM_BUSY\r\n",
    "ERR RANGE\r\n", "ERR ARM_NEEDS_ZERO\r\n"
  };
  (void)Serial_Send(link, replies[result]);
}

static void Status(SerialLink link, uint32_t now)
{
  char text[180];
  uint32_t elapsed = now - car_started;
  uint32_t remaining = car_active && elapsed < car_duration ? car_duration - elapsed : 0U;
  (void)snprintf(text, sizeof(text),
                 "DATA STATUS car_target=%d,%d car_pwm=%d,%d remaining_ms=%lu arm=%s lidar=%s wdog_reset=%u\r\n",
                 MX1919_GetTarget(0U), MX1919_GetTarget(1U), MX1919_GetApplied(0U), MX1919_GetApplied(1U),
                 (unsigned long)remaining, Arm_IsBusy() ? "moving" : (Arm_IsEnabled() ? "hold" : "disabled"),
                 Lidar_GetStatus().state, (unsigned)watchdog_reset);
  (void)Serial_Send(link, text);
}

static void ArmStatus(SerialLink link)
{
  char text[100];
  int16_t pose[SERVO_COUNT];
  if (!Arm_IsEnabled()) {
    (void)Serial_Send(link, "DATA ARM state=disabled\r\n");
    return;
  }
  Arm_GetPose(pose);
  (void)snprintf(text, sizeof(text), "DATA ARM state=%s deg=%d,%d,%d,%d,%d,%d\r\n",
                 Arm_IsBusy() ? "moving" : "hold", pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
  (void)Serial_Send(link, text);
}

static void AvoidStatusReply(SerialLink link)
{
  char text[288];
  AvoidStatus status = Avoid_GetStatus();
  if (status.has_goal) {
    (void)snprintf(text, sizeof(text),
      "DATA AVOID state=%s heading_deg=%ld target_deg=%ld distance_est_mm=%lu x_mm=%ld y_mm=%ld goal_mm=%d,%d remaining_mm=%lu mode=%s scan_period_ms=%lu odom=%s speed_mm_s=%lu\r\n",
      status.state, (long)status.heading_deg, (long)status.target_deg,
      (unsigned long)status.distance_mm, (long)status.x_mm, (long)status.y_mm,
      (int)status.goal_x_mm, (int)status.goal_y_mm, (unsigned long)status.remaining_mm, status.mode,
      (unsigned long)status.scan_period_ms, status.odometry, (unsigned long)status.speed_mm_s);
  } else {
    (void)snprintf(text, sizeof(text),
      "DATA AVOID state=%s heading_deg=%ld target_deg=%ld distance_est_mm=%lu mode=%s scan_period_ms=%lu odom=%s speed_mm_s=%lu\r\n",
      status.state, (long)status.heading_deg, (long)status.target_deg,
      (unsigned long)status.distance_mm, status.mode, (unsigned long)status.scan_period_ms,
      status.odometry, (unsigned long)status.speed_mm_s);
  }
  (void)Serial_Send(link, text);
}

static void FormatPathReport(char text[48], AvoidPathReport report)
{
  static const char *const verdicts[] = {"clear", "unknown", "blocked"};
  static const char *const evidence[] = {"none", "echo", "no_return", "interpolated", "gap", "history", "far", "filtered"};
  const char *verdict = verdicts[report.clearance];
  const char *source = evidence[report.evidence];
  if (report.evidence == AVOID_NO_EVIDENCE) {
    (void)snprintf(text, 48U, "%s", verdict);
  } else if (report.evidence == AVOID_GAP) {
    (void)snprintf(text, 48U, "%s@%+ddeg:%s/%u.%ucm", verdict, (int)report.bearing_deg, source,
                   (unsigned)report.limit_mm / 10U, (unsigned)report.limit_mm % 10U);
  } else {
    (void)snprintf(text, 48U, "%s@%+ddeg:%s=%u.%u/%u.%ucm",
                   verdict, (int)report.bearing_deg, source,
                   (unsigned)report.range_mm / 10U, (unsigned)report.range_mm % 10U,
                   (unsigned)report.limit_mm / 10U, (unsigned)report.limit_mm % 10U);
  }
}

static void ProcessAvoidMonitor(uint32_t now)
{
  if (!avoid_monitor_enabled || exports[LINK_PC].active || !Serial_CanWrite(LINK_PC)) return;
  AvoidDecision report = Avoid_GetDecision();
  bool active = Avoid_IsActive();
  if (active && report.state == avoid_report_state && report.switch_votes == avoid_report_votes &&
      strcmp(report.action, avoid_report_action) == 0 && now - avoid_report_ms < AVOID_MONITOR_INTERVAL_MS) return;

  char text[SERIAL_TX_SIZE];
  if (!report.has_frame) {
    (void)snprintf(text, sizeof(text), "DATA AVOID_DECISION state=%s action=%s frame=none\r\n",
                   report.state, report.action);
  } else {
    ImuPoseStatus pose = ImuPose_GetStatus(now);
    char straight[48], left[48], right[48], rejoin[48];
    FormatPathReport(straight, report.paths[AVOID_STRAIGHT]);
    FormatPathReport(left, report.paths[AVOID_LEFT]);
    FormatPathReport(right, report.paths[AVOID_RIGHT]);
    FormatPathReport(rejoin, report.rejoin);
    const char *rejoin_label = report.rejoin_path == AVOID_LEFT ? " rejoin_left=" : " rejoin_right=";
    bool checked_rejoin = report.rejoin_path != AVOID_PATH_COUNT;
    (void)snprintf(text, sizeof(text),
                   "DATA AVOID_DECISION state=%s action=%s frame=%lu age_ms=%lu source=%s straight=%s left=%s right=%s%s%s span_deg=%u center_deg=%d occ_lr=%u,%u edge_near=%u reason=%s pwm=%d,%d yaw_cdeg=%ld yaw_valid=%u votes=%u mode=%s dv_mm_s=%lu coh_pct=%lu detail=%s pass_mm=%lu\r\n",
                   report.state, report.action, (unsigned long)report.frame_id,
                   (unsigned long)(now - report.completed_ms), report.combined ? "history" : "frame",
                   straight, left, right, checked_rejoin ? rejoin_label : "", checked_rejoin ? rejoin : "",
                   (unsigned)report.span_deg, (int)report.center_deg,
                   (unsigned)report.left_deg, (unsigned)report.right_deg, (unsigned)report.edge_near, report.reason,
                   (int)MX1919_GetApplied(0U), (int)MX1919_GetApplied(1U), (long)pose.yaw_cdeg,
                   (unsigned)(pose.fresh && pose.yaw_valid), report.switch_votes, Avoid_GetStatus().mode,
                   (unsigned long)pose.peak_dv_mm_s, (unsigned long)pose.coherence_pct, pose.detail,
                   (unsigned long)report.pass_mm);
  }
  if (Serial_Send(LINK_PC, text)) {
    avoid_report_ms = now;
    avoid_report_votes = report.switch_votes;
    avoid_report_state = report.state;
    avoid_report_action = report.action;
    avoid_monitor_enabled = active;
  }
}

static void ImuStatus(SerialLink link, uint32_t now)
{
  char text[166];
  MPU6050_RawData data;
  uint32_t age;
  if (!MPU6050_GetSample(now, &data, &age)) {
    (void)Serial_Send(link, "ERR IMU_UNAVAILABLE\r\n");
    return;
  }
  (void)snprintf(text, sizeof(text),
    "DATA IMU addr=0x%02X id=0x%02X age_ms=%lu accel_mg=%ld,%ld,%ld gyro_mdps=%ld,%ld,%ld\r\n",
    (unsigned)MPU6050_GetAddress(), (unsigned)MPU6050_GetWhoAmI(), (unsigned long)age,
    (long)MPU6050_AccelToMilliG(data.accel_x), (long)MPU6050_AccelToMilliG(data.accel_y),
    (long)MPU6050_AccelToMilliG(data.accel_z), (long)MPU6050_GyroToMilliDps(data.gyro_x),
    (long)MPU6050_GyroToMilliDps(data.gyro_y), (long)MPU6050_GyroToMilliDps(data.gyro_z));
  (void)Serial_Send(link, text);
}

static void ImuPoseReply(SerialLink link, uint32_t now)
{
  ImuPoseStatus status = ImuPose_GetStatus(now);
  char text[288];
  (void)snprintf(text, sizeof(text),
    "DATA IMU_POSE cal=%s fresh=%u up=%u up_z_milli=%ld axes=%s yaw_valid=%u yaw_cdeg=%ld yaw_rate_mdps=%ld forward_mg=%ld left_mg=%ld detail=%s dv_mm_s=%lu coh_pct=%lu\r\n",
    status.calibration, (unsigned)status.fresh, (unsigned)status.up_known,
    (long)status.up_z_milli, status.forward_known ? "aligned" : "unset", (unsigned)status.yaw_valid,
    (long)status.yaw_cdeg, (long)status.yaw_rate_mdps, (long)status.forward_mg, (long)status.left_mg,
    status.detail, (unsigned long)status.peak_dv_mm_s, (unsigned long)status.coherence_pct);
  (void)Serial_Send(link, text);
}

static void ImuCalibrate(SerialLink link, CommandKind kind, uint32_t now)
{
  if (car_active || Avoid_IsActive()) {
    (void)Serial_Send(link, "ERR CAR_BUSY\r\n");
  } else if (ImuPose_IsCalibrating()) {
    (void)Serial_Send(link, "ERR IMU_CAL_BUSY\r\n");
  } else if (kind == CMD_IMU_CAL_STILL) {
    ImuPose_CalibrateStill(now);
    (void)Serial_Send(link, "OK IMU_CAL_STILL\r\n");
  } else if (ImuPose_CalibrateForward(now)) {
    (void)Serial_Send(link, "OK IMU_CAL_FORWARD\r\n");
  } else {
    (void)Serial_Send(link, "ERR IMU_CAL_REQUIRED\r\n");
  }
}

static void MagStatus(SerialLink link, uint32_t now)
{
  char text[125];
  BMM150_Sample data;
  uint32_t age;
  if (!BMM150_GetSample(now, &data, &age)) {
    (void)Serial_Send(link, "ERR MAG_UNAVAILABLE\r\n");
    return;
  }
  (void)snprintf(text, sizeof(text),
    "DATA MAG addr=0x%02X age_ms=%lu field_nt=%ld,%ld,%ld heading_cdeg=%ld\r\n",
    (unsigned)BMM150_I2C_ADDRESS, (unsigned long)age, (long)data.x_nt,
    (long)data.y_nt, (long)data.z_nt, (long)data.heading_cdeg);
  (void)Serial_Send(link, text);
}

static void LidarStatusReply(SerialLink link, uint32_t now)
{
  char text[200];
  LidarStatus status = Lidar_GetStatus();
  const RpScan *scan = Lidar_FreshScan(now);
  if (scan != NULL) {
    (void)snprintf(text, sizeof(text),
      "DATA LIDAR state=%s health=%u code=%u failures=%lu bad_nodes=%lu frame=%lu age_ms=%lu min_mm=%u min_angle_q6=%u valid=%lu\r\n",
      status.state, (unsigned)status.health, (unsigned)status.health_code,
      (unsigned long)status.failures, (unsigned long)status.bad_nodes,
      (unsigned long)scan->frame_id, (unsigned long)(now - scan->completed_ms),
      (unsigned)scan->minimum_mm, (unsigned)scan->minimum_angle_q6, (unsigned long)scan->valid);
  } else {
    (void)snprintf(text, sizeof(text), "DATA LIDAR state=%s health=%u code=%u failures=%lu bad_nodes=%lu frame=unavailable\r\n",
      status.state, (unsigned)status.health, (unsigned)status.health_code,
      (unsigned long)status.failures, (unsigned long)status.bad_nodes);
  }
  (void)Serial_Send(link, text);
}

static void StartExport(SerialLink link, uint32_t now)
{
  FrameExport *frame = &exports[link];
  const RpScan *scan = Lidar_FreshScan(now);
  if (frame->active || scan == NULL) {
    (void)Serial_Send(link, frame->active ? "ERR FRAME_BUSY\r\n" : "ERR FRAME_UNAVAILABLE\r\n");
    return;
  }
  char text[80];
  memcpy(frame->distance, scan->distance_mm, sizeof(frame->distance));
  frame->id = scan->frame_id;
  frame->next = 0U;
  (void)snprintf(text, sizeof(text), "FRAME_BEGIN %lu %u %lu\r\n",
    (unsigned long)frame->id, RP_BINS, (unsigned long)(now - scan->completed_ms));
  frame->active = Serial_Send(link, text);
}

static void ProcessExport(SerialLink link)
{
  FrameExport *frame = &exports[link];
  if (!frame->active || !Serial_CanWrite(link)) return;
  char text[240];
  if (frame->next == RP_BINS) {
    (void)snprintf(text, sizeof(text), "FRAME_END %lu\r\n", (unsigned long)frame->id);
    if (Serial_Send(link, text)) frame->active = false;
    return;
  }

  int used = snprintf(text, sizeof(text), "FRAME_DATA %lu %u", (unsigned long)frame->id, (unsigned)frame->next);
  uint16_t end = (uint16_t)(frame->next + FRAME_BATCH);
  if (end > RP_BINS) end = RP_BINS;
  for (uint16_t i = frame->next; i < end; ++i) {
    used += snprintf(text + used, sizeof(text) - (size_t)used, " %u", (unsigned)frame->distance[i]);
  }
  memcpy(text + used, "\r\n", 3U);
  if (Serial_Send(link, text)) frame->next = end;
}

static void ZigbeeStatus(SerialLink link, uint32_t now)
{
  char text[300];
  if (zigbee_lines == 0U) {
    (void)snprintf(text, sizeof(text), "DATA ZIGBEE lines=0 bad=%lu state=waiting\r\n",
                   (unsigned long)zigbee_bad_lines);
  } else {
    uint32_t age = now - zigbee_rx_ms;
    (void)snprintf(text, sizeof(text), "DATA ZIGBEE lines=%lu bad=%lu age_ms=%lu state=%s text=%s\r\n",
                   (unsigned long)zigbee_lines, (unsigned long)zigbee_bad_lines, (unsigned long)age,
                   age > 2000U ? "stale" : "fresh", zigbee_last);
  }
  (void)Serial_Send(link, text);
}

static void ZigbeeSend(SerialLink link, const char *payload)
{
  char text[SERIAL_LINE_SIZE + 2U];
  (void)snprintf(text, sizeof(text), "%s\r\n", payload);
  bool submitted = Serial_Send(LINK_ZIGBEE, text);
  (void)Serial_Send(link, submitted ? "OK ZIGBEE_QUEUED\r\n" : "ERR ZIGBEE_BUSY\r\n");
}

static void VisionReply(SerialLink link, uint32_t now)
{
  char text[256];
  Vision_Status(text, sizeof(text), now);
  if (Serial_Send(link, text) && link == LINK_PC) {
    vision_report_ms = now;
    vision_monitor = Vision_Active();
  }
}

static void Dispatch(SerialLink link, const Command *cmd, uint32_t now)
{
  if (Mission_Active()) {
    switch (cmd->kind) {
      case CMD_CAR:
        if (!cmd->values[0] && !cmd->values[1]) { Mission_Stop(); break; }
        (void)Serial_Send(link,"ERR MISSION_BUSY\r\n"); return;
      case CMD_STOP: case CMD_CAR_STOP: case CMD_ARM_STOP: case CMD_ARM_DISABLE:
      case CMD_VISION_STOP: case CMD_AVOID_STOP: case CMD_LIDAR_STOP:
        Mission_Stop(); break;
      case CMD_ARM_ENABLE: case CMD_ARM_RESET: case CMD_ARM_PICK: case CMD_ARM_MOVE:
      case CMD_AVOID_GOTO: case CMD_AVOID_START: case CMD_IMU_CAL_STILL: case CMD_IMU_CAL_FORWARD:
      case CMD_LIDAR_START: case CMD_LIDAR_FRAME: case CMD_ZIGBEE_SEND:
      case CMD_VISION_START: case CMD_VISION_DOCK: case CMD_VISION_WATCH:
        (void)Serial_Send(link,"ERR MISSION_BUSY\r\n"); return;
      default: break;
    }
  }
  if (Vision_Active()) {
    if (cmd->kind == CMD_CAR && !cmd->values[0] && !cmd->values[1]) {
      CarStop();
      (void)Serial_Send(link, "OK CAR\r\n");
      return;
    }
    switch (cmd->kind) {
      case CMD_CAR_STOP: case CMD_LIDAR_STOP: case CMD_ARM_STOP: case CMD_ARM_DISABLE:
      case CMD_AVOID_STOP:
        Vision_Stop();
        break;
      case CMD_CAR: case CMD_AVOID_START: case CMD_AVOID_GOTO: case CMD_ARM_ENABLE:
      case CMD_ARM_RESET: case CMD_ARM_PICK: case CMD_ARM_MOVE: case CMD_LIDAR_START:
      case CMD_IMU_CAL_STILL: case CMD_IMU_CAL_FORWARD: case CMD_LIDAR_FRAME:
        (void)Serial_Send(link, "ERR VISION_BUSY\r\n");
        return;
      default: break;
    }
  }
  switch (cmd->kind) {
    case CMD_EMPTY:
      break;
    case CMD_HELP:
      (void)Serial_Send(link, "OK HELP\r\nping | status | stop | !\r\n"
        "mission status | heading | stop | config CD F MM [L]\r\n"
        "car LEFT RIGHT [MS] | car stop\r\n"
        "vision watch | dock [MM [PX]] | start [MM [PX]] | status | stop\r\n"
        "avoid goto X_MM Y_MM | avoid start [DEG] | avoid status | avoid stop\r\n"
        "arm enable | disable | status | stop | reset | pick\r\n"
        "arm move P1 P2 P3 P4 P5 P6 MS\r\n"
        "imu | imu pose | imu cal still | imu cal forward | mag\r\n"
        "lidar start | stop | status | frame\r\n"
        "zigbee status | zigbee send TEXT\r\n"
        "PC only: pi on | pi off | pi last\r\n");
      break;
    case CMD_PING:
      (void)Serial_Send(link, "OK PONG\r\n");
      break;
    case CMD_VISION_WATCH:
    case CMD_VISION_START:
    case CMD_VISION_DOCK:
      if (link != LINK_PC) {
        (void)Serial_Send(link, "ERR PC_ONLY\r\n");
      } else if (car_active || Avoid_IsActive() || Arm_IsBusy() || ImuPose_IsCalibrating() ||
                 exports[LINK_PC].active || exports[LINK_PI].active) {
        (void)Serial_Send(link, "ERR BUSY\r\n");
      } else {
        const char *reply = Vision_Begin((uint16_t)cmd->values[0], (uint16_t)cmd->values[1],
                                         cmd->kind == CMD_VISION_START, now);
        if (reply[0] == 'O') {
          vision_monitor = true;
          vision_report_ms = now;
        }
        (void)Serial_Send(link, reply);
      }
      break;
    case CMD_VISION_STOP:
      Vision_Stop();
      vision_monitor = false;
      (void)Serial_Send(link, "OK VISION_STOP\r\n");
      break;
    case CMD_VISION_STATUS:
      VisionReply(link, now);
      break;
    case CMD_STATUS:
      Status(link, now);
      break;
    case CMD_STOP:
      StopMotion();
      (void)Serial_Send(link, "OK STOP\r\n");
      break;
    case CMD_CAR:
      Avoid_Stop();
      ImuPose_CancelCalibration();
      if (cmd->values[0] == 0 && cmd->values[1] == 0) {
        CarStop();
      } else {
        car_started = now;
        car_duration = cmd->duration_ms;
        car_active = true;
        MX1919_SetDuty(cmd->values[0], cmd->values[1]);
      }
      (void)Serial_Send(link, "OK CAR\r\n");
      break;
    case CMD_CAR_STOP:
      CarStop();
      (void)Serial_Send(link, "OK CAR_STOP\r\n");
      break;
    case CMD_AVOID_START:
    case CMD_AVOID_GOTO:
      if (car_active || Avoid_IsActive()) {
        (void)Serial_Send(link, "ERR CAR_BUSY\r\n");
      } else if (cmd->kind == CMD_AVOID_GOTO) {
        Avoid_Goto(cmd->values[0], cmd->values[1], now);
        avoid_monitor_enabled = true;
        avoid_report_state = NULL;
        (void)Serial_Send(link, "OK AVOID_GOTO\r\n");
      } else {
        Avoid_Start(cmd->values[0], now);
        avoid_monitor_enabled = true;
        avoid_report_state = NULL;
        (void)Serial_Send(link, "OK AVOID_START\r\n");
      }
      break;
    case CMD_AVOID_STOP:
      Avoid_Stop();
      (void)Serial_Send(link, "OK AVOID_STOP\r\n");
      break;
    case CMD_AVOID_STATUS:
      AvoidStatusReply(link);
      break;
    case CMD_ARM_ENABLE:
      Arm_Enable();
      ReplyArm(link, ARM_OK);
      break;
    case CMD_ARM_DISABLE:
      Arm_Disable();
      ReplyArm(link, ARM_OK);
      break;
    case CMD_ARM_MOVE:
      ReplyArm(link, Arm_Move(cmd->values, cmd->duration_ms, now));
      break;
    case CMD_ARM_RESET:
      ReplyArm(link, Arm_Move(servo_zero_pose, 5000U, now));
      break;
    case CMD_ARM_PICK:
      ReplyArm(link, Arm_Pick(now));
      break;
    case CMD_ARM_STOP:
      Arm_Stop();
      ReplyArm(link, ARM_OK);
      break;
    case CMD_ARM_STATUS:
      ArmStatus(link);
      break;
    case CMD_IMU:
      ImuStatus(link, now);
      break;
    case CMD_IMU_POSE:
      ImuPoseReply(link, now);
      break;
    case CMD_IMU_CAL_STILL:
    case CMD_IMU_CAL_FORWARD:
      ImuCalibrate(link, cmd->kind, now);
      break;
    case CMD_MAG:
      MagStatus(link, now);
      break;
    case CMD_PI_ON:
    case CMD_PI_OFF:
    case CMD_PI_LAST:
      PiMonitorCommand(link, cmd->kind);
      break;
    case CMD_LIDAR_START:
    case CMD_LIDAR_STOP:
      if (cmd->kind == CMD_LIDAR_STOP) Avoid_Stop();
      Lidar_Request(cmd->kind == CMD_LIDAR_START);
      (void)Serial_Send(link, "OK LIDAR_QUEUED\r\n");
      break;
    case CMD_LIDAR_STATUS:
      LidarStatusReply(link, now);
      break;
    case CMD_LIDAR_FRAME:
      StartExport(link, now);
      break;
    case CMD_ZIGBEE_STATUS:
      ZigbeeStatus(link, now);
      break;
    case CMD_ZIGBEE_SEND:
      ZigbeeSend(link, cmd->text);
      break;
    case CMD_RANGE:
      (void)Serial_Send(link, "ERR RANGE\r\n");
      break;
    case CMD_INVALID:
      (void)Serial_Send(link, "ERR COMMAND\r\n");
      break;
  }
}

static bool CheckEmergency(void)
{
  uint8_t sources = Serial_TakeEmergency();
  if (sources != 0U) {
    StopMotion();
    stop_ack |= sources;
    if ((sources & (1U << LINK_PI)) != 0U) RecordPiLine("!");
  }
  return sources != 0U;
}

static void PollControl(SerialLink link)
{
  CheckEmergency();
  if (!Serial_CanWrite(link)) return;
  uint8_t bit = (uint8_t)(1U << link);
  if ((stop_ack & bit) != 0U) {
    if (Serial_Send(link, "OK STOP\r\n")) stop_ack &= (uint8_t)~bit;
    return;
  }

  const char *line;
  uint32_t now = HAL_GetTick();
  LineResult result = Serial_ReadLine(link, now, &line);
  if (result == LINE_INVALID) {
    StopMotion();
    (void)Serial_Send(link, "ERR RX_LINE\r\n");
  } else if (result == LINE_READY) {
    if (link == LINK_PI) RecordPiLine(line);
    char input[SERIAL_LINE_SIZE];
    strcpy(input, line);
    if (link == LINK_PC && !strncmp(input,"mission ",8)) {
      char reply[SERIAL_TX_SIZE];
      if (!strcmp(input+8,"status")) Mission_Status(reply,sizeof reply,now);
      else if (!strcmp(input+8,"heading")) Mission_Heading(reply,sizeof reply,now);
      else if (!strcmp(input+8,"points")) { Mission_Points(); return; }
      else if (!strcmp(input+8,"stop")) { Mission_Stop(); strcpy(reply,"OK MISSION_STOP\r\n"); }
      else if (!strncmp(input+8,"config ",7)) Mission_Config(input+15,reply,sizeof reply);
      else strcpy(reply,"ERR MISSION_COMMAND\r\n");
      (void)Serial_Send(link,reply);
      return;
    }
    if (link==LINK_PI && !strncmp(input,"P1 ",3)) {
      char reply[96];
      if (CheckEmergency()) return;
      Mission_Camera(input,now,reply,sizeof reply);
      (void)Serial_Send(link,reply);
      return;
    }
    if (strncmp(input, "V1 ", 3) == 0) {
      if (Mission_Active()) { (void)Serial_Send(link,"ERR USE_P1\r\n"); return; }
      if (CheckEmergency()) return;
      char reply[48];
      if (link == LINK_PI) Vision_Receive(input, now, reply, sizeof(reply));
      else strcpy(reply, "ERR PI_ONLY\r\n");
      (void)Serial_Send(link, reply);
      return;
    }
    Command cmd = Command_Parse(input);
    if (!CheckEmergency()) Dispatch(link, &cmd, now);
  }
}

void RobotApp_Init(void)
{
  watchdog_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  if (!MX1919_Init()) Error_Handler();
  Serial_Init();
  uint32_t now = HAL_GetTick();
  Lidar_Init(now);
  MPU6050_Begin(&hi2c1, now);
  BMM150_Begin(&hi2c2, now);
  Avoid_Init();
  Mission_Init();
  (void)Serial_Send(LINK_PC, "READY CAR_ARM F407 protocol=1\r\n");
}

void RobotApp_Process(void)
{
  Serial_Service();
  CheckEmergency();
  uint32_t now = HAL_GetTick();
  if (car_active && now - car_started >= car_duration) CarStop();
  MX1919_Process(now);
  Arm_Process(now);

  PollControl(LINK_PC);
  PollControl(LINK_PI);
  ProcessExport(LINK_PC);
  ProcessExport(LINK_PI);

  const char *line;
  LineResult received = Serial_ReadLine(LINK_ZIGBEE, HAL_GetTick(), &line);
  if (received == LINE_READY) {
    strcpy(zigbee_last, line);
    if (!CheckEmergency()) Mission_Radio(line,HAL_GetTick(),
        car_active || exports[LINK_PI].active || exports[LINK_PC].active || stop_ack);
    ++zigbee_lines;
    zigbee_rx_ms = HAL_GetTick();
  } else if (received == LINE_INVALID) {
    ++zigbee_bad_lines;
  }

  Lidar_Process(HAL_GetTick());
  CheckEmergency();
  MPU6050_Process(HAL_GetTick(), Avoid_NeedsFastImu() || Vision_Active() || Mission_Active());
  CheckEmergency();
  ImuPose_Process(HAL_GetTick());
  BMM150_Process(HAL_GetTick());
  CheckEmergency();
  Avoid_Process(HAL_GetTick());
  CheckEmergency();
  Vision_Process(HAL_GetTick());
  CheckEmergency();
  Mission_Process(HAL_GetTick());
  CheckEmergency();
  if (vision_monitor && (!Vision_Active() || HAL_GetTick() - vision_report_ms >= 250U) &&
      !exports[LINK_PC].active && Serial_CanWrite(LINK_PC)) VisionReply(LINK_PC, HAL_GetTick());
  ProcessAvoidMonitor(HAL_GetTick());
  if (!exports[LINK_PC].active && !stop_ack) Mission_DebugPoll(HAL_GetTick());
  ProcessPiMonitor();
  (void)HAL_IWDG_Refresh(&hiwdg);
}

void RobotApp_FaultOutputs(void)
{
  /* This also works if clock or peripheral initialization failed. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  const uint16_t a = MX1919_RIGHT_IN1_IN3_Pin | MX1919_RIGHT_IN2_IN4_Pin | ARM_P3_SIG_Pin | ARM_P4_SIG_Pin;
  const uint16_t b = MX1919_LEFT_IN1_IN3_Pin | MX1919_LEFT_IN2_IN4_Pin;
  const uint16_t c = ARM_P1_SIG_Pin | ARM_P2_SIG_Pin | ARM_P5_SIG_Pin | ARM_P6_SIG_Pin;
  GPIOA->BSRR = (uint32_t)a << 16U;
  GPIOB->BSRR = (uint32_t)b << 16U;
  GPIOC->BSRR = (uint32_t)c << 16U;
  GPIO_InitTypeDef gpio = {.Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_PULLDOWN, .Speed = GPIO_SPEED_FREQ_LOW};
  gpio.Pin = a;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = b;
  HAL_GPIO_Init(GPIOB, &gpio);
  gpio.Pin = c;
  HAL_GPIO_Init(GPIOC, &gpio);
}
