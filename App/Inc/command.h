#pragma once

#include <stdint.h>

typedef enum {
  CMD_EMPTY, CMD_INVALID, CMD_RANGE, CMD_HELP, CMD_PING, CMD_STATUS, CMD_STOP,
  CMD_CAR, CMD_CAR_STOP, CMD_ARM_ENABLE, CMD_ARM_DISABLE, CMD_ARM_MOVE,
  CMD_ARM_RESET, CMD_ARM_PICK, CMD_ARM_STOP, CMD_ARM_STATUS, CMD_IMU,
  CMD_LIDAR_START, CMD_LIDAR_STOP, CMD_LIDAR_STATUS, CMD_LIDAR_FRAME,
  CMD_ZIGBEE_STATUS, CMD_ZIGBEE_SEND, CMD_MAG, CMD_PI_ON, CMD_PI_OFF, CMD_PI_LAST,
  CMD_AVOID_START, CMD_AVOID_STOP, CMD_AVOID_STATUS, CMD_AVOID_GOTO,
  CMD_IMU_POSE, CMD_IMU_CAL_STILL, CMD_IMU_CAL_FORWARD
} CommandKind;

typedef struct {
  CommandKind kind;
  int16_t values[6];
  uint32_t duration_ms;
  const char *text;
} Command;

/* The returned text, if present, points into the mutable input line. */
Command Command_Parse(char *line);
