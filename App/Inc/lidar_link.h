#pragma once

#include <stdbool.h>
#include "rplidar_protocol.h"

typedef struct {
  const char *state;
  uint8_t health;
  uint16_t health_code;
  uint32_t failures;
  uint32_t bad_nodes;
} LidarStatus;

void Lidar_Init(uint32_t now);
void Lidar_Request(bool start);
void Lidar_Process(uint32_t now);
const RpScan *Lidar_FreshScan(uint32_t now);
LidarStatus Lidar_GetStatus(void);
void Lidar_DmaBoundary(void);
void Lidar_UartFault(void);
