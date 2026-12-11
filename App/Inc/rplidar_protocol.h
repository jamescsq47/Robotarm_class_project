#ifndef RPLIDAR_PROTOCOL_H
#define RPLIDAR_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>

#define RP_ANS_INFO 0x04U
#define RP_ANS_HEALTH 0x06U
#define RP_ANS_SCAN 0x81U
#define RP_BINS 360U

typedef struct {
  uint16_t angle_q6;
  uint16_t distance_q2;
  uint8_t quality;
  uint8_t start;
} RpPoint;

typedef enum {
  RP_EVENT_DESCRIPTOR, RP_EVENT_INFO, RP_EVENT_HEALTH,
  RP_EVENT_POINT, RP_EVENT_BAD_DESCRIPTOR
} RpEventType;

typedef struct {
  RpEventType event;
  uint8_t type;
  uint32_t length;
  uint8_t mode;
  uint8_t payload[20];
  RpPoint point;
} RpEvent;

typedef void (*RpEventHandler)(void *user, const RpEvent *event);
typedef struct {
  RpEventHandler handler;
  void *user;
  uint8_t expected;
  uint8_t phase;
  uint8_t used;
  uint8_t buffer[20];
  uint32_t bad_nodes;
  uint32_t bad_descriptors;
  uint32_t nodes;
} RpParser;

typedef struct {
  uint16_t building[RP_BINS];
  uint16_t distance_mm[RP_BINS];
  uint8_t building_sampled[RP_BINS];
  uint8_t sampled[RP_BINS]; /* A node was received, including zero-distance nodes. */
  uint16_t sector_mm[12];
  uint16_t minimum_mm;
  uint16_t minimum_angle_q6;
  uint16_t building_minimum;
  uint16_t building_minimum_angle;
  uint32_t points;
  uint32_t valid;
  uint32_t building_points;
  uint32_t building_valid;
  uint32_t frame_id;
  uint32_t started_ms;
  uint32_t completed_ms;
  uint32_t period_ms;
  uint8_t synchronized;
  uint8_t available;
} RpScan;

void RpParser_Init(RpParser *parser, RpEventHandler handler, void *user);
void RpParser_Expect(RpParser *parser, uint8_t response_type);
void RpParser_Feed(RpParser *parser, const uint8_t *data, size_t count);
void RpScan_Init(RpScan *scan);
void RpScan_Invalidate(RpScan *scan);
void RpScan_Add(RpScan *scan, const RpPoint *point, uint32_t now);
uint16_t RpScan_SectorMinimum(const RpScan *scan, uint16_t center_deg, uint16_t half_width_deg);
#endif
