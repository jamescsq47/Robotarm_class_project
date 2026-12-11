#include "rplidar_protocol.h"
#include <string.h>

enum { HEADER = 0, PAYLOAD = 1, SAMPLES = 2 };

static void Emit(RpParser *p, RpEvent *event)
{
  if (p->handler != NULL) p->handler(p->user, event);
}

void RpParser_Init(RpParser *p, RpEventHandler handler, void *user)
{
  memset(p, 0, sizeof(*p));
  p->handler = handler;
  p->user = user;
}

void RpParser_Expect(RpParser *p, uint8_t response_type)
{
  p->expected = response_type;
  p->phase = HEADER;
  p->used = 0U;
}

static uint8_t FirstByteValid(uint8_t value)
{
  return ((value ^ (value >> 1U)) & 1U) != 0U;
}

static void FeedSample(RpParser *p, uint8_t byte)
{
  p->buffer[p->used++] = byte;
  /* Sliding five-byte window resynchronizes after corrupt/dropped bytes.
     Standard SCAN has structural check bits, not a CRC. */
  while (p->used != 0U &&
         (!FirstByteValid(p->buffer[0]) ||
          (p->used >= 2U && (p->buffer[1] & 1U) == 0U) ||
          (p->used >= 3U &&
           ((((uint32_t)p->buffer[2] << 8U) | p->buffer[1]) >> 1U) >= 360U * 64U)))
  {
    --p->used;
    memmove(p->buffer, p->buffer + 1U, p->used);
    ++p->bad_nodes;
  }
  if (p->used == 5U)
  {
    RpEvent event = {0};
    event.event = RP_EVENT_POINT;
    event.point.start = p->buffer[0] & 1U;
    event.point.quality = p->buffer[0] >> 2U;
    event.point.angle_q6 = (uint16_t)((((uint16_t)p->buffer[2] << 8U) |
                                      p->buffer[1]) >> 1U);
    event.point.distance_q2 = (uint16_t)(((uint16_t)p->buffer[4] << 8U) | p->buffer[3]);
    p->used = 0U;
    ++p->nodes;
    Emit(p, &event);
  }
}

void RpParser_Feed(RpParser *p, const uint8_t *data, size_t count)
{
  for (size_t i = 0U; i < count; ++i)
  {
    uint8_t byte = data[i];
    if (p->phase == SAMPLES)
    {
      FeedSample(p, byte);
      continue;
    }
    if (p->phase == PAYLOAD)
    {
      p->buffer[p->used++] = byte;
      uint8_t needed = p->expected == RP_ANS_INFO ? 20U : 3U;
      if (p->used == needed)
      {
        RpEvent event = {0};
        event.event = p->expected == RP_ANS_INFO ? RP_EVENT_INFO : RP_EVENT_HEALTH;
        event.type = p->expected;
        event.length = needed;
        memcpy(event.payload, p->buffer, needed);
        p->used = 0U;
        p->phase = HEADER;
        Emit(p, &event);
      }
      continue;
    }
    if (p->used == 0U)
    {
      if (byte == 0xA5U) p->buffer[p->used++] = byte;
      continue;
    }
    if (p->used == 1U && byte != 0x5AU)
    {
      p->used = byte == 0xA5U ? 1U : 0U;
      continue;
    }
    p->buffer[p->used++] = byte;
    if (p->used == 7U)
    {
      uint32_t word = (uint32_t)p->buffer[2] | ((uint32_t)p->buffer[3] << 8U) |
                      ((uint32_t)p->buffer[4] << 16U) | ((uint32_t)p->buffer[5] << 24U);
      RpEvent event = {0};
      event.event = RP_EVENT_DESCRIPTOR;
      event.length = word & 0x3FFFFFFFU;
      event.mode = (uint8_t)(word >> 30U);
      event.type = p->buffer[6];
      uint32_t needed = p->expected == RP_ANS_INFO ? 20U :
                        (p->expected == RP_ANS_HEALTH ? 3U : 5U);
      uint8_t expected_mode = p->expected == RP_ANS_SCAN ? 1U : 0U;
      p->used = 0U;
      if ((p->expected != RP_ANS_INFO && p->expected != RP_ANS_HEALTH &&
           p->expected != RP_ANS_SCAN) ||
          event.type != p->expected || event.length != needed || event.mode != expected_mode)
      {
        ++p->bad_descriptors;
        event.event = RP_EVENT_BAD_DESCRIPTOR;
        Emit(p, &event);
        continue;
      }
      p->phase = p->expected == RP_ANS_SCAN ? SAMPLES : PAYLOAD;
      Emit(p, &event);
    }
  }
}

void RpScan_Init(RpScan *scan)
{
  memset(scan, 0, sizeof(*scan));
}

void RpScan_Invalidate(RpScan *scan)
{
  RpScan_Init(scan); /* no stale frame may masquerade as a new measurement */
}

static void BeginFrame(RpScan *s, uint32_t now)
{
  memset(s->building, 0, sizeof(s->building));
  memset(s->building_sampled, 0, sizeof(s->building_sampled));
  s->building_points = 0U;
  s->building_valid = 0U;
  s->building_minimum = 0U;
  s->building_minimum_angle = 0U;
  s->started_ms = now;
}

void RpScan_Add(RpScan *s, const RpPoint *point, uint32_t now)
{
  if (point->start)
  {
    if (s->synchronized)
    {
      memcpy(s->distance_mm, s->building, sizeof(s->distance_mm));
      memcpy(s->sampled, s->building_sampled, sizeof(s->sampled));
      s->points = s->building_points;
      s->valid = s->building_valid;
      s->minimum_mm = s->building_minimum;
      s->minimum_angle_q6 = s->building_minimum_angle;
      s->period_ms = (uint32_t)(now - s->started_ms);
      s->completed_ms = now;
      ++s->frame_id;
      s->available = 1U;
      memset(s->sector_mm, 0, sizeof(s->sector_mm));
      for (uint16_t a = 0U; a < RP_BINS; ++a)
      {
        uint16_t d = s->distance_mm[a];
        uint16_t *sector = &s->sector_mm[a / 30U];
        if (d != 0U && (*sector == 0U || d < *sector)) *sector = d;
      }
    }
    s->synchronized = 1U;
    BeginFrame(s, now);
  }
  if (!s->synchronized) return; /* ignore a partial rotation at connection */
  ++s->building_points;
  if (point->angle_q6 >= 360U * 64U) return;
  uint16_t degree = point->angle_q6 / 64U;
  s->building_sampled[degree] = 1U;
  uint16_t mm = point->distance_q2 / 4U;
  if (mm == 0U) return;
  ++s->building_valid;
  if (s->building[degree] == 0U || mm < s->building[degree])
    s->building[degree] = mm;
  if (s->building_minimum == 0U || mm < s->building_minimum)
  {
    s->building_minimum = mm;
    s->building_minimum_angle = point->angle_q6;
  }
}

uint16_t RpScan_SectorMinimum(const RpScan *s, uint16_t center, uint16_t width)
{
  if (!s->available || width > 180U) return 0U;
  uint16_t minimum = 0U;
  center %= 360U;
  for (int32_t delta = -(int32_t)width; delta <= (int32_t)width; ++delta)
  {
    uint16_t degree = (uint16_t)(((int32_t)center + delta + 360) % 360);
    uint16_t d = s->distance_mm[degree];
    if (d != 0U && (minimum == 0U || d < minimum)) minimum = d;
  }
  return minimum;
}
