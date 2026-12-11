#undef NDEBUG
#include "rplidar_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static RpEvent last;
static unsigned int point_events, descriptors, bad_headers;
static void Event(void *user, const RpEvent *event)
{
  (void)user;
  last = *event;
  if (event->event == RP_EVENT_POINT) ++point_events;
  if (event->event == RP_EVENT_DESCRIPTOR) ++descriptors;
  if (event->event == RP_EVENT_BAD_DESCRIPTOR) ++bad_headers;
}
static void Point(uint8_t out[5], uint16_t angle_q6, uint16_t distance_q2, uint8_t start)
{
  uint16_t angle = (uint16_t)((angle_q6 << 1U) | 1U);
  out[0] = (uint8_t)((17U << 2U) | (start ? 1U : 2U));
  out[1] = (uint8_t)angle; out[2] = (uint8_t)(angle >> 8U);
  out[3] = (uint8_t)distance_q2; out[4] = (uint8_t)(distance_q2 >> 8U);
}
int main(void)
{
  RpParser parser;
  RpParser_Init(&parser, Event, NULL);
  RpParser_Expect(&parser, RP_ANS_INFO);
  const uint8_t info_header[] = {0x00,0xA5,0xA5,0x5A,20,0,0,0,4};
  for (size_t i=0; i<sizeof(info_header); ++i) RpParser_Feed(&parser, info_header+i, 1);
  assert(last.event == RP_EVENT_DESCRIPTOR && descriptors == 1);
  uint8_t info[20] = {0x41,1,1,18,1,2,3,4};
  RpParser_Feed(&parser, info, 7); RpParser_Feed(&parser, info+7, 13);
  assert(last.event == RP_EVENT_INFO && !memcmp(last.payload,info,20));
  RpParser_Expect(&parser, RP_ANS_HEALTH);
  const uint8_t health[] = {0xA5,0x5A,3,0,0,0,6,0,0,0};
  RpParser_Feed(&parser, health, sizeof(health));
  assert(last.event == RP_EVENT_HEALTH && last.payload[0] == 0);
  RpParser_Expect(&parser, RP_ANS_SCAN);
  const uint8_t malformed[] = {0xA5,0x5A,84,0,0,0x40,0x82};
  RpParser_Feed(&parser, malformed, sizeof(malformed));
  assert(bad_headers == 1 && point_events == 0);
  const uint8_t scan_header[] = {0xA5,0x5A,5,0,0,0x40,0x81};
  RpParser_Feed(&parser,scan_header,sizeof(scan_header));
  uint8_t bytes[5];
  Point(bytes, (uint16_t)(123U*64U+32U), 2001, 1);
  for (unsigned int i=0; i<5; ++i) RpParser_Feed(&parser,bytes+i,1);
  assert(point_events==1 && last.point.start==1 && last.point.quality==17);
  assert(last.point.angle_q6==7904 && last.point.distance_q2==2001);
  uint8_t junk[5]={0,0,0,0,0};
  RpParser_Feed(&parser,junk,sizeof(junk));
  Point(bytes,359U*64U,0,0);
  RpParser_Feed(&parser,bytes,sizeof(bytes));
  assert(last.point.angle_q6==359U*64U && last.point.distance_q2==0);
  assert(parser.bad_nodes>=5);
  RpScan scan; RpScan_Init(&scan);
  RpPoint p={64,4000,20,0};
  RpScan_Add(&scan,&p,10);
  assert(!scan.available && !scan.synchronized);
  p.start=1; p.angle_q6=0; p.distance_q2=4000;
  RpScan_Add(&scan,&p,100);
  p.start=0; p.angle_q6=0; p.distance_q2=2000;
  RpScan_Add(&scan,&p,110);
  p.angle_q6=359U*64U; p.distance_q2=1200;
  RpScan_Add(&scan,&p,120);
  p.angle_q6=90U*64U; p.distance_q2=0;
  RpScan_Add(&scan,&p,130);
  assert(!scan.available);
  p.start=1; p.angle_q6=0; p.distance_q2=8000;
  RpScan_Add(&scan,&p,200);
  assert(scan.available && scan.frame_id==1 && scan.period_ms==100);
  assert(scan.points==4 && scan.valid==3);
  assert(scan.distance_mm[0]==500 && scan.distance_mm[359]==300);
  assert(scan.distance_mm[90]==0 && scan.minimum_mm==300);
  assert(scan.sampled[0] && scan.sampled[359]);
  assert(scan.sampled[90] && !scan.sampled[91]);
  assert(RpScan_SectorMinimum(&scan,0,15)==300);
  assert(RpScan_SectorMinimum(&scan,90,15)==0);
  assert(scan.sector_mm[0]==500 && scan.sector_mm[11]==300);
  RpScan_Add(&scan,&p,300);
  assert(scan.sampled[0] && !scan.sampled[90] && !scan.sampled[359]);
  RpScan_Invalidate(&scan);
  assert(!scan.available && RpScan_SectorMinimum(&scan,0,15)==0);
  assert(!scan.sampled[0]);
  RpScan_Init(&scan);
  p.start=1; RpScan_Add(&scan,&p,UINT32_MAX-49U);
  RpScan_Add(&scan,&p,50);
  assert(scan.period_ms==100U);
  puts("PASS protocol: info/health descriptors, fragments, Standard nodes, Q6/Q2,");
  puts("resync, unsupported format rejection, scan boundaries, unknown bins,");
  puts("nearest-per-degree, wrapped sectors, invalidation and tick rollover.");
  return 0;
}
