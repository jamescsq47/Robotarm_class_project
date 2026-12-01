#include "lidar_link.h"
#include "usart.h"

#define DMA_SIZE 4096U
#define DMA_HALF (DMA_SIZE / 2U)
#define DMA_BUDGET 1024U
#define REPLY_TIMEOUT_MS 1500U
#define BOOT_WAIT_MS 1500U
#define STREAM_TIMEOUT_MS 3000U
#define STALE_MS 1000U

typedef enum {
  STOPPED, DRAINING, WAIT_INFO, INFO_READY, WAIT_HEALTH, HEALTH_READY,
  WAIT_SCAN, SCANNING, RETRY, HEALTH_FAULT
} LidarState;

static RpParser parser;
static RpScan scan;
static LidarState state;
static uint32_t since, boot_ms, last_point_ms, failures;
static bool running_requested, request_pending, boot_ready, dma_running;
static uint8_t health = UINT8_MAX;
static uint16_t health_code;
static uint8_t dma_buffer[DMA_SIZE];
static volatile uint32_t dma_halves;
static volatile bool dma_fault;
static uint32_t consumed;

static void Enter(LidarState next, uint32_t now)
{
  state = next;
  since = now;
}

static bool Send(uint8_t command)
{
  uint8_t bytes[] = {0xA5U, command};
  return HAL_UART_Transmit(&huart4, bytes, sizeof(bytes), 2U) == HAL_OK;
}

static bool Produced(uint32_t *produced)
{
  for (unsigned attempt = 0U; attempt < 4U; ++attempt) {
    uint32_t before = dma_halves;
    __DMB();
    uint32_t position = (DMA_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx)) % DMA_SIZE;
    __DMB();
    if (before == dma_halves && (before & 1U) == position / DMA_HALF) {
      *produced = before * DMA_HALF + position % DMA_HALF;
      return true;
    }
  }
  return false;
}

static bool StartDma(void)
{
  (void)HAL_UART_AbortReceive(&huart4);
  dma_halves = 0U;
  consumed = 0U;
  dma_fault = false;
  __HAL_UART_CLEAR_OREFLAG(&huart4);
  dma_running = HAL_UART_Receive_DMA(&huart4, dma_buffer, DMA_SIZE) == HAL_OK;
  return dma_running;
}

static void OnEvent(void *user, const RpEvent *event)
{
  (void)user;
  uint32_t now = HAL_GetTick();
  if (state == WAIT_INFO && event->event == RP_EVENT_INFO) {
    Enter(INFO_READY, now);
  } else if (state == WAIT_HEALTH && event->event == RP_EVENT_HEALTH) {
    health = event->payload[0];
    health_code = (uint16_t)(event->payload[1] | (uint16_t)(event->payload[2] << 8U));
    Enter(HEALTH_READY, now);
  } else if (state == WAIT_SCAN && event->event == RP_EVENT_DESCRIPTOR && event->type == RP_ANS_SCAN) {
    last_point_ms = now;
    Enter(SCANNING, now);
  } else if (state == SCANNING && event->event == RP_EVENT_POINT) {
    last_point_ms = now;
    RpScan_Add(&scan, &event->point, now);
  }
}

static void Invalidate(void)
{
  RpScan_Invalidate(&scan);
  RpParser_Expect(&parser, 0U);
}

static void Fail(uint32_t now)
{
  ++failures;
  Invalidate();
  (void)Send(0x25U);
  Enter(RETRY, now);
}

static void Query(uint8_t cmd, uint8_t answer, LidarState next, uint32_t now)
{
  RpParser_Expect(&parser, answer);
  if (Send(cmd)) Enter(next, now);
  else Fail(now);
}

static void Pump(uint32_t now)
{
  uint32_t produced;
  if (!dma_running || !Produced(&produced)) return;
  if (state == DRAINING) {
    consumed = produced;
    return;
  }
  uint32_t pending = produced - consumed;
  /* Keep some headroom for DMA progress while software reads the ring. */
  if (pending > DMA_SIZE - DMA_BUDGET / 2U) {
    Fail(now);
    return;
  }
  if (pending > DMA_BUDGET) pending = DMA_BUDGET;
  while (pending != 0U) {
    uint32_t offset = consumed % DMA_SIZE;
    uint32_t chunk = DMA_SIZE - offset;
    if (chunk > pending) chunk = pending;
    RpParser_Feed(&parser, dma_buffer + offset, chunk);
    consumed += chunk;
    pending -= chunk;
  }
}

void Lidar_Init(uint32_t now)
{
  RpParser_Init(&parser, OnEvent, NULL);
  RpScan_Init(&scan);
  boot_ms = now;
  Enter(STOPPED, now);
  /* The C1 may have stayed powered through an STM32 reset. */
  request_pending = true;
}

void Lidar_Request(bool start)
{
  running_requested = start;
  request_pending = true;
  Invalidate();
}

void Lidar_Process(uint32_t now)
{
  if (!boot_ready) boot_ready = now - boot_ms >= BOOT_WAIT_MS;
  if (request_pending && (!running_requested || boot_ready)) {
    request_pending = false;
    if (running_requested) {
      health = UINT8_MAX;
      health_code = 0U;
      if (StartDma() && Send(0x25U)) Enter(DRAINING, now);
      else Fail(now);
    } else {
      if (Send(0x25U)) {
        (void)HAL_UART_AbortReceive(&huart4);
        dma_running = false;
        Enter(STOPPED, now);
      } else {
        ++failures;
        Enter(RETRY, now);
      }
    }
    return;
  }
  if (state == STOPPED || state == HEALTH_FAULT) return;
  if (state == RETRY) {
    if (now - since >= 3000U) request_pending = true;
    return;
  }
  if (dma_fault) {
    Fail(now);
    return;
  }
  Pump(now);
  /* Events can move the state and set timestamps while parsing DMA bytes. */
  now = HAL_GetTick();
  switch (state) {
    case DRAINING:
      if (now - since >= 150U) Query(0x50U, RP_ANS_INFO, WAIT_INFO, now);
      break;
    case INFO_READY:
      Query(0x52U, RP_ANS_HEALTH, WAIT_HEALTH, now);
      break;
    case HEALTH_READY:
      if (health <= 1U) Query(0x20U, RP_ANS_SCAN, WAIT_SCAN, now);
      else {
        (void)Send(0x25U);
        (void)HAL_UART_AbortReceive(&huart4);
        dma_running = false;
        Enter(HEALTH_FAULT, now);
      }
      break;
    case WAIT_INFO:
    case WAIT_HEALTH:
    case WAIT_SCAN:
      if (now - since >= REPLY_TIMEOUT_MS) Fail(now);
      break;
    case SCANNING:
      if (now - last_point_ms >= STREAM_TIMEOUT_MS) Fail(now);
      break;
    default:
      break;
  }
}

const RpScan *Lidar_FreshScan(uint32_t now)
{
  return state == SCANNING && scan.available && now - scan.completed_ms <= STALE_MS ? &scan : NULL;
}

LidarStatus Lidar_GetStatus(void)
{
  static const char *const names[] = {
    "stopped", "draining", "wait_info", "info_ready", "wait_health", "health_ready",
    "wait_scan", "scanning", "retry", "health_fault"
  };
  return (LidarStatus){names[state], health, health_code, failures, parser.bad_nodes};
}

void Lidar_DmaBoundary(void) { ++dma_halves; }
void Lidar_UartFault(void) { dma_fault = true; }
