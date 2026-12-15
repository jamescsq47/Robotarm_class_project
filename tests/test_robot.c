#undef NDEBUG
#include "robot_app.h"
#include "mission_wire.h"
#include "arm.h"
#include "arm_pwm.h"
#include "i2c.h"
#include "iwdg.h"
#include "mx1919.h"
#include "tim.h"
#include "usart.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t tick, watchdog_refreshes;
static TIM_TypeDef right = {.ARR = 999}, left = {.ARR = 999};
TIM_HandleTypeDef htim2 = {&right}, htim3 = {&left};
GPIO_TypeDef mock_ports[3];
static DMA_HandleTypeDef dma;
UART_HandleTypeDef huart2, huart3, huart4 = {.hdmarx = &dma}, huart5;
I2C_HandleTypeDef hi2c1, hi2c2;
IWDG_HandleTypeDef hiwdg;

static bool imu_present, servo_signal, pc_tx_busy;
static bool mag_present, mag_ready;
static bool mag_cardinal_test;
static int16_t mag_raw_x, mag_raw_y;
static uint8_t last_lidar_command;
static uint8_t *lidar_rx;
static uint16_t lidar_len;
static uint16_t pulses[SERVO_COUNT];
static char pc[5500], pi[5500], zigbee[5500];

uint32_t HAL_GetTick(void) { return tick; }
void Error_Handler(void) { abort(); }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config) { (void)port; (void)config; }
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *watchdog) { (void)watchdog; ++watchdog_refreshes; return HAL_OK; }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{ (void)timer; (void)channel; return HAL_OK; }
void ArmPwm_Set(const uint16_t values[SERVO_COUNT]) { memcpy(pulses, values, sizeof(pulses)); }
void ArmPwm_Start(const uint16_t values[SERVO_COUNT]) { servo_signal = true; ArmPwm_Set(values); }
void ArmPwm_Stop(void) { servo_signal = false; }

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart)
{ uart->rx = NULL; uart->ErrorCode = 0U; return HAL_OK; }

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length)
{ assert(length == 1U); uart->rx = bytes; return HAL_OK; }

HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length)
{
  char *log = uart == &huart3 ? pc : (uart == &huart2 ? pi : zigbee);
  size_t used = strlen(log);
  assert(used + length < sizeof(pc));
  memcpy(log + used, bytes, length);
  log[used + length] = '\0';
  if (!(uart == &huart3 && pc_tx_busy)) HAL_UART_TxCpltCallback(uart);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length)
{
  assert(uart == &huart4);
  lidar_rx = bytes;
  lidar_len = length;
  dma.remaining = length;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *bytes, uint16_t length, uint32_t ms)
{
  assert(uart == &huart4 && length == 2U && bytes[0] == 0xA5U && ms == 2U);
  last_lidar_command = bytes[1];
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *bus) { (void)bus; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *bus) { (void)bus; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t size,
                                    uint8_t *data, uint16_t length, uint32_t timeout)
{
  assert(size == I2C_MEMADD_SIZE_8BIT && timeout == 4U);
  if (bus == &hi2c2) {
    assert(addr == (0x13U << 1U));
    if (!mag_present) return HAL_ERROR;
    const uint8_t trim_x1y1[] = {mag_cardinal_test ? 0 : 4, mag_cardinal_test ? 0 : 254};
    const uint8_t trim_z4x2y2[] = {23, 0, 0, 0};
    const uint8_t trim_z2_to_xy1[] = {0, 4, 0, 128, 0, 4, 0, 0, 0, 0};
    uint8_t measurement[] = {0, 4, 128, 253, 114, 0, mag_ready ? 1 : 0, 16};
    if (mag_cardinal_test) {
      uint16_t raw_x=(uint16_t)(mag_raw_x*8), raw_y=(uint16_t)(mag_raw_y*8);
      measurement[0]=(uint8_t)raw_x; measurement[1]=(uint8_t)(raw_x>>8);
      measurement[2]=(uint8_t)raw_y; measurement[3]=(uint8_t)(raw_y>>8);
    }
    switch (reg) {
      case 0x40: assert(length == 1U); data[0] = 0x32; break;
      case 0x5D: assert(length == sizeof(trim_x1y1)); memcpy(data, trim_x1y1, length); break;
      case 0x62: assert(length == sizeof(trim_z4x2y2)); memcpy(data, trim_z4x2y2, length); break;
      case 0x68: assert(length == sizeof(trim_z2_to_xy1)); memcpy(data, trim_z2_to_xy1, length); break;
      case 0x42: assert(length == sizeof(measurement)); memcpy(data, measurement, length); break;
      default: assert(false); break;
    }
    return HAL_OK;
  }
  assert(bus == &hi2c1);
  if (!imu_present || addr != (0x69U << 1U)) return HAL_ERROR;
  if (reg == 0x75U && length == 1U) {
    data[0] = 0x68U;
  } else {
    assert(reg == 0x3BU && length == 14U);
    memset(data, 0, length);
    data[4] = 0x40U;
    data[8] = 0xFFU;
    data[9] = 0x7DU;
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t size,
                                     uint8_t *data, uint16_t length, uint32_t timeout)
{
  assert(size == I2C_MEMADD_SIZE_8BIT && length == 1U && timeout == 4U);
  if (bus == &hi2c2) {
    assert(addr == (0x13U << 1U));
    if (!mag_present) return HAL_ERROR;
    switch (reg) {
      case 0x4B: assert(data[0] == 0x01); break;
      case 0x4E: assert(data[0] == 0x07); break;
      case 0x51: assert(data[0] == 0x04); break;
      case 0x52: assert(data[0] == 0x07); break;
      case 0x4C: assert(data[0] == 0x28); break;
      default: assert(false); break;
    }
    return HAL_OK;
  }
  assert(bus == &hi2c1 && addr == (0x69U << 1U));
  return imu_present ? HAL_OK : HAL_ERROR;
}

static void Feed(UART_HandleTypeDef *uart, const char *text)
{
  while (*text != '\0') {
    assert(uart->rx != NULL);
    *uart->rx = (uint8_t)*text++;
    uart->rx = NULL;
    HAL_UART_RxCpltCallback(uart);
  }
}

static void DmaFeed(const uint8_t *data, size_t length)
{
  while (length-- != 0U) {
    lidar_rx[lidar_len - dma.remaining] = *data++;
    if (--dma.remaining == lidar_len / 2U) HAL_UART_RxHalfCpltCallback(&huart4);
    if (dma.remaining == 0U) {
      dma.remaining = lidar_len;
      HAL_UART_RxCpltCallback(&huart4);
    }
  }
}

static void Step(uint32_t elapsed)
{
  tick += elapsed;
  uint32_t before = watchdog_refreshes;
  RobotApp_Process();
  assert(watchdog_refreshes == before + 1U);
  assert(right.CCR[0] == 0U || right.CCR[1] == 0U);
  assert(left.CCR[2] == 0U || left.CCR[3] == 0U);
}

static void Send(UART_HandleTypeDef *uart, const char *cmd)
{
  if (uart == &huart3) pc[0] = '\0';
  if (uart == &huart2) pi[0] = '\0';
  Feed(uart, cmd);
  Step(0U);
}

static void TestMotionAndLinks(void)
{
  RobotApp_Init();
  assert(strstr(pc, "READY CAR_ARM") && !servo_signal && right.CCR[0] == 0U && left.CCR[2] == 0U);
  Send(&huart3, "arm move 10 20 30 40 50 60 2000\r\n");
  assert(strstr(pc, "ERR ARM_DISABLED"));
  Send(&huart3, "arm enable\r\n");
  assert(strstr(pc, "OK ARM") && servo_signal && pulses[0] == 500U);
  Send(&huart3, "arm move 0 90 0 0 0 180 100\r\n");
  assert(Arm_IsBusy());
  Send(&huart2, "car 40 40 400\n");
  assert(strstr(pi, "OK CAR") && !strstr(pc, "OK CAR"));
  Step(20U);
  assert(pulses[1] == 625U && pulses[5] == 750U);
  assert(left.CCR[2] != 0U && right.CCR[0] != 0U);
  Send(&huart3, "car 101 40\r");
  assert(strstr(pc, "ERR RANGE") && MX1919_GetTarget(0U) == 40);
  Send(&huart3, "car 10 10 60000000000000000000000000\r");
  assert(strstr(pc, "ERR RANGE"));
  Send(&huart3, "arm pick\r");
  assert(strstr(pc, "ERR ARM_BUSY"));
  Step(380U);
  assert(right.CCR[0] == 0U && left.CCR[2] == 0U && Arm_IsBusy());
  Step(40U);
  assert(!Arm_IsBusy() && pulses[5] == 2500U);
  Send(&huart3, "arm pick\r");
  assert(strstr(pc, "ERR ARM_NEEDS_ZERO"));

  Send(&huart3, "arm reset\r");
  Send(&huart2, "car 30 30 1000\n");
  Step(20U);
  pc_tx_busy = true;
  Send(&huart3, "status\r");
  Feed(&huart3, "car 80 80\r\n!");
  Feed(&huart2, "car 40 40\n");
  Step(20U);
  assert(!Arm_IsBusy() && servo_signal && left.CCR[2] == 0U && right.CCR[0] == 0U);
  uint16_t held = pulses[5];
  pc_tx_busy = false;
  HAL_UART_TxCpltCallback(&huart3);
  Step(20U);
  assert(strstr(pc, "OK STOP"));
  Send(&huart3, "\r\nPiNg\r\n");
  assert(strstr(pc, "OK PONG") && pulses[5] == held);

  Send(&huart2, "car 10 10\r");
  Feed(&huart5, "stop! Test from DL-20\r\n");
  Step(20U);
  assert(MX1919_GetTarget(0U) == 10);
  Send(&huart2, "zigbee status\n");
  assert(strstr(pi, "text=stop! Test from DL-20"));
  Send(&huart3, "zigbee send Hello DL-20\r\n");
  assert(strcmp(zigbee, "Hello DL-20\r\n") == 0 && strstr(pc, "OK ZIGBEE_QUEUED"));

  Send(&huart2, "car 40");
  assert(pi[0] == '\0');
  Step(1000U);
  assert(strstr(pi, "ERR RX_LINE") && !MX1919_GetTarget(0U));
  Send(&huart2, " 40\r\n");
  assert(!MX1919_GetTarget(0U));
  Send(&huart3, "arm disable\r\n");
  assert(!servo_signal);
}

static void TestPickAndDriveReversal(void)
{
  Send(&huart3, "arm enable\n");
  Send(&huart3, "arm pick\n");
  assert(strstr(pc, "OK ARM") && Arm_IsBusy());
  const ArmStage expected[] = {
    {{0,90,80,0,0,0},2000U,0U},
    {{0,155,80,0,0,0},3000U,500U},
    {{0,155,80,0,0,90},2000U,500U},
    {{0,90,80,0,0,90},3000U,0U},
    {{0,0,0,0,0,80},2000U,0U}
  };
  uint32_t began = tick;
  for (unsigned stage = 0; stage < sizeof(expected) / sizeof(expected[0]); ++stage) {
    uint16_t from[SERVO_COUNT], end[SERVO_COUNT];
    memcpy(from, pulses, sizeof(from));
    assert(Servo_PoseToPulse(expected[stage].pose, end));
    for (uint32_t ms = 20U; ms <= expected[stage].move_ms; ms += 20U) {
      Step(20U);
      assert(Arm_IsBusy() && pulses[0] == 500U && pulses[4] == 500U);
      if (stage == 3U) assert(pulses[2] == from[2] && pulses[5] == from[5]);
      if (ms == expected[stage].move_ms / 5U) {
        /* At 20% of the time the eased trajectory covers 1/8 of the travel. */
        for (unsigned axis = 0; axis < SERVO_COUNT; ++axis)
          assert(abs(8 * ((int)pulses[axis] - from[axis]) - ((int)end[axis] - from[axis])) <= 4);
      }
    }
    assert(memcmp(pulses, end, sizeof(end)) == 0);
    for (uint32_t ms = 0; ms < 40U + expected[stage].hold_ms; ms += 20U) {
      assert(Arm_IsBusy());
      Step(20U);
      assert(memcmp(pulses, end, sizeof(end)) == 0);
    }
  }
  assert(!Arm_IsBusy() && servo_signal && tick - began == 13200U);

  Send(&huart2, "car 40 40 3000\n");
  Step(20U);
  assert(left.CCR[2] != 0U && right.CCR[0] != 0U);
  Send(&huart2, "car -40 -40 3000\n");
  Step(10U);
  assert(left.CCR[2] == 0U && right.CCR[0] == 0U);
  for (unsigned i = 0U; i < 49U; ++i) Step(10U);
  assert(left.CCR[3] == 0U && right.CCR[1] == 0U);
  Step(10U);
  assert(left.CCR[3] != 0U && right.CCR[1] != 0U);

  for (unsigned i = 0U; i < 1060U; ++i) Feed(&huart2, "7");
  Step(0U);
  assert(strstr(pi, "ERR RX_LINE") && right.CCR[1] == 0U);
  Feed(&huart2, "\n");
  tick = UINT32_MAX - 40U;
  Send(&huart2, "car -10 -10 100\r\n");
  Step(50U);
  assert(MX1919_GetTarget(1U) == -10);
  Step(50U);
  assert(!MX1919_GetTarget(1U));
}

static void TestSensors(void)
{
  Send(&huart3, "imu\n");
  assert(strstr(pc, "ERR IMU_UNAVAILABLE"));
  imu_present = true;
  Step(2001U);
  for (unsigned i = 0U; i < 22U; ++i) Step(10U);
  Send(&huart2, "imu\r\n");
  assert(strstr(pi, "addr=0x69") && strstr(pi, "accel_mg=0,0,1000 gyro_mdps=-1000,0,0"));
  imu_present = false;
  Step(50U);
  Send(&huart2, "imu\n");
  assert(strstr(pi, "ERR IMU_UNAVAILABLE"));

  Send(&huart3, "lidar start\r");
  assert(last_lidar_command == 0x25U);
  Step(150U);
  assert(last_lidar_command == 0x50U);
  const uint8_t info[27] = {0xA5U, 0x5AU, 20U, 0U, 0U, 0U, 0x04U};
  DmaFeed(info, 3U);
  Step(1U);
  DmaFeed(info + 3U, sizeof(info) - 3U);
  Step(1U);
  assert(last_lidar_command == 0x52U);
  const uint8_t health[] = {0xA5U, 0x5AU, 3U, 0U, 0U, 0U, 0x06U, 0U, 0U, 0U};
  DmaFeed(health, sizeof(health));
  Step(1U);
  assert(last_lidar_command == 0x20U);
  const uint8_t scan[] = {0xA5U, 0x5AU, 5U, 0U, 0U, 0x40U, 0x81U,
                         0x45U, 1U, 0U, 0xA0U, 0x0FU,
                         0x46U, 1U, 5U, 0xD0U, 0x07U,
                         0x45U, 1U, 0U, 0xA0U, 0x0FU};
  DmaFeed(scan, sizeof(scan));
  Step(1U);
  Send(&huart2, "lidar status\n");
  assert(strstr(pi, "state=scanning") && strstr(pi, "min_mm=500"));
  Send(&huart2, "lidar frame\n");
  for (unsigned i = 0U; i < 14U; ++i) Step(1U);
  assert(strstr(pi, "FRAME_BEGIN 1 360 ") && strstr(pi, "FRAME_DATA 1 0 1000 ") &&
         strstr(pi, "FRAME_DATA 1 330 ") && strstr(pi, "FRAME_END 1"));
  /* Keep scans flowing until the IMU-free start enters radar mode. */
  Send(&huart3, "avoid start\n");
  for (unsigned n = 0; n < 80U; ++n) {
    pc[0] = 0;
    DmaFeed(scan + 12U, 10U);
    Step(100U);
  }
  assert(strstr(pc, "DATA AVOID_DECISION") && strstr(pc, " pwm=0,0 yaw_cdeg="));
  assert(strstr(pc, " yaw_valid=0 votes=0 mode=radar dv_mm_s=0 coh_pct=0 detail=none pass_mm=0\r\n"));
  Send(&huart3, "avoid stop\n");
  Step(1001U);
  Send(&huart2, "lidar frame\n");
  assert(strstr(pi, "ERR FRAME_UNAVAILABLE"));
  Send(&huart3, "lidar stop\n");
  assert(last_lidar_command == 0x25U);
  Send(&huart3, "lidar status\n");
  assert(strstr(pc, "state=stopped"));
}

static void TestTurnRamp(void)
{
  MX1919_Stop();
  MX1919_StartDuty(40, 40);
  Step(10U);
  assert(MX1919_GetApplied(0) == 40 && MX1919_GetApplied(1) == 40);
  MX1919_Stop();
  MX1919_StartDuty(100, 0);
  Step(10U);
  assert(MX1919_GetApplied(0) == 100 && MX1919_GetApplied(1) == 0);
  MX1919_Stop();
  MX1919_StartDuty(35, 35);
  Step(10U);
  assert(MX1919_GetApplied(0) == 35 && MX1919_GetApplied(1) == 35);
  MX1919_SetDuty(0, 100);
  for (unsigned n = 0; n < 64; ++n) Step(10U);
  assert(MX1919_GetApplied(0) == 0 && MX1919_GetApplied(1) == 99);
  Step(10U);
  assert(MX1919_GetApplied(1) == 100);
  MX1919_SetDuty(35, 35);
  Step(10U);
  assert(MX1919_GetApplied(0) == 1 && MX1919_GetApplied(1) == 99);
  for (unsigned n = 0; n < 64; ++n) Step(10U);
  MX1919_SetDuty(100, 0);
  for (unsigned n = 0; n < 65; ++n) Step(10U);
  assert(MX1919_GetApplied(0) == 100 && MX1919_GetApplied(1) == 0);
  MX1919_Stop();
  MX1919_StartDuty(-35, 0);
  Step(10U);
  assert(MX1919_GetApplied(0) == 0);
  MX1919_Stop();
}

static void TestFullDuty(void)
{
  Send(&huart3, "car 100 100 2000\r\n");
  assert(strstr(pc, "OK CAR") && MX1919_GetTarget(0U) == 100 && MX1919_GetTarget(1U) == 100);

  for (unsigned i = 0U; i < 99U; ++i) Step(10U);
  assert(left.CCR[2] == 990U && right.CCR[0] == 990U);
  Step(10U);
  assert(left.CCR[2] == left.ARR + 1U && right.CCR[0] == right.ARR + 1U);
  assert(left.CCR[3] == 0U && right.CCR[1] == 0U);

  Send(&huart3, "car 100 -101 2000\r\n");
  assert(strstr(pc, "ERR RANGE") && MX1919_GetTarget(1U) == 100);
  Step(999U);
  assert(left.CCR[2] == left.ARR + 1U && right.CCR[0] == right.ARR + 1U);
  Step(1U);
  assert(left.CCR[2] == 0U && right.CCR[0] == 0U);
}

static void TestMagnetometer(void)
{
  Send(&huart3, "mag\r\n");
  assert(strstr(pc, "ERR MAG_UNAVAILABLE"));
  mag_present = true;
  mag_ready = true;
  imu_present = true;
  Step(2001U);
  for (unsigned i = 0U; i < 28U; ++i) Step(10U);

  Send(&huart3, "mag\r\n");
  assert(strstr(pc, "DATA MAG addr=0x13") &&
         strstr(pc, "field_nt=42000,-26000,34000 heading_cdeg=23824"));
  Send(&huart3, "mission heading\r\n");
  assert(strstr(pc, "map_cdeg=23824 ") && strstr(pc, "model=y_forward x_offset_cdeg=9000 trim_cdeg=0"));
  Send(&huart2, "mag\n");
  assert(strstr(pi, "DATA MAG addr=0x13"));

  mag_ready = false;
  Step(251U);
  Send(&huart3, "mag\r\n");
  assert(strstr(pc, "ERR MAG_UNAVAILABLE"));
  Send(&huart3, "mission heading\r\n");
  assert(strstr(pc,"ERR MAP_FIELD"));
  Send(&huart3, "imu\r\n");
  assert(strstr(pc, "DATA IMU addr=0x69"));

  /* On reconnect the chip reloads its trim. Feed actual packed sensor
     registers through the driver and both UART commands for N, E, S, W. */
  mag_cardinal_test=true;
  mag_ready = true;
  Step(2001U);
  for (unsigned i = 0U; i < 12U; ++i) Step(10U);
  static const int16_t xy[][2]={{0,64},{-64,0},{0,-64},{64,0},{-64,64},{64,64}};
  static const int expected[]={0,9000,18000,27000,4500,31500};
  for (unsigned k=0;k<sizeof expected/sizeof expected[0];++k) {
    mag_raw_x=xy[k][0]; mag_raw_y=xy[k][1];
    for (unsigned i=0;i<5;++i) Step(10U);
    char key[40];
    Send(&huart3, "mag\r\n");
    snprintf(key,sizeof key,"heading_cdeg=%d\r\n",expected[k]);
    assert(strstr(pc,key));
    Send(&huart3, "mission heading\r\n");
    snprintf(key,sizeof key,"map_cdeg=%d ",expected[k]);
    assert(strstr(pc,key));
  }
}

static void TestPiMonitor(void)
{
  pc[0] = '\0';
  Send(&huart2, "ping\r\n");
  assert(strcmp(pi, "OK PONG\r\n") == 0 && pc[0] == '\0');
  Send(&huart3, "pi last\r\n");
  assert(strstr(pc, "monitor=off dropped=0 text=ping\r\n"));
  Send(&huart2, "pi on\r\n");
  assert(strcmp(pi, "ERR PC_ONLY\r\n") == 0);

  Send(&huart3, "pi on\r\n");
  assert(strcmp(pc, "OK PI_MONITOR ON\r\n") == 0);
  Send(&huart2, "PiNg\t\r\n");
  assert(strcmp(pi, "OK PONG\r\n") == 0);
  assert(strstr(pc, "DATA PI_RX text=PiNg\t\r\n"));
  Send(&huart2, "!");
  assert(strcmp(pi, "OK STOP\r\n") == 0);
  assert(strstr(pc, "DATA PI_RX text=!\r\n"));
  Send(&huart2, "\r\n");

  pc_tx_busy = true;
  Send(&huart3, "ping\r\n");
  for (unsigned i = 0U; i < 6U; ++i) {
    char command[16];
    (void)snprintf(command, sizeof(command), "msg%u\r\n", i);
    Send(&huart2, command);
    assert(strcmp(pi, "ERR COMMAND\r\n") == 0);
  }
  assert(strcmp(pc, "OK PONG\r\n") == 0);
  pc_tx_busy = false;
  HAL_UART_TxCpltCallback(&huart3);
  for (unsigned i = 0U; i < 5U; ++i) Step(1U);
  assert(strcmp(pc, "OK PONG\r\nDATA PI_RX text=msg0\r\nDATA PI_RX text=msg1\r\n"
                    "DATA PI_RX text=msg2\r\nDATA PI_RX text=msg3\r\n") == 0);
  Send(&huart3, "pi last\r\n");
  assert(strstr(pc, "monitor=on dropped=2 text=msg5\r\n"));

  Send(&huart3, "pi off\r\n");
  Send(&huart2, "status\r\n");
  assert(strcmp(pc, "OK PI_MONITOR OFF\r\n") == 0);
  assert(strstr(pi, "DATA STATUS"));
  Send(&huart3, "pi last\r\n");
  assert(strstr(pc, "monitor=off dropped=2 text=status\r\n"));
}

static void TestAvoidCommands(void)
{
  Send(&huart3, "help\r\n");
  assert(strstr(pc, "avoid goto X_MM Y_MM") && strstr(pc, "pi on | pi off | pi last"));
  Send(&huart3, "avoid start 91\r\n");
  assert(strcmp(pc, "ERR RANGE\r\n") == 0);
  Send(&huart3, "avoid goto -1 0\r\n");
  assert(strcmp(pc, "ERR RANGE\r\n") == 0);
  Send(&huart3, "avoid goto 2000 0 extra\r\n");
  assert(strcmp(pc, "ERR COMMAND\r\n") == 0);

  Send(&huart3, "car 20 20 1000\r\n");
  Send(&huart3, "avoid start\r\n");
  assert(strcmp(pc, "ERR CAR_BUSY\r\n") == 0);
  Send(&huart3, "car stop\r\n");
  Send(&huart3, "avoid goto 2000 0\r\n");
  assert(strstr(pc, "OK AVOID_GOTO\r\n") == pc);
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=calibrating") && strstr(pc, "goal_mm=2000,0 remaining_mm=2000"));
  assert(strstr(pc, "odom=none speed_mm_s=0\r\n"));
  assert(MX1919_GetTarget(0U) == 0 && MX1919_GetTarget(1U) == 0);

  Send(&huart2, "car 20 20 1000\n");
  assert(strcmp(pi, "OK CAR\r\n") == 0);
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=idle"));
  Send(&huart3, "car stop\r\n");

  Send(&huart2, "avoid start -25\n");
  assert(strcmp(pi, "OK AVOID_START\r\n") == 0);
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=calibrating") && strstr(pc, "target_deg=-25"));
  Send(&huart3, "!");
  assert(strstr(pc, "OK STOP\r\n") == pc);
  Send(&huart3, "\r\n");
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=idle") && MX1919_GetTarget(0U) == 0 && MX1919_GetTarget(1U) == 0);

  Send(&huart3, "avoid start\r\n");
  assert(strstr(pc, "OK AVOID_START\r\n"
                    "DATA AVOID_DECISION state=calibrating action=stop frame=none\r\n") == pc);
  Send(&huart3, "lidar stop\r\n");
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=idle"));

  Send(&huart3, "avoid start\r\n");
  pc[0] = '\0';
  Step(100U);
  assert(pc[0] == '\0');
  Step(100U);
  assert(strstr(pc, "DATA AVOID_DECISION state=calibrating action=stop frame=none\r\n") == pc);
  Send(&huart3, "avoid stop\r\n");
  assert(strstr(pc, "OK AVOID_STOP\r\n"
                    "DATA AVOID_DECISION state=idle action=stop frame=none\r\n") == pc);
  pc[0] = '\0';
  Step(200U);
  assert(pc[0] == '\0');
  Send(&huart3, "avoid status\r\n");
  assert(strstr(pc, "state=idle"));
}

static void TestImuPoseCommands(void)
{
  Send(&huart3, "help\r\n");
  assert(strstr(pc, "imu cal still | imu cal forward") && strstr(pc, "pi last\r\n"));
  Send(&huart3, "imu cal forward\r\n");
  assert(strcmp(pc, "ERR IMU_CAL_REQUIRED\r\n") == 0);
  Send(&huart3, "imu cal still extra\r\n");
  assert(strcmp(pc, "ERR COMMAND\r\n") == 0);
  Send(&huart3, "imu cal still\r\n");
  assert(strcmp(pc, "OK IMU_CAL_STILL\r\n") == 0);
  Send(&huart3, "avoid start\r\n");
  assert(strstr(pc, "OK AVOID_START\r\n") == pc);
  Send(&huart3, "avoid stop\r\n");
  Send(&huart3, "imu cal still\r\n");
  assert(strcmp(pc, "OK IMU_CAL_STILL\r\n") == 0);
  for (unsigned i = 0U; i < 22U; ++i) Step(50U);
  Send(&huart3, "imu pose\r\n");
  assert(strstr(pc, "cal=ready fresh=1 up=1 up_z_milli=1000 axes=unset yaw_valid=1 yaw_cdeg=0"));
  Send(&huart3, "avoid goto 2000 0\r\n");
  assert(strstr(pc, "OK AVOID_GOTO\r\n") == pc);
  Send(&huart3, "avoid stop\r\n");
  Send(&huart3, "imu cal forward\r\n");
  assert(strcmp(pc, "OK IMU_CAL_FORWARD\r\n") == 0);
  Send(&huart3, "!");
  assert(strcmp(pc, "OK STOP\r\n") == 0);
  Send(&huart3, "\r\n");
  Send(&huart3, "imu pose\r\n");
  assert(strstr(pc, "cal=cancelled"));
}

static void TestVisionLink(void)
{
  /* Golden packet generated by vision_uart.encode, not a mock parser. */
  Send(&huart2, "V1 12 2 -250 -64 88 40 6A52\r\n");
  assert(!strcmp(pi, "OK V1 12\r\n"));
  Send(&huart3, "vision status\r\n");
  assert(strstr(pc, "state=idle") && strstr(pc, "x=-250 bearing_ddeg=-64 width_px=88"));
  /* Same delayed sample used in the Pi installation self-test. */
  Send(&huart2, "V1 13 2 250 64 88 220 7BAE\r\n");
  assert(!strcmp(pi, "OK V1 13\r\n"));
  Send(&huart3, "vision status\r\n");
  assert(strstr(pc, "seq=13 lock=2 fresh=1") && strstr(pc, "age_ms=220"));
  Send(&huart2, "vision start\r\n");
  assert(!strcmp(pi, "ERR PC_ONLY\r\n"));
  Send(&huart3, "vision dock 99\r\n");
  assert(!strcmp(pc, "ERR RANGE\r\n"));
  Send(&huart3, "arm disable\r\n");
  Send(&huart3, "vision start\r\n");
  assert(strstr(pc, "ERR ARM_ENABLE_AND_ZERO"));
  Send(&huart3, "vision watch\r\n");
  assert(strstr(pc, "OK VISION"));
  Send(&huart3, "vision dock\r\n");
  assert(strstr(pc, "OK VISION"));
  Send(&huart3, "vision status\r\n");
  assert(strstr(pc, "goal_mm=117"));
  Send(&huart2, "car 90 90\r\n");
  assert(strstr(pi, "ERR VISION_BUSY"));
  Send(&huart3, "avoid start\r\n");
  assert(strstr(pc, "ERR VISION_BUSY"));
  Send(&huart3, "!");
  Send(&huart3, "\r\n");
  Send(&huart3, "vision status\r\n");
  assert(strstr(pc, "state=idle") && !MX1919_GetTarget(0) && !MX1919_GetTarget(1));
}

static void TestMissionLinks(void)
{
  Send(&huart3, "mission config 0 150 117\r\n");
  assert(strstr(pc,"OK MISSION_CONFIG"));
  zigbee[0]=0;
  char point[64]="W1 42 A 0 0 0 1000";
  assert(WireSeal(point,sizeof point));
  Send(&huart5, point);
  assert(strstr(pc,"name=A ") && strstr(pc,"az_cdeg=-1 dir=NA"));
  assert(strstr(zigbee,"C1 42 ready wait_b "));
  Send(&huart2, "P1 42 7 2 0 0 120 40 0 41AC\r\n");
  assert(strstr(pi,"S1 42 7 ready "));
  Send(&huart5, "W1 42 B 0 0 1000 2850 0 0 F26F\r\n");
  for (int i=0;i<6;i++) Step(1);
  assert(strstr(pc,"name=TARGET north_mm=2850 west_mm=0 up_mm=-1000"));
  Send(&huart3, "mission points\r\n");
  for (int i=0;i<5;i++) Step(1);
  assert(strstr(pc,"name=A ") && strstr(pc,"name=TARGET "));
  Send(&huart3, "mission status\r\n");
  assert(strstr(pc, "id=42 state=heading"));
  Send(&huart3, "car 60 60 1000\r\n");
  assert(strstr(pc, "ERR MISSION_BUSY"));
  Send(&huart3, "arm pick\r\n");
  assert(strstr(pc, "ERR MISSION_BUSY"));
  Send(&huart3, "!\r\n");
  Send(&huart3, "mission status\r\n");
  assert(strstr(pc, "state=fault reason=cancel"));
}

int main(void)
{
  TestMotionAndLinks();
  TestPickAndDriveReversal();
  TestSensors();
  TestFullDuty();
  TestTurnRamp();
  TestMagnetometer();
  TestPiMonitor();
  TestAvoidCommands();
  TestImuPoseCommands();
  TestVisionLink();
  TestMissionLinks();
  puts("robot integration checks passed");
  return 0;
}
