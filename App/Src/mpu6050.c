#include "mpu6050.h"

#define WHO_AM_I 0x75U
#define POWER_1 0x6BU
#define RAW_START 0x3BU
#define IO_TIMEOUT_MS 4U
#define SAMPLE_PERIOD_MS 50U
#define FAST_PERIOD_MS 10U
#define RETRY_MS 2000U

typedef enum { PROBE, SENSOR_RESET, CONFIGURE, SAMPLE, RETRY } State;

/* Same configuration as the standalone MPU test, ±2 g, ±250 dps, 100 Hz sensor ODR. */
static const struct {uint8_t reg, value;} settings[] = {
  {POWER_1, 0x01U}, {0x6CU, 0x00U}, {0x1AU, 0x03U}, {0x19U, 9U},
  {0x1BU, 0x00U}, {0x1CU, 0x00U}, {0x6AU, 0x00U}, {0x38U, 0x00U}
};

static I2C_HandleTypeDef *bus;
static State state;
static uint8_t address, identity, setting;
static uint32_t wait_started, wait_ms, sample_ms;
static MPU6050_RawData sample;
static bool available;

static bool Read(uint8_t reg, uint8_t *bytes, uint16_t size)
{
  if (__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY)) return false;
  return HAL_I2C_Mem_Read(bus, (uint16_t)(address << 1U), reg, I2C_MEMADD_SIZE_8BIT,
                          bytes, size, IO_TIMEOUT_MS) == HAL_OK;
}

static bool Write(uint8_t reg, uint8_t value)
{
  if (__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY)) return false;
  return HAL_I2C_Mem_Write(bus, (uint16_t)(address << 1U), reg, I2C_MEMADD_SIZE_8BIT,
                           &value, 1U, IO_TIMEOUT_MS) == HAL_OK;
}

static int16_t SignedWord(const uint8_t *p)
{
  return (int16_t)((uint16_t)p[0] << 8U | p[1]);
}

static void Wait(State next, uint32_t duration)
{
  state = next;
  wait_started = HAL_GetTick();
  wait_ms = duration;
}

static void LostSensor(void)
{
  available = false;
  identity = 0U;
  /* Reset the peripheral state before the next probe. A physically held bus
     still needs wiring or power to recover, so probes stay rate limited. */
  (void)HAL_I2C_DeInit(bus);
  (void)HAL_I2C_Init(bus);
  Wait(RETRY, RETRY_MS);
}

void MPU6050_Begin(I2C_HandleTypeDef *i2c, uint32_t now)
{
  bus = i2c;
  address = 0x68U;
  identity = 0U;
  setting = 0U;
  available = false;
  state = PROBE;
  wait_started = now;
  wait_ms = 0U;
}

void MPU6050_Process(uint32_t now, bool fast)
{
  /* Switch immediately, even if a normal 50 ms interval was pending. */
  uint32_t interval = fast && state == SAMPLE ? FAST_PERIOD_MS : wait_ms;
  if (now - wait_started < interval) return;
  switch (state) {
    case PROBE:
      if (Read(WHO_AM_I, &identity, 1U) && ((identity & 0x7EU) == 0x68U || identity == 0x70U)) {
        Wait(SENSOR_RESET, 0U);
      } else if (address == 0x68U) {
        address = 0x69U;
      } else {
        LostSensor();
      }
      break;
    case SENSOR_RESET:
      if (!Write(POWER_1, 0x80U)) {
        LostSensor();
      } else {
        setting = 0U;
        Wait(CONFIGURE, 100U);
      }
      break;
    case CONFIGURE:
      if (!Write(settings[setting].reg, settings[setting].value)) {
        LostSensor();
      } else if (++setting == sizeof(settings) / sizeof(settings[0])) {
        Wait(SAMPLE, 10U);
      }
      break;
    case SAMPLE: {
      uint8_t data[14];
      if (!Read(RAW_START, data, sizeof(data))) {
        LostSensor();
        break;
      }
      sample = (MPU6050_RawData){
        SignedWord(data), SignedWord(data + 2U), SignedWord(data + 4U), SignedWord(data + 6U),
        SignedWord(data + 8U), SignedWord(data + 10U), SignedWord(data + 12U)
      };
      sample_ms = HAL_GetTick();
      available = true;
      Wait(SAMPLE, SAMPLE_PERIOD_MS);
      break;
    }
    case RETRY:
      address = 0x68U;
      Wait(PROBE, 0U);
      break;
  }
}

bool MPU6050_GetSample(uint32_t now, MPU6050_RawData *data, uint32_t *age_ms)
{
  uint32_t age = now - sample_ms;
  if (!available || age > 250U) return false;
  *data = sample;
  *age_ms = age;
  return true;
}

uint8_t MPU6050_GetAddress(void) { return address; }
uint8_t MPU6050_GetWhoAmI(void) { return identity; }

int32_t MPU6050_AccelToMilliG(int16_t raw) { return ((int32_t)raw * 1000L) / 16384L; }
int32_t MPU6050_GyroToMilliDps(int16_t raw) { return ((int32_t)raw * 1000L) / 131L; }
