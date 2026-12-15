#include "bmm150.h"
#include <math.h>

#define CHIP_ID_REG 0x40U
#define CHIP_ID 0x32U
#define DATA_X_LSB 0x42U
#define POWER_CONTROL 0x4BU
#define IO_TIMEOUT_MS 4U
#define POLL_MS 25U
#define MAX_SAMPLE_AGE_MS 250U
#define RETRY_MS 2000U

typedef enum { POWER_ON, IDENTIFY, READ_TRIM, CONFIGURE, SAMPLE } State;

static const struct {uint8_t reg, size;} trim_blocks[] = {
  {0x5DU, 2U}, {0x62U, 4U}, {0x68U, 10U}
};
static const struct {uint8_t reg, value;} settings[] = {
  {0x4EU, 0x07U}, /* Enable all three axes. */
  {0x51U, 0x04U}, {0x52U, 0x07U}, /* Regular preset repetitions. */
  {0x4CU, 0x28U} /* Normal mode at 20 Hz. */
};

static I2C_HandleTypeDef *bus;
static State state;
static uint8_t step;
static uint32_t wait_started, wait_ms, sample_ms;
static uint8_t trim[3][10];
static BMM150_Sample sample;
static bool available;

static bool Read(uint8_t reg, uint8_t *bytes, uint16_t size)
{
  if (__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY)) return false;
  return HAL_I2C_Mem_Read(bus, BMM150_I2C_ADDRESS << 1U, reg, I2C_MEMADD_SIZE_8BIT,
                          bytes, size, IO_TIMEOUT_MS) == HAL_OK;
}

static bool Write(uint8_t reg, uint8_t value)
{
  if (__HAL_I2C_GET_FLAG(bus, I2C_FLAG_BUSY)) return false;
  return HAL_I2C_Mem_Write(bus, BMM150_I2C_ADDRESS << 1U, reg, I2C_MEMADD_SIZE_8BIT,
                           &value, 1U, IO_TIMEOUT_MS) == HAL_OK;
}

static uint16_t Word(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[1] << 8U | p[0]);
}

static int16_t SignedField(const uint8_t *p, unsigned padding)
{
  int32_t value = Word(p) >> padding;
  if ((p[1] & 0x80U) != 0U) value -= 1L << (16U - padding);
  return (int16_t)value;
}

static bool Convert(const uint8_t data[8])
{
  int16_t raw_x = SignedField(data, 3U);
  int16_t raw_y = SignedField(data + 2U, 3U);
  int16_t raw_z = SignedField(data + 4U, 1U);
  uint16_t hall = Word(data + 6U) >> 2U;
  uint16_t xyz1 = Word(trim[2] + 4U) & 0x7FFFU;
  uint16_t z1 = Word(trim[2] + 2U);
  int16_t z2 = (int16_t)Word(trim[2]);
  if (raw_x == -4096 || raw_y == -4096 || raw_z == -16384 ||
      hall == 0U || xyz1 == 0U || z1 == 0U || z2 == 0) return false;

  /* Factory trim compensation, in µT, following the Bosch BMM150 SensorAPI equations. */
  float ratio = (float)xyz1 / hall - 1.0f;
  float xy_gain = (256.0f + ratio * (trim[2][9] + ratio * (int8_t)trim[2][8])) / 131072.0f;
  float x = raw_x * xy_gain * (160.0f + (int8_t)trim[1][2]) + (int8_t)trim[0][0] * 0.5f;
  float y = raw_y * xy_gain * (160.0f + (int8_t)trim[1][3]) + (int8_t)trim[0][1] * 0.5f;
  float z_divisor = z2 + (float)z1 * hall / 32768.0f;
  if (z_divisor == 0.0f) return false;
  float z = ((raw_z - (int16_t)Word(trim[1])) * 2048.0f -
             (int16_t)Word(trim[2] + 6U) * ((int32_t)hall - xyz1) / 64.0f) / z_divisor;
  if (!(fabsf(x) < 10000.0f && fabsf(y) < 10000.0f && fabsf(z) < 10000.0f)) return false;

  sample.x_nt = (int32_t)lroundf(x * 1000.0f);
  sample.y_nt = (int32_t)lroundf(y * 1000.0f);
  sample.z_nt = (int32_t)lroundf(z * 1000.0f);
  sample.heading_cdeg = -1;
  if (sample.x_nt != 0 || sample.y_nt != 0) {
    /* Level car mount: forward = +Y, left = -X. Preserve the sensor axes
       in field_nt and rotate only the clockwise magnetic heading. */
    int32_t angle = (int32_t)lroundf(atan2f(-x, y) * 5729.57795f);
    sample.heading_cdeg = angle < 0 ? angle + 36000 : angle;
  }
  return true;
}

static void Retry(void)
{
  available = false;
  (void)HAL_I2C_DeInit(bus);
  (void)HAL_I2C_Init(bus);
  state = POWER_ON;
  wait_started = HAL_GetTick();
  wait_ms = RETRY_MS;
}

void BMM150_Begin(I2C_HandleTypeDef *i2c, uint32_t now)
{
  bus = i2c;
  state = POWER_ON;
  available = false;
  wait_started = now;
  wait_ms = 0U;
}

void BMM150_Process(uint32_t now)
{
  if (now - wait_started < wait_ms) return;
  switch (state) {
    case POWER_ON:
      if (!Write(POWER_CONTROL, 0x01U)) {
        Retry();
        return;
      }
      state = IDENTIFY;
      wait_started = HAL_GetTick();
      wait_ms = 5U;
      break;
    case IDENTIFY: {
      uint8_t id;
      if (!Read(CHIP_ID_REG, &id, 1U) || id != CHIP_ID) {
        Retry();
        return;
      }
      state = READ_TRIM;
      step = 0U;
      wait_ms = 0U;
      break;
    }
    case READ_TRIM:
      if (!Read(trim_blocks[step].reg, trim[step], trim_blocks[step].size)) {
        Retry();
        return;
      }
      if (++step == sizeof(trim_blocks) / sizeof(trim_blocks[0])) {
        state = CONFIGURE;
        step = 0U;
      }
      break;
    case CONFIGURE:
      if (!Write(settings[step].reg, settings[step].value)) {
        Retry();
        return;
      }
      if (++step == sizeof(settings) / sizeof(settings[0])) {
        state = SAMPLE;
        wait_started = HAL_GetTick();
        sample_ms = wait_started;
        wait_ms = POLL_MS;
      }
      break;
    case SAMPLE: {
      uint8_t data[8];
      if (!Read(DATA_X_LSB, data, sizeof(data))) {
        Retry();
        return;
      }
      wait_started = HAL_GetTick();
      if ((data[6] & 1U) != 0U) {
        available = Convert(data);
        sample_ms = wait_started;
      } else if (wait_started - sample_ms > MAX_SAMPLE_AGE_MS) {
        Retry();
      }
      break;
    }
  }
}

bool BMM150_GetSample(uint32_t now, BMM150_Sample *data, uint32_t *age_ms)
{
  uint32_t age = now - sample_ms;
  if (!available || age > MAX_SAMPLE_AGE_MS) return false;
  *data = sample;
  *age_ms = age;
  return true;
}
