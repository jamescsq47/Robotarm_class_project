#include "command.h"
#include "mx1919.h"
#include "servo_motion.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

static char *SkipSpace(char *p)
{
  while (*p == ' ' || *p == '\t') ++p;
  return p;
}

static char *Word(char **cursor)
{
  char *start = SkipSpace(*cursor);
  char *p = start;
  while (*p != '\0' && *p != ' ' && *p != '\t') ++p;
  if (*p != '\0') *p++ = '\0';
  *cursor = p;
  return start;
}

static bool Equal(const char *actual, const char *expected)
{
  for (; *actual != '\0' && *expected != '\0'; ++actual, ++expected) {
    char c = *actual;
    if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
    if (c != *expected) return false;
  }
  return *actual == *expected;
}

static bool Number(const char *word, int32_t min, int32_t max, int32_t *value)
{
  bool negative = *word == '-';
  if (negative || *word == '+') ++word;
  if (*word == '\0') return false;
  int32_t n = 0;
  while (*word >= '0' && *word <= '9') {
    n = 10 * n + (*word++ - '0');
    if (n > (negative ? -min : max)) return false;
  }
  n = negative ? -n : n;
  if (*word != '\0' || n < min || n > max) return false;
  *value = n;
  return true;
}

static Command ParseCar(char *cursor)
{
  Command cmd = {.kind = CMD_RANGE, .duration_ms = 1000U};
  char *left = Word(&cursor);
  int32_t value;
  if (Equal(left, "stop")) {
    cmd.kind = *SkipSpace(cursor) == '\0' ? CMD_CAR_STOP : CMD_INVALID;
    return cmd;
  }
  if (!Number(left, -MX1919_MAX_DUTY_PERCENT, MX1919_MAX_DUTY_PERCENT, &value)) return cmd;
  cmd.values[0] = (int16_t)value;
  if (!Number(Word(&cursor), -MX1919_MAX_DUTY_PERCENT, MX1919_MAX_DUTY_PERCENT, &value)) return cmd;
  cmd.values[1] = (int16_t)value;
  char *duration = Word(&cursor);
  if (*duration != '\0') {
    if (!Number(duration, 100, 10000, &value)) return cmd;
    cmd.duration_ms = (uint32_t)value;
  }
  cmd.kind = *SkipSpace(cursor) == '\0' ? CMD_CAR : CMD_INVALID;
  return cmd;
}

static Command ParseMove(char *cursor)
{
  Command cmd = {.kind = CMD_RANGE};
  int32_t value;
  for (unsigned i = 0U; i < SERVO_COUNT; ++i) {
    if (!Number(Word(&cursor), 0, 180, &value)) return cmd;
    cmd.values[i] = (int16_t)value;
  }
  if (!Number(Word(&cursor), SERVO_RAMP_STEP_MS, SERVO_MAX_MOVE_MS, &value) ||
      (uint32_t)value % SERVO_RAMP_STEP_MS != 0U) return cmd;
  cmd.duration_ms = (uint32_t)value;
  cmd.kind = *SkipSpace(cursor) == '\0' ? CMD_ARM_MOVE : CMD_INVALID;
  return cmd;
}

Command Command_Parse(char *line)
{
  static const struct {const char *word; const char *subword; CommandKind kind;} fixed[] = {
    {"help", "", CMD_HELP}, {"ping", "", CMD_PING}, {"status", "", CMD_STATUS},
    {"stop", "", CMD_STOP}, {"imu", "", CMD_IMU}, {"mag", "", CMD_MAG},
    {"arm", "enable", CMD_ARM_ENABLE},
    {"arm", "disable", CMD_ARM_DISABLE}, {"arm", "reset", CMD_ARM_RESET},
    {"arm", "pick", CMD_ARM_PICK}, {"arm", "stop", CMD_ARM_STOP}, {"arm", "status", CMD_ARM_STATUS},
    {"lidar", "start", CMD_LIDAR_START}, {"lidar", "stop", CMD_LIDAR_STOP},
    {"lidar", "", CMD_LIDAR_STATUS}, {"lidar", "status", CMD_LIDAR_STATUS},
    {"lidar", "frame", CMD_LIDAR_FRAME}, {"zigbee", "", CMD_ZIGBEE_STATUS},
    {"zigbee", "status", CMD_ZIGBEE_STATUS},
    {"pi", "on", CMD_PI_ON}, {"pi", "off", CMD_PI_OFF}, {"pi", "last", CMD_PI_LAST},
    {"avoid", "stop", CMD_AVOID_STOP}, {"avoid", "status", CMD_AVOID_STATUS},
    {"vision", "watch", CMD_VISION_WATCH}, {"vision", "status", CMD_VISION_STATUS},
    {"vision", "stop", CMD_VISION_STOP},
    {"imu", "pose", CMD_IMU_POSE}
  };
  char *first = Word(&line);
  if (*first == '\0') return (Command){.kind = CMD_EMPTY};
  if (Equal(first, "car") || Equal(first, "m")) return ParseCar(line);
  char *second = Word(&line);
  if (Equal(first, "vision") && (Equal(second, "start") || Equal(second, "dock"))) {
    int32_t mm = 117, px = 0; /* 130 mm to jaw centre minus 26/2 mm */
    if (*SkipSpace(line) && !Number(Word(&line), 105, 600, &mm)) return (Command){.kind = CMD_RANGE};
    if (*SkipSpace(line) && !Number(Word(&line), 20, 960, &px)) return (Command){.kind = CMD_RANGE};
    if (*SkipSpace(line) != '\0') return (Command){.kind = CMD_INVALID};
    return (Command){.kind = Equal(second, "start") ? CMD_VISION_START : CMD_VISION_DOCK,
                     .values = {(int16_t)mm, (int16_t)px}};
  }
  if (Equal(first, "imu") && Equal(second, "cal")) {
    char *mode = Word(&line);
    if (*SkipSpace(line) == '\0') {
      if (Equal(mode, "still")) return (Command){.kind = CMD_IMU_CAL_STILL};
      if (Equal(mode, "forward")) return (Command){.kind = CMD_IMU_CAL_FORWARD};
    }
    return (Command){.kind = CMD_INVALID};
  }
  if (Equal(first, "avoid") && Equal(second, "goto")) {
    int32_t x, y;
    if (!Number(Word(&line), 0, 10000, &x) || !Number(Word(&line), -10000, 10000, &y))
      return (Command){.kind = CMD_RANGE};
    if (*SkipSpace(line) != '\0') return (Command){.kind = CMD_INVALID};
    return (Command){.kind = CMD_AVOID_GOTO, .values = {(int16_t)x, (int16_t)y}};
  }
  if (Equal(first, "avoid") && Equal(second, "start")) {
    char *heading = Word(&line);
    int32_t degrees = 0;
    if (*heading != '\0' && !Number(heading, -90, 90, &degrees))
      return (Command){.kind = CMD_RANGE};
    if (*SkipSpace(line) != '\0') return (Command){.kind = CMD_INVALID};
    return (Command){.kind = CMD_AVOID_START, .values = {(int16_t)degrees}};
  }
  if (Equal(first, "arm") && Equal(second, "move")) return ParseMove(line);
  const char *rest = SkipSpace(line);
  if (Equal(first, "zigbee") && Equal(second, "send") && *rest != '\0') {
    return (Command){.kind = CMD_ZIGBEE_SEND, .text = rest};
  }
  if (*rest == '\0') {
    for (size_t i = 0U; i < sizeof(fixed) / sizeof(fixed[0]); ++i) {
      if (Equal(first, fixed[i].word) && Equal(second, fixed[i].subword))
        return (Command){.kind = fixed[i].kind};
    }
  }
  return (Command){.kind = CMD_INVALID};
}
