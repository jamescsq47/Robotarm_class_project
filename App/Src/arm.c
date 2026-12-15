#include "arm.h"
#include "arm_pwm.h"
#include <string.h>

typedef enum { IDLE, MOVING, SETTLING, HOLDING } Phase;

static Phase phase;
static bool enabled;
static bool picking;
static uint8_t pick_index;
static uint16_t current[SERVO_COUNT];
static uint16_t initial[SERVO_COUNT];
static uint16_t target[SERVO_COUNT];
static uint32_t started_ms, move_ms, phase_ms, last_step;

static void BeginMove(const int16_t pose[SERVO_COUNT], uint32_t duration_ms, uint32_t now)
{
  (void)Servo_PoseToPulse(pose, target);
  memcpy(initial, current, sizeof(initial));
  started_ms = now;
  move_ms = duration_ms;
  last_step = 0U;
  phase = MOVING;
}

void Arm_Enable(void)
{
  if (enabled) return;
  (void)Servo_PoseToPulse(servo_zero_pose, current);
  ArmPwm_Start(current);
  enabled = true;
}

void Arm_Stop(void)
{
  phase = IDLE;
  picking = false;
}

void Arm_Disable(void)
{
  Arm_Stop();
  ArmPwm_Stop();
  enabled = false;
}

ArmResult Arm_Move(const int16_t pose[SERVO_COUNT], uint32_t duration_ms, uint32_t now)
{
  uint16_t verified[SERVO_COUNT];
  if (!enabled) return ARM_DISABLED;
  if (phase != IDLE) return ARM_BUSY;
  if (!Servo_PoseToPulse(pose, verified) || duration_ms < SERVO_RAMP_STEP_MS ||
      duration_ms > SERVO_MAX_MOVE_MS || duration_ms % SERVO_RAMP_STEP_MS != 0U)
    return ARM_RANGE;
  BeginMove(pose, duration_ms, now);
  return ARM_OK;
}

ArmResult Arm_Pick(uint32_t now)
{
  uint16_t zero[SERVO_COUNT];
  if (!enabled) return ARM_DISABLED;
  if (phase != IDLE) return ARM_BUSY;
  (void)Servo_PoseToPulse(servo_zero_pose, zero);
  if (memcmp(current, zero, sizeof(zero)) != 0) return ARM_NEEDS_ZERO;
  picking = true;
  pick_index = 0U;
  BeginMove(pick_above_stages[0].pose, pick_above_stages[0].move_ms, now);
  return ARM_OK;
}

void Arm_Process(uint32_t now)
{
  switch (phase) {
    case IDLE:
      return;
    case MOVING: {
      uint32_t steps = move_ms / SERVO_RAMP_STEP_MS;
      uint32_t step = (now - started_ms) / SERVO_RAMP_STEP_MS;
      if (step > steps) step = steps;
      if (step == last_step) return;
      last_step = step;
      float progress = Servo_MoveProgress(step, steps);
      for (unsigned i = 0U; i < SERVO_COUNT; ++i) {
        int32_t delta = (int32_t)target[i] - initial[i];
        current[i] = (uint16_t)(initial[i] + delta * progress + 0.5f);
      }
      ArmPwm_Set(current);
      if (step == steps) {
        phase_ms = now;
        phase = SETTLING;
      }
      return;
    }
    case SETTLING:
      if (now - phase_ms < 2U * SERVO_RAMP_STEP_MS) return;
      if (!picking) {
        phase = IDLE;
        return;
      }
      phase_ms = now;
      phase = HOLDING;
      break;
    case HOLDING:
      break;
  }

  if (now - phase_ms < pick_above_stages[pick_index].hold_ms) return;
  if (++pick_index == PICK_ABOVE_STAGE_COUNT) {
    Arm_Stop();
    return;
  }
  const ArmStage *stage = &pick_above_stages[pick_index];
  BeginMove(stage->pose, stage->move_ms, now);
}

bool Arm_IsEnabled(void) { return enabled; }
bool Arm_IsBusy(void) { return phase != IDLE; }
bool Arm_Lifting(void) { return picking && pick_index >= 3U; }

void Arm_GetPose(int16_t pose[SERVO_COUNT])
{
  for (unsigned i = 0U; i < SERVO_COUNT; ++i) {
    pose[i] = enabled ? (int16_t)(((uint32_t)(current[i] - 500U) * 180U + 1000U) / 2000U) : 0;
  }
}
