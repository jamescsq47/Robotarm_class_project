#include "mx1919.h"
#include "main.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t forward_channel;
  uint32_t reverse_channel;
  int16_t target;
  int16_t applied;
  int8_t last_direction;
  uint32_t off_since;
} SideState;

/* Same wheel-control pins as robotside-master:
   left  = PB0 TIM3_CH3, PB1 TIM3_CH4
   right = PA15 TIM2_CH1, PA1 TIM2_CH2.
   Never join bridge OUTPUTS; only duplicate these signals to both INPUT pairs. */
static SideState sides[2] = {
  {&htim3, TIM_CHANNEL_3, TIM_CHANNEL_4, 0, 0, 0, 0},
  {&htim2, TIM_CHANNEL_1, TIM_CHANNEL_2, 0, 0, 0, 0}
};
static uint8_t initialized, turn_ramp;
static uint32_t last_service;

static int16_t ClampDuty(int16_t duty)
{
  if (duty > MX1919_MAX_DUTY_PERCENT) return MX1919_MAX_DUTY_PERCENT;
  if (duty < -MX1919_MAX_DUTY_PERCENT) return -MX1919_MAX_DUTY_PERCENT;
  return duty;
}

static void Coast(SideState *side, uint32_t now)
{
  __HAL_TIM_SET_COMPARE(side->timer, side->forward_channel, 0U);
  __HAL_TIM_SET_COMPARE(side->timer, side->reverse_channel, 0U);
  if (side->applied != 0)
  {
    /* Commit zero to both channels before any reversal. Each timer is used
       by only one side, so this update does not disturb the other side. */
    side->timer->Instance->EGR = TIM_EGR_UG;
    side->off_since = now;
  }
  side->applied = 0;
}

uint8_t MX1919_Init(void)
{
  initialized = 1U;
  last_service = HAL_GetTick();
  MX1919_Stop();
  for (uint8_t i = 0U; i < 2U; ++i)
  {
    if (HAL_TIM_PWM_Start(sides[i].timer, sides[i].forward_channel) != HAL_OK ||
        HAL_TIM_PWM_Start(sides[i].timer, sides[i].reverse_channel) != HAL_OK)
    {
      MX1919_Stop();
      return 0U;
    }
  }
  return 1U;
}

void MX1919_SetDuty(int16_t left, int16_t right)
{
  turn_ramp = 0U;
  sides[0].target = ClampDuty(left);
  sides[1].target = ClampDuty(right);
}

void MX1919_SetTurnDuty(int16_t left, int16_t right)
{
  MX1919_SetDuty(left, right);
  turn_ramp = 1U;
}

void MX1919_Stop(void)
{
  turn_ramp = 0U;
  if (!initialized) return;
  uint32_t now = HAL_GetTick();
  for (uint8_t i = 0U; i < 2U; ++i)
  {
    sides[i].target = 0;
    Coast(&sides[i], now);
  }
}

void MX1919_Process(uint32_t now)
{
  if (!initialized ||
      (uint32_t)(now - last_service) < MX1919_SERVICE_PERIOD_MS) return;
  last_service = now;
  for (uint8_t i = 0U; i < 2U; ++i)
  {
    SideState *side = &sides[i];
    if (side->target == 0)
    {
      Coast(side, now);
      continue;
    }
    int8_t direction = side->target > 0 ? 1 : -1;
    if (side->applied != 0 && direction != side->last_direction)
    {
      Coast(side, now);
      continue;
    }
    if (side->applied == 0 && side->last_direction != 0 &&
        direction != side->last_direction &&
        (uint32_t)(now - side->off_since) < MX1919_REVERSAL_DELAY_MS)
      continue;

    /* A reduced-speed arc must take effect on the next service tick. */
    if (turn_ramp && side->target > 0) {
      int16_t delta = side->target - side->applied;
      if (delta > 2) delta = 2;
      if (delta < -2 && sides[1U - i].target != 0) delta = -2;
      side->applied += delta;
    }
    else if (side->applied < side->target) ++side->applied;
    else if (side->applied > side->target) --side->applied;
    side->last_direction = direction;
    uint32_t magnitude = (uint32_t)(side->applied < 0 ?
                                   -side->applied : side->applied);
    uint32_t compare = ((__HAL_TIM_GET_AUTORELOAD(side->timer) + 1U) *
                        magnitude) / 100U;
    /* Forward = PWM/0, reverse = 0/PWM, coast = 0/0.
       Both-high brake is intentionally not used in this module test. */
    if (direction > 0)
    {
      __HAL_TIM_SET_COMPARE(side->timer, side->reverse_channel, 0U);
      __HAL_TIM_SET_COMPARE(side->timer, side->forward_channel, compare);
    }
    else
    {
      __HAL_TIM_SET_COMPARE(side->timer, side->forward_channel, 0U);
      __HAL_TIM_SET_COMPARE(side->timer, side->reverse_channel, compare);
    }
  }
}

int16_t MX1919_GetTarget(uint8_t side)
{
  return side < 2U ? sides[side].target : 0;
}

int16_t MX1919_GetApplied(uint8_t side)
{
  return side < 2U ? sides[side].applied : 0;
}
