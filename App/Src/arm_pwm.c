#include "arm_pwm.h"
#include "main.h"

enum { GPIO_SERVO_COUNT = SERVO_COUNT - 1U, GRIPPER_INDEX = SERVO_COUNT - 1U };

static GPIO_TypeDef *const ports[GPIO_SERVO_COUNT] = {
  ARM_P1_SIG_GPIO_Port, ARM_P2_SIG_GPIO_Port, ARM_P3_SIG_GPIO_Port,
  ARM_P4_SIG_GPIO_Port, ARM_P5_SIG_GPIO_Port
};
static const uint16_t pins[GPIO_SERVO_COUNT] = {
  ARM_P1_SIG_Pin, ARM_P2_SIG_Pin, ARM_P3_SIG_Pin,
  ARM_P4_SIG_Pin, ARM_P5_SIG_Pin
};
static volatile uint16_t pending[SERVO_COUNT];
static uint32_t deadline[GPIO_SERVO_COUNT];
static uint32_t active;

static void SetPinsLow(void)
{
  active = 0U;
  for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i) ports[i]->BSRR = (uint32_t)pins[i] << 16U;
}

void ArmPwm_Set(const uint16_t pulse[SERVO_COUNT])
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  for (unsigned i = 0U; i < SERVO_COUNT; ++i) pending[i] = pulse[i];
  __set_PRIMASK(mask);
}

void ArmPwm_Start(const uint16_t pulse[SERVO_COUNT])
{
  ArmPwm_Set(pulse);
  /* Start the hardware gripper frame 4 ms after the TIM5 frame so TIM5 can
     stage all six targets before the gripper's compare preload is applied. */
  TIM4->CCR3 = pulse[GRIPPER_INDEX];
  TIM4->EGR = TIM_EGR_UG;
  TIM4->SR = 0U;
  TIM4->CNT = SERVO_FRAME_US - 4000U;
  TIM4->CCER |= TIM_CCER_CC3E;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0U;
  TIM5->CNT = SERVO_FRAME_US - 1U;
  TIM5->DIER = TIM_DIER_UIE;
  TIM5->CR1 |= TIM_CR1_CEN;
  TIM4->CR1 |= TIM_CR1_CEN;
}

void ArmPwm_Stop(void)
{
  uint32_t mask = __get_PRIMASK();
  __disable_irq();
  TIM5->DIER = 0U;
  TIM5->CR1 &= ~TIM_CR1_CEN;
  TIM5->SR = 0U;
  SetPinsLow();
  TIM4->CCR3 = 0U;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->CCER &= ~TIM_CCER_CC3E;
  TIM4->CR1 &= ~TIM_CR1_CEN;
  __set_PRIMASK(mask);
}

void ArmPwm_IRQHandler(void)
{
  if ((TIM5->SR & TIM_SR_UIF) != 0U) {
    TIM5->SR = ~(TIM_SR_UIF | TIM_SR_CC1IF);
    if (active != 0U) SetPinsLow();
    if (TIM5->CNT >= SERVO_FRAME_US - 2510U) {
      /* A delayed IRQ cannot schedule a falling edge beyond the frame. */
      TIM5->DIER = TIM_DIER_UIE;
      return;
    }
    TIM4->CCR3 = pending[GRIPPER_INDEX];
    for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i) ports[i]->BSRR = pins[i];
    uint32_t anchor = TIM5->CNT;
    uint32_t first = SERVO_FRAME_US;
    for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i) {
      deadline[i] = anchor + pending[i];
      if (deadline[i] < first) first = deadline[i];
    }
    active = (1U << GPIO_SERVO_COUNT) - 1U;
    TIM5->CCR1 = first;
    TIM5->DIER = TIM_DIER_UIE | TIM_DIER_CC1IE;
    return;
  }

  if ((TIM5->SR & TIM_SR_CC1IF) == 0U || (TIM5->DIER & TIM_DIER_CC1IE) == 0U) return;
  TIM5->SR = ~TIM_SR_CC1IF;
  /* When two edges are close, service any compare already passed. */
  for (;;) {
    uint32_t now = TIM5->CNT;
    uint32_t next = SERVO_FRAME_US;
    for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i) {
      if ((active & (1U << i)) == 0U) continue;
      if (deadline[i] <= now) {
        ports[i]->BSRR = (uint32_t)pins[i] << 16U;
        active &= ~(1U << i);
      } else if (deadline[i] < next) {
        next = deadline[i];
      }
    }
    if (active == 0U) {
      TIM5->DIER = TIM_DIER_UIE;
      return;
    }
    TIM5->CCR1 = next;
    if (TIM5->CNT < next) return;
  }
}
