#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "../App/Src/arm_pwm.c"

GPIO_TypeDef mock_ports[3];
TIM_TypeDef timer4, timer5;

int main(void)
{
  uint16_t pulse[SERVO_COUNT] = {500, 501, 502, 503, 504, 505};
  const uint16_t buffered[SERVO_COUNT] = {1500, 1500, 1500, 1500, 1500, 1500};
  ArmPwm_Start(pulse);
  assert((timer5.CR1 & TIM_CR1_CEN) && timer5.CNT == 19999U);
  assert((timer4.CR1 & TIM_CR1_CEN) && timer4.CNT == 16000U);
  assert((timer4.CCER & TIM_CCER_CC3E) && timer4.CCR3 == pulse[GRIPPER_INDEX]);
  for (unsigned frame = 0U; frame < 10000U; ++frame) {
    timer5.CNT = 5U;
    timer5.SR = TIM_SR_UIF;
    ArmPwm_IRQHandler();
    assert(active == 31U);
    for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i) assert(deadline[i] == 5U + pulse[i]);
    assert(timer4.CCR3 == pulse[GRIPPER_INDEX]);
    ArmPwm_Set(buffered);
    assert(timer4.CCR3 == pulse[GRIPPER_INDEX]);
    unsigned callbacks = 0U;
    while (active != 0U) {
      timer5.CNT = timer5.CCR1 + (frame % 2U == 0U ? 0U : 100U);
      timer5.SR = TIM_SR_CC1IF;
      ArmPwm_IRQHandler();
      for (unsigned i = 0U; i < GPIO_SERVO_COUNT; ++i)
        assert(((active & (1U << i)) != 0U) == (deadline[i] > timer5.CNT));
      assert(++callbacks <= GPIO_SERVO_COUNT);
    }
    assert(timer5.DIER == TIM_DIER_UIE);
    for (unsigned i = 0U; i < SERVO_COUNT; ++i)
      pulse[i] = frame == 0U ? 1500U : (uint16_t)(500 + rand() % 2001);
    if (frame != 0U) ArmPwm_Set(pulse);
  }

  timer5.CNT = 5U;
  timer5.SR = TIM_SR_UIF;
  ArmPwm_IRQHandler();
  assert(active == 31U);
  timer5.CNT = 19500U;
  timer5.SR = TIM_SR_UIF | TIM_SR_CC1IF;
  ArmPwm_IRQHandler();
  assert(active == 0U && timer5.DIER == TIM_DIER_UIE);
  ArmPwm_Stop();
  assert((timer5.CR1 & TIM_CR1_CEN) == 0U && timer5.DIER == 0U);
  assert((timer4.CR1 & TIM_CR1_CEN) == 0U && timer4.CCR3 == 0U);
  assert((timer4.CCER & TIM_CCER_CC3E) == 0U);
  puts("10,000 simulated servo PWM frames passed");
  return 0;
}
