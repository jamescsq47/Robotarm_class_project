#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "../App/Src/arm_pwm.c"

GPIO_TypeDef mock_ports[3];
TIM_TypeDef timer5;

int main(void)
{
  uint16_t pulse[SERVO_COUNT] = {500, 501, 502, 503, 504, 505};
  const uint16_t buffered[SERVO_COUNT] = {1500, 1500, 1500, 1500, 1500, 1500};
  assert(ports[5] == GPIOC && pins[5] == (1U << 1U));
  ArmPwm_Start(pulse);
  assert((timer5.CR1 & TIM_CR1_CEN) && timer5.CNT == 19999U);
  for (unsigned frame = 0U; frame < 10000U; ++frame) {
    timer5.CNT = 5U;
    timer5.SR = TIM_SR_UIF;
    ArmPwm_IRQHandler();
    assert(active == 63U);
    assert(GPIOC->BSRR == (1U << 1U));
    for (unsigned i = 0U; i < SERVO_COUNT; ++i) assert(deadline[i] == 5U + pulse[i]);
    ArmPwm_Set(buffered);
    unsigned callbacks = 0U;
    while (active != 0U) {
      timer5.CNT = timer5.CCR1 + (frame % 2U == 0U ? 0U : 100U);
      timer5.SR = TIM_SR_CC1IF;
      ArmPwm_IRQHandler();
      for (unsigned i = 0U; i < SERVO_COUNT; ++i)
        assert(((active & (1U << i)) != 0U) == (deadline[i] > timer5.CNT));
      assert(++callbacks <= SERVO_COUNT);
    }
    assert(timer5.DIER == TIM_DIER_UIE);
    for (unsigned i = 0U; i < SERVO_COUNT; ++i)
      pulse[i] = frame == 0U ? 1500U : (uint16_t)(500 + rand() % 2001);
    if (frame != 0U) ArmPwm_Set(pulse);
  }

  timer5.CNT = 5U;
  timer5.SR = TIM_SR_UIF;
  ArmPwm_IRQHandler();
  assert(active == 63U);
  timer5.CNT = 19500U;
  timer5.SR = TIM_SR_UIF | TIM_SR_CC1IF;
  ArmPwm_IRQHandler();
  assert(active == 0U && timer5.DIER == TIM_DIER_UIE);
  ArmPwm_Stop();
  assert((timer5.CR1 & TIM_CR1_CEN) == 0U && timer5.DIER == 0U);
  assert(GPIOC->BSRR == (1U << 17U)); /* PC1 cleared on disable. */
  puts("10,000 simulated servo PWM frames passed");
  return 0;
}
