#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "main.h"
GPIO_TypeDef mock_a,mock_b,mock_c;
TIM_TypeDef mock_tim,mock_gripper_tim;
void Error_Handler(void){abort();}
#include "../Core/Src/tim.c"
int main(void)
{
  uint16_t width[6],later[6]={1000,1000,1000,1000,1000,1000};
  MX_TIM2_Init();
  assert(htim2.Init.Period==19999 && htim2.Init.Prescaler==15);
  assert(ports[0]==GPIOA && pins[0]==2);
  assert(ports[1]==GPIOC && pins[1]==8);
  assert(ports[2]==GPIOA && pins[2]==8);
  assert(ports[3]==GPIOA && pins[3]==32);
  assert(ports[4]==GPIOC && pins[4]==16);
  for(unsigned i=0;i<6;i++) width[i]=500;
  Servo_PWM_SetPulses(width);
  Servo_PWM_Start();
  assert(TIM3->PSC==15 && TIM3->ARR==19999);
  assert(TIM3->CCR3==500 && TIM3->CNT>TIM3->CCR3);
  assert(TIM3->CCMR2==(TIM_CCMR2_OC3M_2|TIM_CCMR2_OC3M_1|TIM_CCMR2_OC3PE));
  assert(TIM3->CCER==TIM_CCER_CC3E && TIM3->CR1==TIM_CR1_CEN);
  uint32_t initial_gpio_b=GPIOB->BSRR;
  for(unsigned frame=0;frame<10000;frame++){
    for(unsigned i=0;i<6;i++) width[i]=(uint16_t)(500+rand()%2001);
    if(frame==0) for(unsigned i=0;i<6;i++) width[i]=1500;
    if(frame==1) for(unsigned i=0;i<6;i++) width[i]=(uint16_t)(500+i);
    Servo_PWM_SetPulses(width);
    mock_tim.CNT=5; mock_tim.SR=TIM_SR_UIF; TIM2_IRQHandler();
    assert(active==31);
    for(unsigned i=0;i<5;i++) assert(deadline[i]==5U+width[i]);
    Servo_PWM_SetPulses(later); /* next frame only */
    unsigned calls=0;
    while(active){
      uint32_t target=mock_tim.CCR1;
      mock_tim.CNT=target+(frame%2 ? 100U : 0U); /* delayed ISR */
      mock_tim.SR=TIM_SR_CC1IF; TIM2_IRQHandler();
      for(unsigned i=0;i<5;i++)
        assert(!!(active&(1U<<i))==(deadline[i]>mock_tim.CNT));
      assert(++calls<=5);
    }
    assert(mock_tim.DIER==TIM_DIER_UIE);
    assert(TIM3->CCR3==width[5] && GPIOB->BSRR==initial_gpio_b);
  }
  puts("PASS: 10000 PWM frames, pin map, equal/close edges, late IRQ, frame buffering");
}
