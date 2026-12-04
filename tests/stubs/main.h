#pragma once

#include "stm32f4xx_hal.h"

extern GPIO_TypeDef mock_ports[3];
#define GPIOA (&mock_ports[0])
#define GPIOB (&mock_ports[1])
#define GPIOC (&mock_ports[2])
#define ARM_P1_SIG_Pin (1U << 0U)
#define ARM_P2_SIG_Pin (1U << 3U)
#define ARM_P3_SIG_Pin (1U << 3U)
#define ARM_P4_SIG_Pin (1U << 5U)
#define ARM_P5_SIG_Pin (1U << 4U)
#define ARM_P6_SIG_Pin (1U << 1U)
#define ARM_P1_SIG_GPIO_Port GPIOC
#define ARM_P2_SIG_GPIO_Port GPIOC
#define ARM_P3_SIG_GPIO_Port GPIOA
#define ARM_P4_SIG_GPIO_Port GPIOA
#define ARM_P5_SIG_GPIO_Port GPIOC
#define ARM_P6_SIG_GPIO_Port GPIOC
#define MX1919_LEFT_IN1_IN3_Pin (1U << 0U)
#define MX1919_LEFT_IN2_IN4_Pin (1U << 1U)
#define MX1919_RIGHT_IN1_IN3_Pin (1U << 15U)
#define MX1919_RIGHT_IN2_IN4_Pin (1U << 1U)
void Error_Handler(void);
