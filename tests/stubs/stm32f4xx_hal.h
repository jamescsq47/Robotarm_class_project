#pragma once

#include <stdint.h>

typedef enum {HAL_OK, HAL_ERROR, HAL_BUSY} HAL_StatusTypeDef;
enum {RESET, RCC_FLAG_IWDGRST, GPIO_MODE_OUTPUT_PP, GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW};
enum {HAL_UART_ERROR_NONE, I2C_FLAG_BUSY, I2C_MEMADD_SIZE_8BIT};
typedef struct { volatile uint32_t EGR, ARR, CCR[4], DIER, CR1, SR, CNT, CCR1, CCR3, CCER; } TIM_TypeDef;
typedef struct { TIM_TypeDef *Instance; } TIM_HandleTypeDef;
typedef struct { uint16_t remaining; } DMA_HandleTypeDef;
typedef struct {
  uint32_t ErrorCode;
  uint8_t *rx;
  DMA_HandleTypeDef *hdmarx;
} UART_HandleTypeDef;
typedef struct { uint8_t busy; } I2C_HandleTypeDef;
typedef struct { uint8_t running; } IWDG_HandleTypeDef;
typedef struct { volatile uint32_t BSRR; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
enum {TIM_CHANNEL_1 = 0, TIM_CHANNEL_2 = 4, TIM_CHANNEL_3 = 8, TIM_CHANNEL_4 = 12, TIM_EGR_UG = 1};
enum {TIM_SR_UIF = 1, TIM_SR_CC1IF = 2, TIM_DIER_UIE = 1, TIM_DIER_CC1IE = 2, TIM_CR1_CEN = 1};
enum {TIM_CCER_CC3E = 1U << 8U};
extern TIM_TypeDef timer4, timer5;
#define TIM4 (&timer4)
#define TIM5 (&timer5)

#define __HAL_TIM_SET_COMPARE(timer, channel, compare) ((timer)->Instance->CCR[(channel) / 4U] = (compare))
#define __HAL_TIM_GET_AUTORELOAD(timer) ((timer)->Instance->ARR)
#define __HAL_DMA_GET_COUNTER(dma) ((dma)->remaining)
#define __HAL_UART_CLEAR_OREFLAG(uart) ((void)(uart))
#define __HAL_I2C_GET_FLAG(bus, flag) ((bus)->busy)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GET_FLAG(flag) (RESET)
#define __HAL_RCC_CLEAR_RESET_FLAGS() ((void)0)

static inline void __disable_irq(void) {}
static inline void __DMB(void) {}
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }

uint32_t HAL_GetTick(void);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *config);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *watchdog);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *uart, uint8_t *bytes, uint16_t length);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *bytes, uint16_t length, uint32_t ms);
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t size,
                                    uint8_t *data, uint16_t length, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus, uint16_t addr, uint16_t reg, uint16_t size,
                                     uint8_t *data, uint16_t length, uint32_t timeout);
