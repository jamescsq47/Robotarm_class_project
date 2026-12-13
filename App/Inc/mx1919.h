#ifndef MX1919_H
#define MX1919_H

#include <stdint.h>

/* A=left side, B=right side. Percentages are PWM, not measured RPM.
   Each module's two motor channels share the two side input signals. */
#define MX1919_MAX_DUTY_PERCENT 100
#define MX1919_SERVICE_PERIOD_MS 10U
#define MX1919_REVERSAL_DELAY_MS 500U
#define MX1919_PWM_FREQUENCY_HZ 1000U

uint8_t MX1919_Init(void);
void MX1919_SetDuty(int16_t left, int16_t right);
/* Request direct startup on the next permitted service tick. */
void MX1919_StartDuty(int16_t left, int16_t right);
void MX1919_Stop(void);
void MX1919_Process(uint32_t now);
int16_t MX1919_GetTarget(uint8_t side);
int16_t MX1919_GetApplied(uint8_t side);

#endif
