#include "servo_motion.h"
#include <stddef.h>
/* Absolute 0..180 servo mapping: 500..2500 us. No zero offsets applied. */
const int16_t servo_zero_pose[SERVO_COUNT]={0,0,0,0,0,0};
const ArmStage pick_above_stages[PICK_ABOVE_STAGE_COUNT]={
  {{0,0,30,15,0,0},2000U,0U},
  {{0,135,30,15,0,0},5000U,500U},
  {{0,135,30,15,0,90},2000U,500U},
  {{0,60,0,0,0,90},3000U,0U},
  {{0,60,0,0,0,0},1000U,0U},
  {{0,0,0,0,0,0},3000U,0U}
};
int Servo_PoseToPulse(const int16_t pose[SERVO_COUNT], uint16_t pulse[SERVO_COUNT])
{
  if (pose==NULL || pulse==NULL) return 0;
  for (unsigned i=0;i<SERVO_COUNT;++i)
    if (pose[i]<0 || pose[i]>180) return 0;
  for (unsigned i=0;i<SERVO_COUNT;++i)
    pulse[i]=(uint16_t)(500U+((uint32_t)pose[i]*2000U+90U)/180U);
  return 1;
}

/* Ramp the speed over the first and last fifth of each move.
 * The constant-speed section peaks at 1.25 times the mean speed. */
float Servo_MoveProgress(uint32_t step, uint32_t steps)
{
  float t = (float)step / (float)steps;
  if (t < 0.2f) return 3.125f * t * t;
  if (t > 0.8f) {
    float remaining = 1.0f - t;
    return 1.0f - 3.125f * remaining * remaining;
  }
  return 1.25f * t - 0.125f;
}
