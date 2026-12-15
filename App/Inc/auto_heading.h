#pragma once
#include "mount_heading.h"
#include <stdint.h>
#include <stddef.h>

void AutoHeading_Init(void);
void AutoHeading_Begin(void);
void AutoHeading_Add(float clockwise_rad, const float field[3], bool stopped);
bool AutoHeading_Read(const float field[3],float *heading);
bool AutoHeading_Finish(void);
bool AutoHeading_SaveMount(float initial_rad, const float final_field[3]);
bool AutoHeading_HasMount(void);
bool AutoHeading_SensorOffset(float *angle);
unsigned AutoHeading_Count(void);
const char *AutoHeading_State(void);
/* Transform an optical ray into an initial heading using A->B, including
 * the offset of the camera from the A spot, all distances in mm. */
bool AutoHeading_FromBox(float dx,float dy,float offset_x,float offset_y,
                         float bearing_rad,unsigned echo_mm,float *heading);
