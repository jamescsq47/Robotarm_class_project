#pragma once
#include <math.h>
#include <stdbool.h>

typedef struct { float centre[3], cosine[3], sine[3]; } CarMount;

/* The fitted basis uses all three axes of a fixed BMM on a level chassis. */
static inline bool MountHeading(const CarMount *fit, const float field[3], float *angle)
{
  float c = 0, s = 0;
  for (int i=0; i<3; i++) {
    float v = field[i] - fit->centre[i];
    c += fit->cosine[i] * v;
    s += fit->sine[i] * v;
  }
  float r2 = c*c+s*s;
  if (!(r2 >= 0.49f && r2 <= 1.69f)) return false;
  *angle = atan2f(s,c);
  return true;
}
