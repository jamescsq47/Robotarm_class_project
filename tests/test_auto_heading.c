#undef NDEBUG
#include "auto_heading.h"
#include <assert.h>
#include <string.h>
#define DEG .01745329252f
static void field(float h,float v[3])
{
  /* rotated, tilted and biased sensor, raw Z carries most sine information */
  v[0]=23+12*cosf(h)+12.8f*sinf(h);
  v[1]=-9+16*cosf(h)-9.6f*sinf(h);
  v[2]=37+12*sinf(h);
}
int main(void)
{
  float v[3],a;
  AutoHeading_Init();
  assert(!strcmp(AutoHeading_State(),"unlearned"));
  for (int i=0;i<100;i++) {
    field(0,v);
    AutoHeading_Add(0,v,true);
  }
  assert(AutoHeading_Count()==1 && !AutoHeading_Finish());
  /* Wheel commands without corresponding vehicle yaw cannot train the fit. */
  for (int i=0;i<24;i++) AutoHeading_Add(i*15*DEG,v,true);
  assert(!AutoHeading_Finish());
  AutoHeading_Begin();
  for (int i=0;i<=180;i+=10) {
    field(i*DEG,v);
    v[0]+=.2f*sinf((float)i);
    AutoHeading_Add(i*DEG,v,i==0 || i==180);
  }
  assert(AutoHeading_Finish()); assert(!strcmp(AutoHeading_State(),"saved"));
  AutoHeading_Init();
  for (int i=-180;i<180;i++) {
    field(i*DEG,v);
    assert(AutoHeading_Read(v,&a));
    assert(cosf(a-i*DEG) > .9998f);
  }
  v[0]+=80; assert(!AutoHeading_Read(v,&a));
  /* A bad session must not replace a good model. */
  for (int i=0;i<360;i+=15) {
    field(i*DEG,v); if (i==60) v[0]+=30;
    AutoHeading_Add(i*DEG,v,true);
  }
  assert(!AutoHeading_Finish());
  AutoHeading_Init(); field(-1,v);
  assert(AutoHeading_Read(v,&a) && fabsf(a+1)<.02f);
  for (int side=-1;side<=1;side+=2) {
    float bearing=side*18*DEG;
    assert(AutoHeading_FromBox(3000,0,0,0,bearing,2987,&a));
    assert(fabsf(a+bearing)<.0001f);
    assert(AutoHeading_FromBox(0,3000,0,0,bearing,2987,&a));
    assert(fabsf(a+bearing+90*DEG)<.0001f);
  }
  assert(!AutoHeading_FromBox(3000,0,75,0,0,250,&a));
  assert(!AutoHeading_FromBox(0,0,75,0,0,0,&a));
  AutoHeading_Begin();
  for (int i=0;i<=360;i+=15) {
    v[0]=4+21*cosf((i+37)*DEG);
    v[1]=-3+21*sinf((i+37)*DEG);
    v[2]=42;
    AutoHeading_Add(i*DEG,v,i==0);
  }
  assert(!AutoHeading_SaveMount(30*DEG,v));
  assert(AutoHeading_SaveMount(0,v));
  AutoHeading_Init();
  assert(AutoHeading_HasMount() && AutoHeading_SensorOffset(&a));
  assert(fabsf(a-37*DEG)<.0001f);
  for (int i=0;i<360;i++) {
    v[0]=4+21*cosf((i+37)*DEG);
    v[1]=-3+21*sinf((i+37)*DEG);
    assert(AutoHeading_Read(v,&a) && cosf(a-i*DEG)>.99999f);
  }
  return 0;
}
