#undef NDEBUG
#include <assert.h>
#include <math.h>
#include "mission.h"
#include "mission_wire.h"
#include "mission_mount.h"
#include "avoid.h"
#include "vision_pick.h"
#include "mpu6050.h"
#include "bmm150.h"
#include "lidar_link.h"
#include "arm.h"
#include "arm_pwm.h"
#include "mx1919.h"
#include "serial_link.h"
#include "imu_pose.h"

/* Real mission, docking controller and arm trajectory. Stub only sensors,
   navigation progress, motor outputs and wire transports. */
static RpScan scan;
static uint32_t tick;
static uint16_t seq;
static int16_t motors[2];
static int compass, routes, radius;
static int horizontal_nt=20000;
static AvoidStatus nav;
static bool driving;
static int32_t yaw;
static bool gyro_ok=true;
void ImuPose_CalibrateStill(uint32_t now) { (void)now; }
void ImuPose_CancelCalibration(void) {}
ImuPoseStatus ImuPose_GetStatus(uint32_t now)
{
  (void)now;
  return (ImuPoseStatus){.yaw_valid=gyro_ok,.yaw_cdeg=yaw,.fresh=gyro_ok,.calibration="ready"};
}
static char answer[128];

uint32_t HAL_GetTick(void) { return tick; }
bool BMM150_GetSample(uint32_t t, BMM150_Sample *s, uint32_t *age)
{
  (void)t; *age=0;
  float h=(float)compass*.0001745329252f;
  /* The sensor sees magnetic north on its +Y axis when the car faces north. */
  s->x_nt=(int32_t)lroundf(-horizontal_nt*sinf(h));
  s->y_nt=(int32_t)lroundf(horizontal_nt*cosf(h));
  s->z_nt=42000;
  s->heading_cdeg=compass;
#if MISSION_MOUNT_TAG
  /* Deliberately put both horizontal axes outside the old XY plane. */
  s->heading_cdeg=-1; s->x_nt=7000;
  s->y_nt=compass==0 ? 20000 : 0;
  s->z_nt=compass==9000 ? -20000 : 0;
#endif
  return true;
}
bool MPU6050_GetSample(uint32_t t, MPU6050_RawData *s, uint32_t *age)
{
  (void)t; *age=0; memset(s,0,sizeof *s); s->accel_z=-16384; return true;
}
const RpScan *Lidar_FreshScan(uint32_t t) { (void)t; return &scan; }
void Lidar_Request(bool start) { assert(start); }
void MX1919_StartDuty(int16_t l,int16_t r) { assert(!driving); motors[0]=l; motors[1]=r; }
void MX1919_Stop(void) { motors[0]=motors[1]=0; }
int16_t MX1919_GetTarget(uint8_t i) { return motors[i]; }
int16_t MX1919_GetApplied(uint8_t i) { return motors[i]; }
void ArmPwm_Start(const uint16_t *p) { (void)p; }
void ArmPwm_Set(const uint16_t *p) { (void)p; assert(!driving && !motors[0] && !motors[1]); }
void ArmPwm_Stop(void) {}
bool ImuPose_IsCalibrating(void) { return false; }
static char logs[4096];
bool Serial_CanWrite(SerialLink id) { return id==LINK_ZIGBEE || id==LINK_PC; }
bool Serial_Send(SerialLink id,const char *s) {
  if (id==LINK_PC) { assert(strlen(s)+strlen(logs)<sizeof logs); strcat(logs,s); return true; }
  assert(id==LINK_ZIGBEE && !strncmp(s,"C1 42 ",6)); return true;
}
void Avoid_Stop(void) { driving=false; }
bool Avoid_IsActive(void) { return driving; }
AvoidStatus Avoid_GetStatus(void) { return nav; }
void Avoid_MissionGoto(int16_t x,int16_t y,uint16_t r,uint32_t t)
{
  (void)t; assert(!Arm_IsBusy()); driving=true; routes++; radius=r;
  /* Avoid's stationary MPU bias acquisition resets yaw for each leg. */
  yaw=0;
  nav.goal_x_mm=x; nav.goal_y_mm=y; nav.remaining_mm=3000; nav.state="driving";
}
static void expect(const char *key)
{
  char report[400]; Mission_Status(report,sizeof report,tick);
  if (!strstr(report,key)) fprintf(stderr,"expected %s, got %s",key,report);
  assert(strstr(report,key));
}
static void heart(void)
{
  char buf[32]="W1 42 H"; assert(WireSeal(buf,sizeof buf));
  buf[strlen(buf)-2]=0; Mission_Radio(buf,tick,false);
}
static void beginAt(int heading, int left)
{
  Arm_Disable(); Vision_Stop(); Avoid_Stop(); Mission_Init();
  if (left) {
    char cfg[48];
    snprintf(cfg,sizeof cfg,"0 0 117 %d",left);
    Mission_Config(cfg,answer,sizeof answer); assert(strstr(answer,"OK MISSION_CONFIG"));
  }
  compass=heading; routes=0; tick=10; seq=7; nav.state="idle"; yaw=0;
  Mission_Radio("W1 42 A 735C",tick,false); assert(!Mission_Active());
  char first[64]="W1 42 A";
#if MISSION_MOUNT_TAG
  snprintf(first,sizeof first,"W1 42 A %ld",(long)MISSION_MOUNT_TAG);
#endif
  assert(WireSeal(first,sizeof first)); first[strlen(first)-2]=0;
  Mission_Radio(first,tick,false); expect("state=ready");
  Mission_Radio("W1 42 B 0 0 1000 2850 0 0 F26F",tick,false);
  for (int i=0;i<13;i++) { tick+=100; Mission_Process(tick); }
  expect("state=out"); assert(driving && radius==220 && routes==1);
  Mission_Radio("W1 42 B 0 0 1000 2850 0 0 F26F",tick,false);
  assert(routes==1);
  char msg[]="P1 42 7 2 0 0 120 40 0 41AC";
  Mission_Camera(msg,tick,answer,sizeof answer);
  assert(!strcmp(answer,"S1 42 7 out BF79\r\n"));
}
static void begin(int heading) { beginAt(heading,0); }
static void step(int lock,int age,int proof,int mm)
{
  tick+=100;
  heart();
  memset(scan.sampled,1,sizeof scan.sampled);
  for (int i=-4;i<=4;i++) scan.distance_mm[(i+360)%360]=(uint16_t)mm;
  scan.completed_ms=tick; scan.period_ms=100; scan.frame_id++; scan.valid=9;
  char buf[96];
  snprintf(buf,sizeof buf,"P1 42 %u %d 0 0 %d %d %d",(unsigned)++seq,lock,lock?120:0,age,proof);
  assert(WireSeal(buf,sizeof buf)); buf[strlen(buf)-2]=0;
  Mission_Camera(buf,tick,answer,sizeof answer);
  assert(!strncmp(answer,"S1 ",3));
  Arm_Process(tick); Vision_Process(tick); Mission_Process(tick);
}
static void pickup(void)
{
  begin(0); assert(nav.goal_x_mm==3000 && nav.goal_y_mm==0);
  for(int i=0;i<5;i++) step(2,40,0,1800);
  expect("state=out"); nav.remaining_mm=900;
  for(int i=0;i<4;i++) step(0,40,0,600);
  for(int i=0;i<4;i++) step(2,300,0,600);
  scan.distance_mm[10]=280;
  for(int i=0;i<4;i++) step(2,40,0,600);
  scan.distance_mm[10]=0;
  expect("state=out");
  for(int i=0;i<3;i++) step(2,40,0,600);
  expect("state=dock"); assert(!driving);
  yaw=-9000;
  for(int i=0;i<10;i++) step(2,40,0,117);
  expect("state=baseline"); assert(!Arm_IsBusy());
  for(int i=0;i<4;i++) step(2,40,1,160);
  assert(!Arm_IsBusy());
  for(int i=0;i<3;i++) step(2,40,1,117);
  assert(Arm_IsBusy());
  bool lift=false;
  for(int i=0;i<190 && Arm_IsBusy();i++) {
    step(2,40,2,117);
    if(strstr(answer," lift ")) lift=true;
  }
  assert(lift && !driving && routes==1); expect("state=verify");
}
int main(void)
{
  Mission_Init();
  char bad[64]="W1 42 A 123";
  assert(WireSeal(bad,sizeof bad)); bad[strlen(bad)-2]=0;
  Mission_Radio(bad,0,false); expect("mount_mismatch"); assert(!Mission_Active() && !Arm_IsEnabled());
  beginAt(9000,-150); assert(nav.goal_x_mm==0 && nav.goal_y_mm==2700);
  Mission_Heading(answer,sizeof answer,tick);
#if MISSION_MOUNT_TAG
  assert(strstr(answer,"map_cdeg=9000 "));
#else
  assert(strstr(answer,"map_cdeg=9000 ") && strstr(answer,"model=y_forward x_offset_cdeg=9000"));
  expect("ref=y_forward");
#endif
  Mission_Stop();
  begin(9000); assert(nav.goal_x_mm==150 && nav.goal_y_mm==2850);
  for(int i=0;i<3;i++) step(2,40,0,650);
  expect("reason=box_lidar"); Mission_Stop(); assert(!Mission_Active());
  begin(0); tick+=3100; Mission_Process(tick); expect("wand_lost"); assert(!driving);
  begin(0); nav.state="arrived"; driving=false; Mission_Process(tick);
  expect("state=near");
  for(int i=0;i<152;i++) step(0,40,0,117);
  expect("box_missing"); assert(!Arm_IsBusy());
  pickup();
  for(int i=0;i<58;i++) step(0,40,0,117);
  expect("pickup_unconfirmed"); assert(routes==1);
  pickup();
  compass=9000;
  for(int i=0;i<4;i++) step(2,400,2,117);
  expect("state=verify");
  for(int i=0;i<3;i++) step(2,40,2,117);
  expect("state=home_fix");
  for(int i=0;i<13;i++) step(0,40,0,117);
  assert(routes==2 && nav.goal_x_mm==205 && nav.goal_y_mm==-3000 && radius==180);
  nav.state="arrived"; driving=false; Mission_Process(tick);
  tick+=500; Mission_Process(tick); expect("state=done");
  assert(!Mission_Active() && Arm_IsEnabled());
  char unload[32]="W1 42 U";
  assert(WireSeal(unload,sizeof unload)); unload[strlen(unload)-2]=0;
  Mission_Radio(unload,tick,false); assert(Arm_IsBusy());
  for(int i=0;i<20;i++) { tick+=100; Arm_Process(tick); }
  int16_t pose[SERVO_COUNT]; Arm_GetPose(pose);
  assert(!memcmp(pose,servo_zero_pose,sizeof pose));
  Mission_Radio(unload,tick,false); assert(!Arm_IsBusy());
#if !MISSION_MOUNT_TAG
  Arm_Disable(); Mission_Init();
  char old[64]="W1 42 C 35000";
  assert(WireSeal(old,sizeof old)); old[strlen(old)-2]=0;
  Mission_Radio(old,tick,false);
  assert(!Mission_Active() && !Arm_IsEnabled());
  /* The camera sees a centred box, but the field is absent or unstable.
     Neither case may silently select a camera-derived starting angle. */
  for(int k=0;k<2;k++) {
    Mission_Init(); horizontal_nt=k?20000:1000;
    Mission_Radio("W1 42 A 735B",tick,false);
    Mission_Radio("W1 42 B 0 0 1000 2850 0 0 F26F",tick,false);
    for (int i=0;i<48;i++) {
      compass=i%2?9000:0;
      step(2,40,0,2900);
    }
    expect(k?"reason=mag_unstable":"reason=compass_timeout");
    assert(!driving);
  }
  /* Circular averaging around magnetic north must not produce south. */
  Mission_Init();
  Mission_Radio("W1 42 A 735B",tick,false);
  Mission_Radio("W1 42 B 0 0 1000 2850 0 0 F26F",tick,false);
  for (int i=0;i<13;i++) {
    compass=i%2?35900:100;
    step(0,0,0,2000);
  }
  assert(driving && nav.goal_x_mm==3000 && nav.goal_y_mm==0);
  Mission_Stop();
  /* Four arbitrary starts, with neither a visible box nor a Flash model. */
  for(int k=0;k<4;k++) {
    Mission_Init(); compass=9000*k; logs[0]=0;
    char a[64]="W1 42 A 0 0 1000 1000", b[64]="W1 42 B 0 1000 1000 2850 0 0";
    assert(WireSeal(a,sizeof a) && WireSeal(b,sizeof b));
    a[strlen(a)-2]=b[strlen(b)-2]=0;
    Mission_Radio(a,tick,false);
    for(int i=0;i<7;i++) { step(0,0,0,2000); Mission_DebugPoll(tick); }
    assert(strstr(logs,"name=A ") && strstr(logs,"az_cdeg=9000 dir=E pitch_cdeg=-4500"));
    assert(strstr(logs,"name=CAR_EST ") && !strstr(logs,"name=TARGET"));
    Mission_Radio(b,tick,false);
    for(int i=0;i<19;i++) { step(0,0,0,2000); Mission_DebugPoll(tick); }
    expect("ref=y_forward");
    assert(strstr(logs,"name=TARGET north_mm=2850 west_mm=-1000 up_mm=-1000"));
    assert(strstr(logs,"name=CAR ") && strstr(logs,"DATA ROUTE"));
    assert(driving && nav.goal_x_mm==150+(k==0?2850:k==2?-2850:0));
    assert(nav.goal_y_mm==(k==1?2850:k==3?-2850:0));
    nav.has_goal=true; nav.x_mm=nav.goal_x_mm; nav.y_mm=nav.goal_y_mm;
    logs[0]=0;
    for(int i=0;i<10;i++) { step(0,0,0,2000); Mission_DebugPoll(tick); }
    assert(strstr(logs,"name=CAR_ODOM north_mm=2850 west_mm=-1000 up_mm=-1000"));
    Mission_Stop();
  }
#endif
  return 0;
}
