#include "mission.h"
#include "mission_wire.h"
#include "mission_mount.h"
#if MISSION_MOUNT_TAG
#include "mount_heading.h"
#define HEADING_MODEL "fixed"
#else
#define HEADING_MODEL "y_forward"
#endif
#include "arm.h"
#include "avoid.h"
#include "bmm150.h"
#include "imu_pose.h"
#include "lidar_link.h"
#include "mx1919.h"
#include "serial_link.h"
#include "vision_pick.h"
#include <math.h>
#include <stdarg.h>

#define RAD_CDEG 0.0001745329252f
#define NEAR_RADIUS 1100
#define END_RADIUS 220
#define HOME_RADIUS 180
#define MAX_TRIP 10000
#define LIDAR_FORWARD 75
#define FRAME_AGE 250U
#define LINK_TIMEOUT 3000U
#define CAMERA_TIMEOUT 1200U
typedef enum { IDLE, READY, HEADING, OUT, NEARBY, DOCK, BASELINE, PICK, VERIFY, HOME_FIX, BACK, DONE, FAULT } Phase;
static const char *const phases[] = {
  "idle","ready","heading","out","near","dock","baseline","pick","verify","home_fix","back","done","fault"
};
static struct {
  int32_t p[6];
  bool has_a,has_b,located,preview;
  float preview_h;
  int32_t id;
  Phase phase;
  const char *reason;
  uint32_t entered, radio_rx, radio_tx, last_field, last_pi;
  float map_x, map_y, sin_sum, cos_sum;
  int32_t start_heading, end_heading;
  int16_t x, y;
  unsigned headings, votes;
  unsigned lock, proof, echo;
  bool dirty, lift_seen, unloaded;
} job;
static struct {
  uint32_t rx;
  int32_t id;
  uint16_t seq;
  bool valid;
} pi;
/* A is a known ground mark relative to the chassis centre (forward, left).
   B is below the grasp centre. Positive heading trim is clockwise. */
static int32_t trim, spot_a, spot_left, stop_mm;

static int32_t Normal(int32_t cd) { return (cd%36000+36000)%36000; }

/* Never wait for an observer. Commands and emergency replies take precedence. */
static struct {
  unsigned head, used;
  uint32_t last;
  char lines[12][224];
} logq;
static void Report(const char *fmt,...)
{
  if (logq.used>=12) return;
  unsigned next=(logq.head+logq.used)%12;
  va_list args;
  va_start(args,fmt);
  int n=vsnprintf(logq.lines[next],sizeof logq.lines[next],fmt,args);
  va_end(args);
  if (n>0 && n<(int)sizeof logq.lines[next]) logq.used++;
}

static void Point(const char *name,float n,float w,float u)
{
  static const char *const dir[]={"N","NE","E","SE","S","SW","W","NW"};
  float d=hypotf(n,w);
  int32_t az=d<.5f ? -1 : Normal((int32_t)lroundf(atan2f(-w,n)/RAD_CDEG));
  Report("DATA POINT id=%ld name=%s north_mm=%ld west_mm=%ld up_mm=%ld horizontal_mm=%ld "
         "slant_mm=%ld az_cdeg=%ld dir=%s pitch_cdeg=%ld\r\n",
         (long)job.id,name,lroundf(n),lroundf(w),lroundf(u),lroundf(d),lroundf(hypotf(d,u)),
         (long)az,az<0?"NA":dir[((az+2250)/4500)%8],lroundf(atan2f(u,d)/RAD_CDEG));
}

static void CarPoint(float h,const char *name)
{
  float c=cosf(h),s=sinf(h);
  Point(name,-job.p[0]-spot_a*c-spot_left*s,-job.p[1]-spot_left*c+spot_a*s,-(float)job.p[2]);
}

void Mission_Points(void)
{
  if (!job.has_a) { Report("ERR NO_POINTS\r\n"); return; }
  Point("A",-(float)job.p[0],-(float)job.p[1],-(float)job.p[2]);
  if (job.has_b) Point("TARGET",(float)(job.p[3]-job.p[0]),(float)(job.p[4]-job.p[1]),(float)(job.p[5]-job.p[2]));
  if (job.located) CarPoint(job.start_heading*RAD_CDEG,"CAR");
  else if (job.preview) CarPoint(job.preview_h,"CAR_EST");
  else Report("DATA CAR id=%ld heading=pending\r\n",(long)job.id);
}

void Mission_DebugPoll(uint32_t now)
{
  if (!Serial_CanWrite(LINK_PC)) return;
  if (logq.used) {
    if (Serial_Send(LINK_PC,logq.lines[logq.head])) {
      logq.head=(logq.head+1)%12;
      --logq.used;
    }
    return;
  }
  if (!Mission_Active() || now-logq.last<500U) return;
  logq.last=now;
  if (job.phase==DOCK) {
    char out[SERIAL_TX_SIZE];
    Vision_Status(out,sizeof out,now);
    (void)Serial_Send(LINK_PC,out);
  } else {
    AvoidStatus a=Avoid_GetStatus();
    bool moving=job.phase==OUT || job.phase==BACK;
    const char *stage=job.phase==PICK && Arm_Lifting()?"lift":phases[job.phase];
    Report("DATA STEP id=%ld state=%s nav=%s remaining_mm=%ld pwm=%d,%d pi_age_ms=%ld lock=%u proof=%u\r\n",
           (long)job.id,stage,moving?a.state:"-",moving?(long)a.remaining_mm:-1L,
           (int)MX1919_GetApplied(0),(int)MX1919_GetApplied(1),
           pi.valid && pi.id==job.id?(long)(now-pi.rx):-1L,job.lock,job.proof);
    if (moving && a.has_goal) {
      /* Return odometry starts at the docking pose. Express each leg relative
       * to the same ground origin at the original wand emitter. */
      float h=(job.phase==OUT?job.start_heading:job.end_heading)*RAD_CDEG;
      float c=cosf(h),s=sinf(h);
      float f=job.phase==OUT?(float)spot_a:(float)(LIDAR_FORWARD+stop_mm+13);
      float l=job.phase==OUT?(float)spot_left:0.f;
      float n=job.phase==OUT?0.f:(float)job.p[3],w=job.phase==OUT?0.f:(float)job.p[4];
      Point("CAR_ODOM",n-job.p[0]+(a.x_mm-f)*c+(a.y_mm-l)*s,
            w-job.p[1]-(a.x_mm-f)*s+(a.y_mm-l)*c,-(float)job.p[2]);
    }
  }
}

void Mission_Init(void)
{
  memset(&job,0,sizeof job);
  memset(&logq,0,sizeof logq);
  memset(&pi,0,sizeof pi);
  trim = 0; spot_a = 150; spot_left = 0; stop_mm = 117;
}

bool Mission_Active(void) { return job.phase > IDLE && job.phase < DONE; }

static void Enter(Phase phase, const char *why, uint32_t now)
{
  Report("DATA STAGE id=%ld state=%s reason=%s\r\n",(long)job.id,phases[phase],why);
  job.phase = phase;
  job.reason = why;
  job.entered = now;
  job.dirty = true;
  job.votes = job.headings = 0;
  job.sin_sum = job.cos_sum = 0;
  job.last_field = now - 1U;
}

static void Fail(const char *why, uint32_t now)
{
  ImuPose_CancelCalibration();
  Vision_Stop();
  Avoid_Stop();
  MX1919_Stop();
  Arm_Stop(); /* Retain the commanded grip if holding a payload. */
  Enter(FAULT,why,now);
}

void Mission_Stop(void)
{
  if (Mission_Active()) Fail("cancel", HAL_GetTick());
}

static bool ArmReady(void)
{
  int16_t pose[SERVO_COUNT];
  if (Arm_IsBusy() || !Arm_IsEnabled()) return false;
  Arm_GetPose(pose);
  for (unsigned i=0; i<SERVO_COUNT; ++i) if (pose[i]!=servo_zero_pose[i]) return false;
  return true;
}

static bool InBounds(float x, float y)
{
  return isfinite(x) && isfinite(y) && hypotf(x,y) <= MAX_TRIP;
}

static void Route(bool back, int32_t heading, uint32_t now)
{
  const float h = heading * RAD_CDEG, c = cosf(h), s = sinf(h);
  if (!back) {
    job.start_heading = heading;
    job.located=true;
    CarPoint(h,"CAR");
    job.map_x += spot_a * c + spot_left * s;
    job.map_y += spot_left * c - spot_a * s;
  } else job.end_heading = heading;
  float x = job.map_x*c - job.map_y*s;
  float y = job.map_x*s + job.map_y*c;
  if (back) {
    /* Re-anchor at B after visual docking, not at the pre-docking waypoint.
       Grasp centre lies 130 mm ahead of lidar, lidar 75 mm ahead of chassis. */
    x = LIDAR_FORWARD + stop_mm + 13 - x;
    y = -y;
  }
  if (!InBounds(x,y) || (!back && hypotf(x,y) < 350)) { Fail("bad_goal",now); return; }
  job.x = (int16_t)lroundf(x);
  job.y = (int16_t)lroundf(y);
  Report("DATA ROUTE id=%ld leg=%s heading_cdeg=%ld forward_mm=%d left_mm=%d distance_mm=%ld "
         "turn_left_cdeg=%ld ref=%s\r\n",(long)job.id,back?"back":"out",(long)heading,job.x,job.y,
         lroundf(hypotf(x,y)),lroundf(atan2f(y,x)/RAD_CDEG),HEADING_MODEL);
  if (back && hypotf(x,y) <= HOME_RADIUS) { Enter(DONE,"at_home",now); return; }
  Avoid_MissionGoto(job.x, job.y, back ? HOME_RADIUS : END_RADIUS, now);
  Enter(back ? BACK : OUT, back ? "return" : "goto", now);
}

static bool MapHeading(BMM150_Sample sample, float *angle)
{
#if MISSION_MOUNT_TAG
  static const CarMount fit = MISSION_MOUNT_VALUES;
  const float field[3]={sample.x_nt*.001f, sample.y_nt*.001f, sample.z_nt*.001f};
  float a;
  if (!MountHeading(&fit,field,&a)) return false;
#else
  /* The driver already reports the vehicle heading for +Y forward, +X right.
     Apply only the optional fine trim, never the mounting rotation twice. */
  if (sample.heading_cdeg<0 || sample.heading_cdeg>=36000 ||
      hypotf((float)sample.x_nt,(float)sample.y_nt)<5000.f) return false;
  float a=sample.heading_cdeg*RAD_CDEG;
#endif
  *angle = a + trim * RAD_CDEG;
  return true;
}

void Mission_Heading(char *out, size_t size, uint32_t now)
{
  BMM150_Sample sample;
  uint32_t age;
  float a;
  if (!BMM150_GetSample(now,&sample,&age) || age>250 || !MapHeading(sample,&a)) {
    snprintf(out,size,"ERR MAP_FIELD\r\n");
    return;
  }
  snprintf(out,size,"DATA HEADING mount=%ld map_cdeg=%ld age_ms=%lu model=%s x_offset_cdeg=%s trim_cdeg=%ld\r\n",
           (long)MISSION_MOUNT_TAG,(long)Normal((int32_t)lroundf(a/RAD_CDEG)),(unsigned long)age,
           HEADING_MODEL,MISSION_MOUNT_TAG?"NA":"9000",(long)trim);
}

/* Each leg takes its own stationary compass fix, including after pickup. */
static void FixHeading(bool back, uint32_t now)
{
  uint32_t elapsed=now-job.entered;
  if (elapsed>4500U) { Fail("compass_timeout",now); return; }
  if (elapsed<450U) return;
  BMM150_Sample sample;
  uint32_t age;
  if (!BMM150_GetSample(now,&sample,&age) || age>250 || age>elapsed ||
      now-age==job.last_field) return;
  job.last_field=now-age;
  float a;
  if (!MapHeading(sample,&a)) return;
  job.sin_sum+=sinf(a);
  job.cos_sum+=cosf(a);
  if (++job.headings<8) return;
  if (hypotf(job.sin_sum,job.cos_sum)<7.94f) { Fail("mag_unstable",now); return; }
  int32_t heading=(int32_t)lroundf(atan2f(job.sin_sum,job.cos_sum)/RAD_CDEG);
  Route(back,Normal(heading),now);
}

/* W1 <task> A tag px py pu | H | B/R px py pu bx by bu | X | U */
void Mission_Radio(const char *text, uint32_t now, bool busy)
{
  if (strncmp(text,"W1 ",3) || strlen(text)>=112) return;
  char line[112], *v[10];
  strcpy(line,text);
  int n = WireOpen(line,v,10);
  int32_t id;
  if (n<3 || !WireInt(v[1],1,999999999,&id)) return;
  bool first=(n==3 || n==4 || n==7) && !strcmp(v[2],"A");
  int32_t tag=0,initial[3]={0};
  if (first && n>=4 && !WireInt(v[3],0,999999999,&tag)) return;
  if (first && n==7) for (int i=0;i<3;i++)
    if (!WireInt(v[i+4],-80000,80000,&initial[i])) return;
  if (first && id!=job.id && !Mission_Active()) {
    memset(&job,0,sizeof job);
    job.id = id;
    job.radio_rx = now;
    if (tag!=MISSION_MOUNT_TAG) { Enter(FAULT,"mount_mismatch",now); return; }
    if (busy || Arm_IsBusy() || Avoid_IsActive() || Vision_Active() ||
        MX1919_GetTarget(0) || MX1919_GetTarget(1) || ImuPose_IsCalibrating()) {
      Enter(FAULT,"busy",now); return;
    }
    if (n==7) {
      memcpy(job.p,initial,sizeof initial);
      job.has_a=true;
      Point("A",-(float)initial[0],-(float)initial[1],-(float)initial[2]);
      if (initial[2]<50 || initial[2]>3500) { Enter(FAULT,"point_geometry",now); return; }
    }
    if (!Arm_IsEnabled()) Arm_Enable();
    if (!ArmReady()) { Enter(FAULT,"arm_reset_required",now); return; }
    Enter(READY,"wait_b",now);
    return;
  }
  if (!job.id || job.id!=id) return;
  if (!Mission_Active()) {
    if (job.phase==DONE && n==3 && !strcmp(v[2],"U") && !job.unloaded &&
        !busy && !Arm_IsBusy() && Arm_IsEnabled() && !Vision_Active() &&
        !Avoid_IsActive() && !MX1919_GetTarget(0) && !MX1919_GetTarget(1)) {
      /* Only release P6 after the last pick pose. No other joint may move. */
      int16_t pose[SERVO_COUNT];
      Arm_GetPose(pose);
      if (memcmp(pose,pick_above_stages[PICK_ABOVE_STAGE_COUNT-1].pose,sizeof pose)) return;
      pose[5]=servo_zero_pose[5];
      if (Arm_Move(pose,1500U,now)==ARM_OK) {
        job.unloaded=true; job.reason="opening"; job.dirty=true;
      }
    }
    if (first) job.dirty=true;
    return;
  }
  if (first) {
    if (tag==MISSION_MOUNT_TAG) { job.radio_rx=now; job.dirty=true; }
    return;
  }
  if (n==9 && (!strcmp(v[2],"B") || !strcmp(v[2],"R"))) {
    job.dirty=true;
    if (job.phase!=READY) return;
    int32_t p[6];
    for (int i=0;i<6;i++) if (!WireInt(v[i+3],-80000,80000,&p[i])) { Fail("bad_points",now); return; }
    if (job.has_a && memcmp(job.p,p,3*sizeof *p)) { Fail("a_mismatch",now); return; }
    if (!job.has_a) Point("A",-(float)p[0],-(float)p[1],-(float)p[2]);
    memcpy(job.p,p,sizeof p);
    job.has_a=job.has_b=true;
    Point("TARGET",(float)(p[3]-p[0]),(float)(p[4]-p[1]),(float)(p[5]-p[2]));
    if (p[2]<50 || p[2]>3500 || abs((int)p[5])>350 || !InBounds((float)p[3],(float)p[4])) {
      Fail("point_geometry",now); return;
    }
    job.map_x=(float)p[3]; job.map_y=(float)p[4];
    job.radio_rx=now;
    /* Legacy R frames carry the same coordinates as B. No assumed wand position. */
    if (!Lidar_FreshScan(now)) Lidar_Request(true);
    Enter(HEADING,"measure_heading",now);
  } else if (n==3) {
    if (!strcmp(v[2],"X")) { Fail("wand_cancel",now); return; }
    if (strcmp(v[2],"H")) return;
    job.radio_rx=now;
  }
}

static void RadioStatus(uint32_t now)
{
  if (!job.id || (!job.dirty && (now-job.radio_tx<400U ||
      (!Mission_Active() && now-job.entered>5000U)))) return;
  if (!Serial_CanWrite(LINK_ZIGBEE)) return;
  char out[96];
  snprintf(out,sizeof out,"C1 %ld %s %s",(long)job.id,phases[job.phase],job.reason);
  if (WireSeal(out,sizeof out) && Serial_Send(LINK_ZIGBEE,out)) {
    job.dirty=false; job.radio_tx=now;
  }
}

/* The Pi polls: one verified observation, one response with the desired stage.
   P1 task sequence lock x bearing_ddeg width_px age_ms proof CRC16
   S1 task sequence phase CRC16 */
static const char *CameraPhase(void)
{
  if (job.phase==PICK && Arm_Lifting()) return "lift";
  return phases[job.phase];
}

static bool InGraspRange(uint32_t now)
{
  const RpScan *s = Lidar_FreshScan(now);
  if (!s || now-s->completed_ms>250 || s->period_ms>250) return false;
  int votes=0;
  for (int i=-2;i<=2;i++) {
    int d=s->distance_mm[(360+i)%360];
    if (d && d < stop_mm-10) return false;
    if (d && abs(d-stop_mm)<=10) ++votes;
  }
  return votes>=2;
}

void Mission_Camera(char *line, uint32_t now, char *reply, size_t size)
{
  char *v[10];
  int32_t f[8];
  static const int32_t lo[]={0,0,0,-1500,-700,0,0,0}, hi[]={999999999,65535,2,1500,700,960,999,2};
  snprintf(reply,size,"ERR P1_FORMAT\r\n");
  if (WireOpen(line,v,10)!=9 || strcmp(v[0],"P1")) return;
  for (int i=0;i<8;i++) if (!WireInt(v[i+1],lo[i],hi[i],&f[i])) return;
  if (f[3]*f[4]<0 || (f[2] ? !f[5] : (f[3] || f[4] || f[5]))) return;
  uint16_t seq=(uint16_t)f[1];
  if (f[0]==job.id && Mission_Active()) {
    uint16_t delta=(uint16_t)(seq-pi.seq);
    if (pi.valid && pi.id==job.id && (!delta || delta>=32768U)) {
      snprintf(reply,size,"ERR P1_SEQUENCE\r\n");
      return;
    }
    if (now-pi.rx>450U) job.votes=0;
    pi.valid=true; pi.id=job.id; pi.seq=seq; pi.rx=now;
    job.lock=(unsigned)f[2]; job.proof=(unsigned)f[7];
    if (f[6]<=500) job.last_pi=now;
    bool fresh=(uint32_t)f[6]<=FRAME_AGE && (uint32_t)f[6]<=now-job.entered;
    switch (job.phase) {
      case OUT: case NEARBY: {
        AvoidStatus nav=Avoid_GetStatus();
        bool near_goal=job.phase==NEARBY || nav.remaining_mm<=NEAR_RADIUS;
        bool running=job.phase==NEARBY || Avoid_IsActive();
        unsigned range=(running && fresh && f[2]==2) ? Vision_BoxRange(f[4],now) : 0;
        job.echo=range;
        if (range && ((near_goal && range<=1350) || (range<=850 && f[5]>=50)))
          ++job.votes;
        else job.votes=0;
        if (job.votes>=3) {
          Avoid_Stop();
          MX1919_Stop();
          if (!Vision_BeginBox((uint16_t)stop_mm,now)) Fail("dock_busy",now);
          else Enter(DOCK,near_goal?"box_near":"box_lidar",now);
        }
        break;
      }
      case DOCK:
        if (now-job.entered>=300U+(uint32_t)f[6])
          Vision_Box(seq,f[2],f[3],f[4],f[5],(unsigned)f[6],now);
        break;
      case BASELINE:
        if (fresh && f[2] && f[7]==1 && abs((int)f[3])<=35 && f[5]>=40 && InGraspRange(now))
          ++job.votes;
        else job.votes=0;
        if (job.votes>=3) {
          if (!ArmReady() || Arm_Pick(now)!=ARM_OK) Fail("arm_rejected",now);
          else Enter(PICK,"grasp",now);
        }
        break;
      case PICK:
        if (fresh && Arm_Lifting() && f[2] && f[7]==2) job.lift_seen=true;
        break;
      case VERIFY:
        if (fresh && job.lift_seen && f[7]==2) ++job.votes; else job.votes=0;
        if (job.votes>=3) Enter(HOME_FIX,"camera_confirmed",now);
        break;
      default: break;
    }
  }
  snprintf(reply,size,"S1 %ld %u %s",(long)job.id,(unsigned)seq,CameraPhase());
  WireSeal(reply,size);
}

void Mission_Process(uint32_t now)
{
  if (Mission_Active()) {
    uint32_t elapsed=now-job.entered;
    if (now-job.radio_rx>LINK_TIMEOUT) Fail("wand_lost",now);
    else if (job.phase>=DOCK && job.phase<=VERIFY && (pi.id!=job.id || now-job.last_pi>CAMERA_TIMEOUT))
      Fail("camera_lost",now);
    else switch (job.phase) {
      case READY: {
        if (elapsed>60000) { Fail("b_timeout",now); break; }
        if (!job.has_a || job.preview || elapsed<450U) break;
        BMM150_Sample sample;
        uint32_t age;
        if (BMM150_GetSample(now,&sample,&age) && age<=200 && now-age!=job.last_field) {
          job.last_field=now-age;
          if (MapHeading(sample,&job.preview_h)) {
            CarPoint(job.preview_h,"CAR_EST"); job.preview=true;
          }
        }
        break;
      }
      case HEADING: FixHeading(false,now); break;
      case OUT: case BACK: {
        AvoidStatus nav=Avoid_GetStatus();
        if (!strcmp(nav.state,"arrived")) {
          if (job.phase==OUT) Enter(NEARBY,"wait_box",now);
          else Enter(DONE,"at_home",now);
        } else if (!Avoid_IsActive()) Fail(nav.state,now);
        else if (elapsed>90000U) Fail("travel_timeout",now);
        break;
      }
      case NEARBY: if (elapsed>15000) Fail("box_missing",now); break;
      case DOCK:
        if (Vision_Docked()) Enter(BASELINE,"box_still",now);
        else if (!Vision_Active()) Fail(Vision_Reason(),now);
        break;
      case BASELINE: if (elapsed>6000) Fail("baseline_timeout",now); break;
      case PICK:
        if (!Arm_IsBusy()) Enter(VERIFY,"check_lift",now);
        else if (elapsed>20000) Fail("arm_timeout",now);
        break;
      case VERIFY: if (elapsed>5500) Fail("pickup_unconfirmed",now); break;
      case HOME_FIX: FixHeading(true,now); break;
      default: break;
    }
  }
  RadioStatus(now);
}

void Mission_Status(char *text,size_t size,uint32_t now)
{
  AvoidStatus a=Avoid_GetStatus();
  snprintf(text,size,"DATA MISSION id=%ld state=%s reason=%s goal=%d,%d remaining=%lu nav=%s "
           "heading_cd=%ld,%ld pi_age=%lu radio_age=%lu votes=%u config=%ld,%ld,%ld "
           "a_left_mm=%ld lock=%u handoff_mm=%u proof=%u lift_seen=%u mount=%ld ref=%s model=%s\r\n",
           (long)job.id,phases[job.phase],job.reason?job.reason:"idle",job.x,job.y,(unsigned long)a.remaining_mm,
           a.state,(long)job.start_heading,(long)job.end_heading,
           (unsigned long)(job.last_pi?now-job.last_pi:0),(unsigned long)(job.id?now-job.radio_rx:0),
           job.votes,(long)trim,(long)spot_a,(long)stop_mm,
           (long)spot_left,job.lock,job.echo,job.proof,(unsigned)job.lift_seen,(long)MISSION_MOUNT_TAG,
           job.located?HEADING_MODEL:"none",HEADING_MODEL);
}

void Mission_Config(char *text,char *reply,size_t size)
{
  int32_t a,b,c,left=0;
  char *v[3];
  for (int i=0;i<3;++i) {
    v[i]=text;
    char *p=strchr(text,' ');
    if (i<2 && !p) { snprintf(reply,size,"ERR CONFIG\r\n"); return; }
    if (p && i<2) { *p=0; text=p+1; }
  }
  char *side=strchr(v[2],' ');
  if (side) *side++=0;
  if (Mission_Active() || !WireInt(v[0],-18000,18000,&a) || !WireInt(v[1],-500,500,&b) ||
      (side && !WireInt(side,-500,500,&left)) ||
      !WireInt(v[2],105,130,&c)) { snprintf(reply,size,"ERR CONFIG\r\n"); return; }
  trim=a; spot_a=b; spot_left=left; stop_mm=c;
  snprintf(reply,size,"OK MISSION_CONFIG\r\n");
}
