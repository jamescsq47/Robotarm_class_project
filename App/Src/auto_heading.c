#include "auto_heading.h"
#include <string.h>
#ifdef STM32F407xx
#include "stm32f4xx_hal.h"
#endif

#define BINS 24
#define TAU 6.28318530718f
typedef struct { float c,s,m[3]; unsigned weight; } Sample;
static Sample bins[BINS];
static unsigned count;
static CarMount model;
static bool valid,saved;
static bool installed;

static float Dot(const float a[3],const float b[3])
{
  return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static bool Sane(const CarMount *p)
{
  float c=Dot(p->cosine,p->cosine), s=Dot(p->sine,p->sine);
  return c>=.0001f && s>=.0001f && c<=.04f && s<=.04f &&
         Dot(p->centre,p->centre)<40000.0f &&
         fabsf(Dot(p->cosine,p->sine)) < .25f*sqrtf(c*s) &&
         c<1.65f*s && s<1.65f*c;
}

/* The F407 linker reserves sector 11. Append to erased slots only, never
 * erase from the robot. Write the validity word last for power-loss recovery. */
#define MAGIC 0x43414D31U
#define MOUNT_MAGIC 0x43414D32U
typedef struct { CarMount fit; uint32_t crc, magic; } Record;
_Static_assert(sizeof(Record)==44,"Unexpected heading record layout");
#ifdef STM32F407xx
extern const uint32_t __heading_store[];
#define STORE ((const volatile uint32_t *)__heading_store)
#define SLOTS 128U
#else
#define SLOTS 8U
static uint32_t mock[SLOTS*11];
static bool initialized;
#define STORE mock
#endif
static uint32_t Checksum(const CarMount *p)
{
  uint32_t c=0xffffffffU;
  const unsigned char *bytes=(const unsigned char *)p;
  for (size_t i=0;i<sizeof(*p);i++) {
    c ^= bytes[i];
    for (int j=0;j<8;j++) c=(c>>1)^((c&1)?0xedb88320U:0U);
  }
  return ~c;
}

static bool ReadSlot(unsigned slot,Record *record)
{
  uint32_t words[11];
  bool blank=true;
  for (unsigned i=0;i<11;i++) {
    words[i]=STORE[slot*11+i];
    if (words[i]!=UINT32_MAX) blank=false;
  }
  memcpy(record,words,sizeof words);
  return blank;
}
static int next;
static void Load(void)
{
#ifndef STM32F407xx
  if (!initialized) { memset(mock,0xff,sizeof mock); initialized=true; }
#endif
  next=0;
  valid=saved=installed=false;
  for (unsigned i=0;i<SLOTS;i++) {
    Record r;
    if (ReadSlot(i,&r)) continue;
    if ((r.magic==MAGIC || r.magic==MOUNT_MAGIC) && r.crc==Checksum(&r.fit) && Sane(&r.fit)) {
      model=r.fit;
      installed=r.magic==MOUNT_MAGIC;
      valid=saved=true;
    } else if (r.magic!=UINT32_MAX) {
      /* Unrecognized data in our reserved region: don't write here. */
      next=-1;
    }
    if (next>=0) next=(int)i+1;
  }
}
static bool Save(const CarMount *candidate, uint32_t magic)
{
  if (next<0 || (unsigned)next>=SLOTS) return false;
  Record test, record={*candidate,Checksum(candidate),magic};
  unsigned slot=(unsigned)next;
  if (!ReadSlot(slot,&test)) return false;
  uint32_t words[11];
  memcpy(words,&record,sizeof words);
#ifdef STM32F407xx
  if (HAL_FLASH_Unlock()!=HAL_OK) return false;
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
  bool ok=true;
  for (unsigned i=0;i<11;i++) {
    uint32_t address=(uint32_t)&STORE[slot*11+i];
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,address,words[i])!=HAL_OK) {
      ok=false; break;
    }
  }
  (void)HAL_FLASH_Lock();
  /* Programmed flash may have been read through the ART data cache. */
  if (FLASH->ACR & FLASH_ACR_DCEN) {
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_ENABLE();
  }
  ++next;
  if (!ok) return false;
#else
  memcpy(mock+11*slot,words,sizeof words);
  ++next;
#endif
  return !ReadSlot(slot,&test) && memcmp(&test,&record,sizeof test)==0;
}

void AutoHeading_Init(void) { Load(); AutoHeading_Begin(); }
void AutoHeading_Begin(void) { count=0; memset(bins,0,sizeof bins); }
unsigned AutoHeading_Count(void) { return count; }
const char *AutoHeading_State(void) { return installed?"installed":saved?"saved":valid?"ram":"unlearned"; }
bool AutoHeading_HasMount(void) { return installed; }

/* Recover raw X's sinusoid Ux cos(h) + Vx sin(h) from the fitted inverse.
 * For a level board, atan2(-Vx,Ux) is X's clockwise offset from forward. */
bool AutoHeading_SensorOffset(float *angle)
{
  if (!valid) return false;
  const float *c=model.cosine,*s=model.sine;
  float cc=Dot(c,c),cs=Dot(c,s),ss=Dot(s,s),det=cc*ss-cs*cs;
  float ux=ss*c[0]-cs*s[0],vx=cc*s[0]-cs*c[0];
  if (ux*ux+vx*vx < .25f*det*ss) return false;
  *angle=atan2f(-vx,ux);
  return true;
}

bool AutoHeading_Read(const float field[3],float *heading)
{
  if (!valid) return false;
  float d[3],normal[3];
  for (int i=0;i<3;i++) {
    int j=(i+1)%3,k=(i+2)%3;
    d[i]=field[i]-model.centre[i];
    normal[i]=model.cosine[j]*model.sine[k]-model.sine[j]*model.cosine[k];
  }
  /* Reject field changes out of the learnt plane as well as radial changes. */
  return fabsf(Dot(normal,d))<=5.f*sqrtf(Dot(normal,normal)) &&
         MountHeading(&model,field,heading);
}

void AutoHeading_Add(float angle,const float field[3],bool stopped)
{
  float n=Dot(field,field);
  if (!(n>100 && n<22500) || !isfinite(angle)) return;
  int k=(int)lroundf(remainderf(angle,TAU)*BINS/TAU);
  Sample *p=&bins[(k+BINS)%BINS];
  if (p->weight && (!stopped || p->weight>1)) return;
  if (!p->weight) ++count;
  p->weight=stopped?3U:1U;
  p->c=cosf(angle); p->s=sinf(angle);
  memcpy(p->m,field,sizeof p->m);
}

/* Least squares on the MCU. Fit all three components of
 * B = centre + U cos(heading) + V sin(heading), with equal angular bins.
 * Centring first reduces the solve to one shared 2x2 system. */
static bool Fit(CarMount *result,bool full_turn)
{
  if (count<(full_turn?20U:7U)) return false;
  float c=0,s=0,m[3]={0},total=0;
  unsigned anchors=0;
  for (int k=0;k<BINS;k++) {
    const Sample *p=&bins[k];
    float w=(float)p->weight;
    if (w>1) anchors++;
    total+=w; c+=w*p->c; s+=w*p->s;
    for (int j=0;j<3;j++) m[j]+=w*p->m[j];
  }
  if (anchors<(full_turn?1U:2U)) return false;
  c/=total; s/=total;
  for (int j=0;j<3;j++) m[j]/=total;
  float cc=0,cs=0,ss=0,cm[3]={0},sm[3]={0};
  for (int k=0;k<BINS;k++) {
    const Sample *p=&bins[k];
    float x=p->c-c,y=p->s-s,w=(float)p->weight;
    cc+=w*x*x; cs+=w*x*y; ss+=w*y*y;
    for (int j=0;j<3;j++) {
      cm[j]+=w*x*(p->m[j]-m[j]);
      sm[j]+=w*y*(p->m[j]-m[j]);
    }
  }
  float det=cc*ss-cs*cs;
  if (det < .025f*total*total) return false;
  float u[3],v[3];
  CarMount fit;
  for (int j=0;j<3;j++) {
    u[j]=(ss*cm[j]-cs*sm[j])/det;
    v[j]=(cc*sm[j]-cs*cm[j])/det;
    fit.centre[j]=m[j]-c*u[j]-s*v[j];
  }
  float uu=Dot(u,u),uv=Dot(u,v),vv=Dot(v,v);
  det=uu*vv-uv*uv;
  if (det<1) return false;
  for (int j=0;j<3;j++) {
    fit.cosine[j]=(vv*u[j]-uv*v[j])/det;
    fit.sine[j]=(uu*v[j]-uv*u[j])/det;
  }
  if (!Sane(&fit)) return false;
  float residual=0;
  for (int k=0;k<BINS;k++) {
    const Sample *p=&bins[k];
    if (!p->weight) continue;
    float angle;
    if (!MountHeading(&fit,p->m,&angle) ||
        cosf(angle)*p->c+sinf(angle)*p->s < (p->weight>1?.9925f:.978f)) return false;
    float e[3];
    for (int j=0;j<3;j++) e[j]=p->m[j]-fit.centre[j]-p->c*u[j]-p->s*v[j];
    residual+=Dot(e,e);
  }
  if (residual>count*.01f*fminf(uu,vv)) return false;
  *result=fit;
  return true;
}

bool AutoHeading_Finish(void)
{
  CarMount fit;
  if (installed || !Fit(&fit,false)) return false;
  saved=Save(&fit,MAGIC);
  model=fit; valid=true;
  return true;
}

/* The manual sweep has a known heading at both ends. Commit only if the
 * independent, stationary closing measurement agrees and flash verifies. */
bool AutoHeading_SaveMount(float initial_rad,const float final_field[3])
{
  CarMount fit;
  float closing;
  if (!Fit(&fit,true) || !MountHeading(&fit,final_field,&closing) ||
      cosf(closing-initial_rad)<.99452f || !Save(&fit,MOUNT_MAGIC)) return false;
  model=fit;
  installed=valid=saved=true;
  return true;
}

bool AutoHeading_FromBox(float dx,float dy,float ox,float oy,
                         float bearing,unsigned echo,float *heading)
{
  /* Target is on the positive optical ray. Intersection with the circle
   * centred on A, radius |AB|, recovers the direction of AB in car axes. */
  float d=hypotf(dx,dy), u=cosf(bearing), v=-sinf(bearing);
  if (d<300 || d<=hypotf(ox,oy)+100 || fabsf(bearing)>1.1f) return false;
  float t=ox*u+oy*v;
  float range=t+sqrtf(t*t+d*d-ox*ox-oy*oy);
  if (!isfinite(range) || range<150 || range>10500 ||
      (echo && fabsf(range-13-echo)>fmaxf(180.f,.25f*range))) return false;
  *heading=remainderf(atan2f(range*v-oy,range*u-ox)-atan2f(dy,dx),TAU);
  return true;
}
