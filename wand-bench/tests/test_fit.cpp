#undef NDEBUG
#include <cassert>
#include "../src/mount_fit.h"

using namespace WandFit;
static V imu(V a){return {a.z,a.x,a.y};}
static V mag(V a){return {6-a.y,12-a.x,-8-a.z};}

int main() {
    Reading samples[8];
    for (int i=0;i<4;i++) {
        float t=i*1.57079632679f;
        float x=18*cosf(t)-12*sinf(t), y=18*sinf(t)+12*cosf(t);
        samples[i]={imu({0,0,1}), mag({x,y,-38})};
        samples[i+4]={imu({-1,0,0}),mag({38,y,x})};
    }
    WandMount fit;
    assert(solve(samples,fit));
    for (int h=0;h<360;h+=5) for (int p=0;p<90;p+=5) {
        float yaw=h*.01745329252f, pitch=p*.01745329252f;
        float c=cosf(pitch),s=sinf(pitch),r=sqrtf(18*18+12*12);
        float x=r*cosf(yaw),y=r*sinf(yaw);
        float a[3],m[3],b[3];
        store(a,imu({-s,0,c})); store(m,mag({x*c+38*s,y,x*s-38*c}));
        assert(mountBeam(fit,a,m,b));
        assert(fabsf(b[0]-c*cosf(yaw))<1e-4f);
        assert(fabsf(b[1]+c*sinf(yaw))<1e-4f);
        assert(fabsf(b[2]+s)<1e-4f);
    }
    samples[1]=samples[2];
    assert(!solve(samples,fit));
}
