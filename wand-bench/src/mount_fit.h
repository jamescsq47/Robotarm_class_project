#pragma once
#include "mount_beam.h"

// Horizontal beam followed by vertical downward beam. Within each set
// rotate clockwise about gravity, four quarter turns starting anywhere.
namespace WandFit {
struct V { float x,y,z; };
struct Reading { V a,m; };
inline V add(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline V mul(V a,float k){return {a.x*k,a.y*k,a.z*k};}
inline V sub(V a,V b){return add(a,mul(b,-1));}
inline float product(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline V perpendicular(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float length(V a){return sqrtf(product(a,a));}
inline V unit(V a){return mul(a,1.f/length(a));}
inline void store(float *p,V v){p[0]=v.x; p[1]=v.y; p[2]=v.z;}
struct Circle { V centre,magUp,imuUp; float radius; };
inline bool circle(const Reading *r,Circle &out){
    V c=mul(sub(r[0].m,r[2].m),.5f), s=mul(sub(r[1].m,r[3].m),.5f);
    float radius=.5f*(length(c)+length(s));
    if (!(radius>5 && radius<100) || fabsf(length(c)-length(s))>.25f*radius ||
        fabsf(product(unit(c),unit(s)))>.18f) return false;
    V centre={}, g={};
    for(int i=0;i<4;i++){
        centre=add(centre,mul(r[i].m,.25f));
        g=add(g,mul(r[i].a,.25f));
    }
    if (length(sub(mul(add(r[0].m,r[2].m),.5f),centre))>fmaxf(1.2f,.08f*radius)
        || !(length(g)>.9f && length(g)<1.1f)) return false;
    for(int i=0;i<4;i++) if (length(sub(g,r[i].a))>.08f) return false;
    out={centre,unit(perpendicular(c,s)),unit(g),radius};
    return true;
}

inline bool solve(const Reading *r,WandMount &fit){
    Circle a,b;
    if (!circle(r,a) || !circle(r+4,b) || fabsf(a.radius-b.radius)>.15f*a.radius ||
        fabsf(product(a.magUp,b.magUp))>.14f || fabsf(product(a.imuUp,b.imuUp))>.14f) return false;
    V diff=sub(a.magUp,b.magUp);
    float vertical=product(sub(a.centre,b.centre),diff)/product(diff,diff);
    V biasA=sub(a.centre,mul(a.magUp,vertical)),biasB=sub(b.centre,mul(b.magUp,vertical));
    if (length(sub(biasA,biasB))>fmaxf(2,.1f*a.radius)) return false;
    store(fit.bias,mul(add(biasA,biasB),.5f));
    V mLeft=unit(perpendicular(b.magUp,a.magUp)), iLeft=unit(perpendicular(b.imuUp,a.imuUp));
    V mFront=perpendicular(mLeft,a.magUp),iFront=perpendicular(iLeft,a.imuUp);
    store(fit.forward,iFront);
    float f[3],l[3],u[3];
    store(f,iFront); store(l,iLeft); store(u,a.imuUp);
    float *rows[]={fit.row0,fit.row1,fit.row2};
    for (int i=0;i<3;i++)
        store(rows[i],add(add(mul(mFront,f[i]),mul(mLeft,l[i])),mul(a.magUp,u[i])));
    // Use magnetic north / west. No alignment with the car during installation.
    fit.reference[0]=1; fit.reference[1]=0;
    return true;
}
}
