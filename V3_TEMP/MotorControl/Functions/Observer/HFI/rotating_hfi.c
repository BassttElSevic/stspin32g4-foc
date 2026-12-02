/* Spatial Fourier method after Benjamin Vedder, VESC bldc mcpwm_foc.c,
 * FOC_SENSOR_MODE_HFI / FOC_AMB_MODE_SIX_VECTOR. See docs/rotating-hfi.md.
 * This implementation uses the board's alpha/beta convention and SI units. */
#include "rotating_hfi.h"
#include <math.h>
static const float cosine[RHFI_DIRECTIONS] = {
    1,.92387953f,.70710678f,.38268343f,0,-.38268343f,-.70710678f,-.92387953f,
    -1,-.92387953f,-.70710678f,-.38268343f,0,.38268343f,.70710678f,.92387953f};
AlphaBeta_t RotatingHfi_Direction(unsigned i)
{
    return (AlphaBeta_t){cosine[i&15u],cosine[(i+12u)&15u]};
}
RotatingHfiSpectrum RotatingHfi_Analyze(const float response[RHFI_DIRECTIONS],const MathBackend_t *math)
{
    float dc=0, xc=0,xs=0,yc=0,ys=0;
    for(unsigned i=0;i<RHFI_DIRECTIONS;++i){
        const AlphaBeta_t a=RotatingHfi_Direction(i), b=RotatingHfi_Direction(2*i);
        const float r=response[i];
        dc+=r; xc+=r*a.alpha; xs+=r*a.beta; yc+=r*b.alpha; ys+=r*b.beta;
    }
    RotatingHfiSpectrum s={.inv_mean=dc/RHFI_DIRECTIONS};
    s.first=2.0f/RHFI_DIRECTIONS*sqrtf(xc*xc+xs*xs);
    s.second=2.0f/RHFI_DIRECTIONS*sqrtf(yc*yc+ys*ys);
    if(!(s.inv_mean>s.second && s.second>0))return s;
    s.low_h=1.0f/(s.inv_mean+s.second);
    s.high_h=1.0f/(s.inv_mean-s.second);
    s.axis=0.5f*Math_Phase(math,ys,yc);
    s.pole_angle=Math_Phase(math,xs,xc);
    s.valid=isfinite(s.axis) && isfinite(s.pole_angle);
    return s;
}
bool RotatingHfi_Update(RotatingHfiTrack *t,const RotatingHfiSpectrum *s,float dt,unsigned count)
{
    if(!s->valid || !(dt>0) || !count)return false;
    const float pi=3.141592654f;
    const float prediction=t->initialized?t->angle+t->omega*dt:s->axis;
    float d=Math_SignedArc(s->axis-prediction);
    if(d>pi/2)d-=pi;
    if(d<-pi/2)d+=pi;
    float next=prediction+d;
    if(t->initialized)t->omega+=0.22f*(Math_SignedArc(next-t->angle)/dt-t->omega);
    if(!t->polarized){
        ++t->votes;
        if(fabsf(Math_SignedArc(next-s->pole_angle))>pi/2)++t->flips;
        if(t->votes==count){
            if(2*t->flips>=count)next+=pi;
            t->polarized=true;
        }
    }
    t->angle=Math_WrapNearbyRadians(next);t->initialized=true;
    return true;
}
