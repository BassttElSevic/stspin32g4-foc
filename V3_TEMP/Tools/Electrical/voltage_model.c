#include "voltage_model.h"
#include <math.h>

AlphaBeta_t FOC_DutyVector(DutyABC_t d)
{
    return (AlphaBeta_t){(2*d.a-d.b-d.c)/3,(d.b-d.c)*0.57735026919f};
}
AlphaBeta_t FOC_AppliedVoltage(AlphaBeta_t previous,AlphaBeta_t recent,PhaseCurrent_t i,
                               float bus,float w,float deadtime_duty)
{
    float d=bus*deadtime_duty;
    PhaseCurrent_t drop={d*Math_Clamp(i.ia*4,-1,1),d*Math_Clamp(i.ib*4,-1,1),d*Math_Clamp(i.ic*4,-1,1)};
    float common=(drop.ia+drop.ib+drop.ic)/3;
    drop.ia-=common; drop.ib-=common; drop.ic-=common;
    AlphaBeta_t loss=Math_Clarke(drop);
    return (AlphaBeta_t){bus*((1-w)*previous.alpha+w*recent.alpha)-loss.alpha,
                         bus*((1-w)*previous.beta+w*recent.beta)-loss.beta};
}

/* Amplitude-invariant alpha/beta volts; duty increases the phase voltage. */
#if defined(__arm__) && defined(__GNUC__)
/* Keep one modulator in flash for the current loop and carrier injection. */
__attribute__((noinline))
#endif
bool SVPWM_Calculate(AlphaBeta_t v,float bus,float limit,DutyABC_t *out,uint8_t *sector)
{
    if (!out || !sector || !isfinite(bus) || bus<=0.001f || !isfinite(limit) || limit<=0 || limit>1 ||
        !isfinite(v.alpha) || !isfinite(v.beta)) return false;
    float a=v.alpha,b=-0.5f*v.alpha+0.86602540378f*v.beta,c=-0.5f*v.alpha-0.86602540378f*v.beta;
    float hi=a>b?a:b,lo=a<b?a:b;
    if(c>hi)hi=c;
    if(c<lo)lo=c;
    float span=hi-lo;
    if (!isfinite(span)) return false;
    float scale=span>limit*bus ? limit*bus/span : 1;
    float offset=(hi+lo)*0.5f;
    const float per_volt=scale/bus;
    *out=(DutyABC_t){0.5f+(a-offset)*per_volt,0.5f+(b-offset)*per_volt,0.5f+(c-offset)*per_volt};
    /* Sector is diagnostic; no atan2 is needed on the control path. */
    if (v.alpha==0 && v.beta==0) *sector=0;
    else if (v.beta>=0) *sector=v.alpha>=0 ? (v.beta<=1.73205080757f*v.alpha?1:2) :
        (v.beta>=-1.73205080757f*v.alpha?2:3);
    else *sector=v.alpha<0 ? (v.beta>=1.73205080757f*v.alpha?4:5) :
        (v.beta<=-1.73205080757f*v.alpha?5:6);
    return true;
}
