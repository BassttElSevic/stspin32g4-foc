#include "protection.h"
#include <math.h>

bool Protection_CheckPhaseCurrent(PhaseCurrent_t i,float trip_a)
{
    return fabsf(i.ia)<trip_a && fabsf(i.ib)<trip_a && fabsf(i.ic)<trip_a;
}

bool Protection_CheckBusVoltage(float v,float minimum_v,float maximum_v)
{
    return v>=minimum_v && v<=maximum_v;
}

bool Protection_LimitDQCurrent(DQ_t request,float max_a,DQ_t *limited)
{
    return max_a>0.0f && Math_LimitDQ(request,max_a,limited);
}

float Protection_LimitRegeneration(float iq,float bus,int direction,const ProtectionConfig_t *c)
{
    if (!c || !isfinite(bus) || !isfinite(iq)) return NAN;
    if (iq*direction>=0.0f) return iq;
    float fraction=Math_Clamp((c->brake_cutoff_v-bus)/(c->brake_cutoff_v-c->brake_taper_v),0,1);
    float cap=c->brake_max_a*fraction;
    return Math_Clamp(iq,-cap,cap);
}

bool Protection_LimitCurrentReference(DQ_t request,float motor_limit_a,float bus_v,int direction,
                                      bool tracking,const ProtectionConfig_t *config,DQ_t *limited)
{
    float vector_limit=motor_limit_a;
    if (tracking) {
        const bool braking=request.q*direction<0.0f;
        request.q=Protection_LimitRegeneration(request.q,bus_v,direction,config);
        /* Extend the envelope only as far as the permitted braking Iq. */
        if (braking) vector_limit=fmaxf(vector_limit,fabsf(request.q));
    }
    return Protection_LimitDQCurrent(request,vector_limit,limited);
}
