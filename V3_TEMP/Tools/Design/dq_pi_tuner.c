#include "dq_pi_tuner.h"
#include <math.h>

float DQPI_ChooseBandwidth(float requested_hz,float period_s)
{
    if(!isfinite(requested_hz) || requested_hz<=0 || !isfinite(period_s) || period_s<=0)
        return 0.0f;
    return fminf(requested_hz,0.10f/period_s);
}

bool DQPI_Tune(float rs, float ld, float lq, float hz, float dt, float limit,
               PIConfig_t *d, PIConfig_t *q)
{
    PIConfig_t next_d, next_q;
    if (!d || !q || d==q || DQPI_ChooseBandwidth(hz,dt)!=hz ||
        !Controller_DesignCurrentPI(rs,ld,hz,dt,limit,&next_d) ||
        !Controller_DesignCurrentPI(rs,lq,hz,dt,limit,&next_q)) return false;
    *d=next_d;
    *q=next_q;
    return true;
}

bool DQPI_ApplyIncrementalResistance(float hz,float delta_d,float delta_q,PIConfig_t *d,PIConfig_t *q)
{
    if(!d || !q || d==q || !(hz>0) ||
       DQPI_ChooseBandwidth(hz,d->dt_s)!=hz || d->dt_s!=q->dt_s) return false;
    const float wc=6.28318530718f*hz;
    PIConfig_t next_d=*d,next_q=*q;
    next_d.ki_per_s+=wc*delta_d;
    next_q.ki_per_s+=wc*delta_q;
    if(!PI_ConfigValid(&next_d) || !PI_ConfigValid(&next_q) ||
       next_d.ki_per_s<=0 || next_q.ki_per_s<=0) return false;
    *d=next_d;
    *q=next_q;
    return true;
}

__attribute__((optimize("O3"))) bool Controller_DesignCurrentPI(float r, float l, float hz, float dt, float limit, PIConfig_t *out)
{
    if (!out || !isfinite(r) || r<=0 || !isfinite(l) || l<=0 || !isfinite(hz) || hz<=0 ||
        !isfinite(dt) || dt<=0 || hz*dt>=0.5f || !isfinite(limit) || limit<=0) return false;
    float wc=6.28318530718f*hz;
    PIConfig_t c={l*wc,r*wc,dt,-limit,limit};
    if (!PI_ConfigValid(&c)) return false;
    *out=c; return true;
}
