#include "sliding_speed.h"
#include <math.h>

static float symmetric_limit(float value, float limit)
{
    return fminf(fmaxf(value,-limit),limit);
}

bool SlidingSpeed_ConfigValid(const SlidingSpeedConfig *c)
{
    return c && isfinite(c->switching_a) && c->switching_a>0 &&
        isfinite(c->boundary_rad_s) && c->boundary_rad_s>0 &&
        isfinite(c->lead_s) && c->lead_s>=0 &&
        isfinite(c->acceleration_filter_s) && c->acceleration_filter_s>0 &&
        isfinite(c->load_rate_a_s) && c->load_rate_a_s>=0 &&
        isfinite(c->load_limit_a) && c->load_limit_a>=0;
}

void SlidingSpeed_Reset(SlidingSpeed *s)
{
    *s=(SlidingSpeed){0};
}

float SlidingSpeed_Update(SlidingSpeed *s, const SlidingSpeedConfig *c, float ref,
                          float speed, float dt)
{
    if (!isfinite(ref) || !isfinite(speed) || !(dt>0) || !isfinite(dt)) return NAN;
    if (!s->initialized) {
        s->previous_speed=speed;
        s->initialized=true;
    }
    /* Filter the rate of measured motion, avoiding a reference-step derivative. */
    s->acceleration+=((speed-s->previous_speed)-dt*s->acceleration)/(c->acceleration_filter_s+dt);
    s->previous_speed=speed;
    const float surface=ref-speed-c->lead_s*s->acceleration;
    const float switching=symmetric_limit(surface/c->boundary_rad_s,1.0f);
    const float load_error=symmetric_limit((ref-speed)/c->boundary_rad_s,1.0f);
    const float next=symmetric_limit(s->load_a+dt*c->load_rate_a_s*load_error,c->load_limit_a);
    s->load_step_a=next-s->load_a;
    s->load_a=next;
    if(s->entry_offset_a!=0.0f){
        s->entry_offset_a*=0.020f/(0.020f+dt);
        if(fabsf(s->entry_offset_a)<0.0001f)s->entry_offset_a=0.0f;
    }
    s->request_a=next+c->switching_a*switching+s->entry_offset_a;
    return s->request_a;
}

float SlidingSpeed_MatchOutput(SlidingSpeed *s,float applied)
{
    /* A bumpless handover measures the torque already applied. Keep it in
     * the decaying entry term; sustained load is learnt from speed error. */
    s->entry_offset_a+=applied-s->request_a;
    s->load_step_a=0.0f;
    s->request_a=applied;
    return applied;
}

void SlidingSpeed_Track(SlidingSpeed *s,float applied)
{
    if ((s->request_a-applied)*s->load_step_a>0) s->load_a-=s->load_step_a;
    s->load_step_a=0;
}
