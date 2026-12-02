#include "pi_controller.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp(float x, float lo, float hi)
{ return x < lo ? lo : (x > hi ? hi : x); }
bool PI_ConfigValid(const PIConfig_t *c)
{
    return c && isfinite(c->kp) && c->kp >= 0 && isfinite(c->ki_per_s) && c->ki_per_s >= 0 &&
        isfinite(c->dt_s) && c->dt_s > 0 && isfinite(c->output_min) &&
        isfinite(c->output_max) && c->output_min < c->output_max;
}
bool PI_Init(PIController_t *p, const PIConfig_t *c)
{
    if (!p || !PI_ConfigValid(c)) return false;
    memset(p,0,sizeof(*p)); p->config=*c; return true;
}
void PI_Reset(PIController_t *p, float value)
{
    if (!p) return;
    value = isfinite(value) ? clamp(value,p->config.output_min,p->config.output_max) : 0;
    p->integrator=value; p->last_output=value; p->last_error=0; p->committed_increment=0;
}
float PI_Update(PIController_t *p, float error)
{
    return PI_UpdateSplit(p,error,error,p?p->config.dt_s:0.0f);
}
float PI_UpdateSplit(PIController_t *p,float proportional_error,float error,float dt_s)
{
    if (!p || !isfinite(error) || !isfinite(proportional_error) || !(dt_s>0.0f)) return NAN;
    float increment=p->config.ki_per_s*dt_s*error;
    float candidate=p->integrator+increment;
    float u=p->config.kp*proportional_error+candidate;
    if (!isfinite(u) || !isfinite(candidate)) return NAN;
    u=clamp(u,p->config.output_min,p->config.output_max);
    bool undo=(u>=p->config.output_max && error>0) || (u<=p->config.output_min && error<0);
    p->committed_increment=undo ? 0 : increment;
    if (!undo) p->integrator=candidate;
    p->last_error=error; p->last_output=u;
    return u;
}
void PI_TrackAppliedOutput(PIController_t *p, float u)
{
    if (!p || !isfinite(u)) return;
    if ((p->last_output-u)*p->last_error>0) p->integrator-=p->committed_increment;
    p->committed_increment=0;
}
