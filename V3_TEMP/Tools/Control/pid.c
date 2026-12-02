#include "pid.h"
#include "filter_design.h"
#include <math.h>
#include <string.h>

bool PID_Init(PIDController_t *p, const PIDConfig_t *c)
{
    if (!p || !c || !isfinite(c->kd_s) || c->kd_s<0 ||
        !isfinite(c->derivative_filter_tau_s) || c->derivative_filter_tau_s<0) return false;
    memset(p,0,sizeof(*p));
    if (!PI_Init(&p->pi,&c->pi)) return false;
    p->kd_s = c->kd_s;
    p->derivative_filter_tau_s = c->derivative_filter_tau_s;
    return true;
}
void PID_Reset(PIDController_t *p, float u, float measurement)
{
    if (!p) return;
    PI_Reset(&p->pi,u); p->filtered_derivative=0;
    p->previous_measurement=measurement; p->derivative_initialized=isfinite(measurement);
}
float PID_Update(PIDController_t *p, float reference, float measurement, float dt_s)
{
    if (!p || !isfinite(reference) || !isfinite(measurement) || !isfinite(dt_s) || dt_s <= 0.0f) return NAN;
    p->pi.config.dt_s = dt_s;
    float derivative=p->derivative_initialized ?
        -(measurement-p->previous_measurement)/p->pi.config.dt_s : 0;
    if (!isfinite(derivative)) return NAN;
    float alpha=Filter_LagWeight(p->pi.config.dt_s,p->derivative_filter_tau_s);
    p->filtered_derivative+=alpha*(derivative-p->filtered_derivative);
    p->previous_measurement=measurement; p->derivative_initialized=true;
    float pi=PI_Update(&p->pi,reference-measurement);
    float d=p->kd_s*p->filtered_derivative;
    if (!isfinite(pi+d)) return NAN;
    float u=fminf(fmaxf(pi+d,p->pi.config.output_min),p->pi.config.output_max);
    if (u!=pi+d) PI_TrackAppliedOutput(&p->pi,u-d);
    p->pi.last_output=u;
    return u;
}

void PID_MatchOutput(PIDController_t *pid, float output, float reference,
                     float measurement, float dt_s)
{
    PID_Reset(pid, output, measurement);
    pid->pi.integrator = output - (pid->pi.config.kp + pid->pi.config.ki_per_s * dt_s)
                                  * (reference - measurement);
}

void PID_TrackOutput(PIDController_t *pid, float applied)
{
    PI_TrackAppliedOutput(&pid->pi, applied);
}
