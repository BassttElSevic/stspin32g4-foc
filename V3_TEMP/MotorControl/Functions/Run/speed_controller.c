#include "speed_controller.h"
#include <math.h>

bool SpeedController_Init(SpeedController_t *s,const SpeedControllerConfig_t *c)
{
    if (!s || !c || (c->ramp_feedforward && !(c->input_gain_rad_s2_per_a>0))) return false;
    *s=(SpeedController_t){.config=*c,.entering=true};
    switch (c->type) {
    case SPEED_CTRL_PID: return PID_Init(&s->state.pid,&c->pid);
    case SPEED_CTRL_SMC: return SlidingSpeed_ConfigValid(&c->smc);
    case SPEED_CTRL_LADRC:
        return isfinite(c->ladrc_bandwidth_hz) && c->ladrc_bandwidth_hz>0 &&
            c->eso_bandwidth_hz >= 0.5f && c->eso_bandwidth_hz <= 30.0f &&
            c->input_gain_rad_s2_per_a >= 1.0f && c->input_gain_rad_s2_per_a <= 20000.0f &&
            ESO_Init(&s->state.eso,c->eso_bandwidth_hz,c->input_gain_rad_s2_per_a);
    default: return false;
    }
}

bool SpeedController_Reconfigure(SpeedController_t *s,const SpeedControllerConfig_t *c)
{
    SpeedController_t candidate;
    if (!s || !SpeedController_Init(&candidate,c)) return false;
    *s=candidate;
    return true;
}

ESO_t SpeedController_ReadEso(const SpeedController_t *s)
{
    return s && s->config.type==SPEED_CTRL_LADRC ? s->state.eso : (ESO_t){0};
}

void SpeedController_Reset(SpeedController_t *s,float iq)
{
    s->last_applied_iq_a=iq;
    s->entering=true;
    switch(s->config.type) {
    case SPEED_CTRL_PID: PID_Reset(&s->state.pid,iq,NAN); break;
    case SPEED_CTRL_SMC: SlidingSpeed_Reset(&s->state.smc); break;
    case SPEED_CTRL_LADRC: ESO_Reset(&s->state.eso); break;
    }
}

float SpeedController_Step(SpeedController_t *s,float ref,float speed,float iq,float dt)
{
    if (!s || !isfinite(ref) || !isfinite(speed) || !isfinite(iq) || !(dt>0) || !isfinite(dt)) return NAN;
    bool entering=s->entering;
    s->entering=false;
    switch (s->config.type) {
    case SPEED_CTRL_PID: {
        PIDController_t *p=&s->state.pid;
        if (entering) PID_MatchOutput(p, s->last_applied_iq_a, ref, speed, dt);
        return PID_Update(p, ref, speed, dt);
    }
    case SPEED_CTRL_SMC: {
        float request=SlidingSpeed_Update(&s->state.smc,&s->config.smc,ref,speed,dt);
        return entering?SlidingSpeed_MatchOutput(&s->state.smc,s->last_applied_iq_a):request;
    }
    case SPEED_CTRL_LADRC: {
        ESO_t *eso = &s->state.eso;
        if (dt > 0.0041f) {
            ESO_Reset(eso);
            return NAN;
        }
        if (!ESO_Update(eso, speed, iq, dt)) return NAN;
        if (entering) LADRC_MatchOutput(eso, ref, s->config.ladrc_bandwidth_hz, s->last_applied_iq_a);
        return LADRC_Output(eso, ref, s->config.ladrc_bandwidth_hz);
    }
    default: return NAN;
    }
}

void SpeedController_TrackAppliedOutput(SpeedController_t *s,float iq)
{
    if (!s || !isfinite(iq)) return;
    s->last_applied_iq_a=iq;
    if (s->config.type==SPEED_CTRL_PID) PID_TrackOutput(&s->state.pid,iq);
    if (s->config.type==SPEED_CTRL_SMC) SlidingSpeed_Track(&s->state.smc,iq);
}

void SpeedController_MatchOutput(SpeedController_t *s,float applied_iq_a)
{
    SpeedController_Reset(s,applied_iq_a);
}
