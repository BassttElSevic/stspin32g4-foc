#include "hfi_startup.h"
#include <math.h>

bool HfiStartup_ConfigValid(const HfiStartupConfig *config)
{
    if (!config || !isfinite(config->timeout_s) ||
        !(config->initial_a >= 0.0f && config->limit_a >= config->initial_a &&
          config->hold_s >= 0.0f && config->ramp_a_per_s > 0.0f &&
          isfinite(config->ramp_a_per_s) && config->limit_a > 0.0f &&
          config->limit_hold_s >= config->confirmation_s && config->confirmation_s > 0.0f))
        return false;

    const float ramp_s = (config->limit_a - config->initial_a) / config->ramp_a_per_s;
    return config->hold_s + ramp_s + config->limit_hold_s < config->timeout_s;
}

HfiStartupStatus HfiStartup_Step(HfiStartup *state, const HfiStartupConfig *config,
                                float age_s, float dt_s, bool angle_valid, bool moving)
{
    state->motion_s = angle_valid && moving ? state->motion_s + dt_s : 0.0f;
    if (state->motion_s >= config->confirmation_s) return HFI_START_MOVING;
    if (age_s >= config->timeout_s || state->at_limit_s >= config->limit_hold_s)
        return HFI_START_TIMEOUT;

    if (angle_valid && !moving) {
        const float current_a = age_s < config->hold_s
            ? config->initial_a
            : fmaxf(config->initial_a, state->current_a + config->ramp_a_per_s * dt_s);
        state->current_a = fminf(current_a, config->limit_a);
    }
    if (state->current_a >= config->limit_a) state->at_limit_s += dt_s;
    return HFI_STARTING;
}

bool HfiStartup_EmfAgrees(AlphaBeta_t emf, float angle_rad, float direction, float minimum_v)
{
    float sn, cs;
    if (!Math_FastSinCos(angle_rad, &sn, &cs)) return false;
    const float d = emf.alpha * cs + emf.beta * sn;
    const float q = direction * (emf.beta * cs - emf.alpha * sn);
    return q >= minimum_v && q > fabsf(d);
}

bool HfiStartup_SampleEmf(HfiEmfSampler *s,const float v[3],bool valid,AlphaBeta_t i,
                          uint32_t tick,uint32_t hz,float rs)
{
    unsigned n=s->phase;
    s->phase=(n==47u)?0u:(uint8_t)(n+1u);
    if(n==0u){s->sum_i=(AlphaBeta_t){0};s->sum_v=(AlphaBeta_t){0};s->valid=0;}
    if(n>=16u)return false;
    if(valid){
        s->sum_v.alpha+=(2*v[0]-v[1]-v[2])/3;
        s->sum_v.beta+=(v[1]-v[2])*.577350269f;
        s->sum_i.alpha+=i.alpha;s->sum_i.beta+=i.beta;++s->valid;
    }
    if(n!=15u || s->valid!=16u)return false;
    i=(AlphaBeta_t){s->sum_i.alpha/16,s->sum_i.beta/16};
    float dt=(uint32_t)(tick-s->prior_tick)/(float)hz;
    bool available=s->prior_tick && dt>.001f && dt<.010f;
    if(available){
        /* Effective winding inductance of the original carrier-balanced witness. */
        float l_over_dt=24e-6f/dt;
        s->last_v=(AlphaBeta_t){s->sum_v.alpha/16-rs*i.alpha-l_over_dt*(i.alpha-s->prior_i.alpha),
                               s->sum_v.beta/16-rs*i.beta-l_over_dt*(i.beta-s->prior_i.beta)};
        s->sample_tick=tick;
    }
    s->prior_i=i;s->prior_tick=tick;
    return available;
}
