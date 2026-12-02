#include "foc.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bool FOC_Init(Foc_t *f,const FocConfig_t *c)
{
    if (!f || !c || !isfinite(c->modulation_limit) || c->modulation_limit<=0 || c->modulation_limit>1 ||
        !isfinite(c->voltage_limit_v) || c->voltage_limit_v<=0)
        return false;
    memset(f,0,sizeof(*f)); f->config=*c;
    return PI_Init(&f->id_pi,&c->id_pi) && PI_Init(&f->iq_pi,&c->iq_pi);
}
bool FOC_ConfigureCurrentPi(Foc_t *f,const PIConfig_t *d,const PIConfig_t *q,const CurrentTrimKnot *trim)
{
    if (!f || (!d && !q) || (d && !PI_ConfigValid(d)) || (q && !PI_ConfigValid(q))) return false;
    if (d) {
        f->config.id_pi=*d;
        PI_Init(&f->id_pi,&f->config.id_pi);
    }
    if (q) {
        f->config.iq_pi=*q;
        PI_Init(&f->iq_pi,&f->config.iq_pi);
    }
    f->config.current_trim=trim;
    return true;
}
void FOC_Reset(Foc_t *f)
{
    if(!f)return;
    PI_Reset(&f->id_pi,0);PI_Reset(&f->iq_pi,0);
    f->previous_omega_e=0.0f;f->speed_feedforward_initialized=false;
    PI_SetIntegralGain(&f->id_pi,f->config.id_pi.ki_per_s);
    PI_SetIntegralGain(&f->iq_pi,f->config.iq_pi.ki_per_s);
    f->trim_sum=f->trim_mean=(DQ_t){0};f->trim_samples=0;
}
static DQ_t speed_voltage(float omega_e,DQ_t current,float ld_h,float lq_h,float flux_wb)
{
    return (DQ_t){-omega_e*(lq_h*current.q),omega_e*(ld_h*current.d+flux_wb)};
}

void FOC_MatchVoltage(Foc_t *f,DQ_t voltage,DQ_t measured,DQ_t reference,
                      float omega_e,float ld_h,float lq_h,float flux_wb)
{
    FOC_Reset(f);
    const DQ_t ff=speed_voltage(omega_e,measured,ld_h,lq_h,flux_wb);
    const PIConfig_t d=f->id_pi.config,q=f->iq_pi.config;
    PI_Reset(&f->id_pi,voltage.d-ff.d-(d.kp+d.ki_per_s*d.dt_s)*(reference.d-measured.d));
    PI_Reset(&f->iq_pi,voltage.q-ff.q-(q.kp+q.ki_per_s*q.dt_s)*(reference.q-measured.q));
    f->previous_omega_e=omega_e;
    f->speed_feedforward_initialized=true;
}

void FOC_TrackOperatingCurrent(Foc_t *f,DQ_t current,float bus_v)
{
    const CurrentTrimKnot *map=f->config.current_trim;
    if(!map)return;
    f->trim_sum.d+=current.d;f->trim_sum.q+=current.q;
    if(++f->trim_samples<16u)return;
    /* Smooth the fundamental over about 10 ms. The current feedback used by
     * the PI remains the current ADC frame. */
    f->trim_mean.d+=0.10f*(f->trim_sum.d/16.0f-f->trim_mean.d);
    f->trim_mean.q+=0.10f*(f->trim_sum.q/16.0f-f->trim_mean.q);
    f->trim_sum=(DQ_t){0};f->trim_samples=0;
    float d2=f->trim_mean.d*f->trim_mean.d;
    float mag2=d2+f->trim_mean.q*f->trim_mean.q;
    float rd=0.0f,rq=0.0f;
    if(mag2>1.e-6f && mag2<map[FOC_TRIM_KNOTS-1].bias_a*map[FOC_TRIM_KNOTS-1].bias_a){
        const float mag=sqrtf(mag2);
        unsigned n=1u;
        while(n<FOC_TRIM_KNOTS-1 && mag>map[n].bias_a)++n;
        const CurrentTrimKnot *a=&map[n-1],*b=&map[n];
        float t=(mag-a->bias_a)/(b->bias_a-a->bias_a);
        float radial=a->parallel_ohm+t*(b->parallel_ohm-a->parallel_ohm);
        float transverse=a->normal_ohm+t*(b->normal_ohm-a->normal_ohm);
        rd=transverse+(radial-transverse)*d2/mag2;
        rq=radial+transverse-rd;
    }
    /* Return smoothly to winding gains within 0.5 V outside the bench range. */
    float taper=Math_Clamp(1.0f+2.0f*fminf(bus_v-f->config.trim_bus_min_v,
                                            f->config.trim_bus_max_v-bus_v),0.0f,1.0f);
    float wc=f->config.trim_bandwidth_rad_s*taper;
    PI_SetIntegralGain(&f->id_pi,f->config.id_pi.ki_per_s+wc*rd);
    PI_SetIntegralGain(&f->iq_pi,f->config.iq_pi.ki_per_s+wc*rq);
}
#ifdef BOARD_CCM_FOC
__attribute__((section(".foc_ccm_text"),noinline))
#elif defined(__arm__)
/* The G431 startup copies .RamFunc with .data before enabling PWM. */
__attribute__((section(".RamFunc.foc"),noinline))
#endif
bool FOC_Step(Foc_t *f,const FocInput_t *in,FocOutput_t *out)
{
    if (!out) return false;
    out->valid=false;
    out->park_tick=out->pi_tick=out->svpwm_tick=0;
    if (!f || !in || !isfinite(in->bus_voltage_v) || in->bus_voltage_v<=0.001f ||
        !isfinite(in->current_a.ia) || !isfinite(in->current_a.ib) || !isfinite(in->current_a.ic) ||
        !isfinite(in->id_reference_a) || !isfinite(in->iq_reference_a) || !isfinite(in->d_feedforward_v)) return false;
    float sc,cc,sv,cv;
    if(!Math_FastSinCos(in->theta_current_rad,&sc,&cc))return false;
    if(in->theta_voltage_rad==in->theta_current_rad){sv=sc;cv=cc;}
    else{
        const float advance=in->theta_voltage_rad-in->theta_current_rad;
        if(fabsf(advance)<=0.10f){
            const float square=advance*advance;
            const float sa=advance*(1.0f-square/6.0f),ca=1.0f-0.5f*square;
            sv=sc*ca+cc*sa;cv=cc*ca-sc*sa;
        }else if(!Math_FastSinCos(in->theta_voltage_rad,&sv,&cv))return false;
    }
    out->current_dq_a=Math_Park(Math_Clarke(in->current_a),sc,cc);
    if(in->ticks)out->park_tick=in->ticks();
    const float coupling_d=in->lq_h*out->current_dq_a.q;
    const float coupling_q=in->ld_h*out->current_dq_a.d+in->flux_wb;
    if(f->speed_feedforward_initialized && ((in->omega_e==0.0f)!=(f->previous_omega_e==0.0f))){
        /* Transfer the voltage between feedforward and the PI at the mode
         * boundary. Leave the response to ordinary changes in speed intact. */
        const float delta=in->omega_e-f->previous_omega_e;
        PI_ShiftIntegral(&f->id_pi, delta*coupling_d);
        PI_ShiftIntegral(&f->iq_pi, -delta*coupling_q);
    }
    f->previous_omega_e=in->omega_e;f->speed_feedforward_initialized=true;
    const DQ_t pi_voltage={PI_Update(&f->id_pi,in->id_reference_a-out->current_dq_a.d),
                          PI_Update(&f->iq_pi,in->iq_reference_a-out->current_dq_a.q)};
    if(in->ticks)out->pi_tick=in->ticks();
    const DQ_t ff={in->d_feedforward_v-in->omega_e*coupling_d,in->omega_e*coupling_q};
    const DQ_t requested={pi_voltage.d+ff.d,pi_voltage.q+ff.q};
    float limit=Voltage_PhasePeakLimit(in->bus_voltage_v,f->config.modulation_limit);
    if(limit>f->config.voltage_limit_v)limit=f->config.voltage_limit_v;
    /* Reserve space for the full observer excitation. Track the applied
     * fundamental in the PIs. The carrier voltage is not PI output. */
    if(in->excitation)limit-=in->excitation->reserve_v;
    DQ_t base;
    if (!(limit>0.0f) || !Math_LimitDQ(requested,limit,&base)) return false;
    out->requested_voltage_v=requested;
    out->applied_voltage_v=base;
    out->voltage_limited=fabsf(requested.d-base.d)>1e-6f || fabsf(requested.q-base.q)>1e-6f;
    /* Preserve the original PI output when the limiter leaves the sum intact. */
    if(base.d==requested.d)PI_AcceptOutput(&f->id_pi);
    else PI_TrackAppliedOutput(&f->id_pi,base.d-ff.d);
    if(base.q==requested.q)PI_AcceptOutput(&f->iq_pi);
    else PI_TrackAppliedOutput(&f->iq_pi,base.q-ff.q);
    out->applied_stationary_v=Math_InversePark(out->applied_voltage_v,sv,cv);
    AlphaBeta_t total=out->applied_stationary_v;
    if(in->excitation){
        total.alpha+=in->excitation->voltage_v.alpha;
        total.beta+=in->excitation->voltage_v.beta;
    }
    out->valid=SVPWM_Calculate(total,in->bus_voltage_v,
                               f->config.modulation_limit,&out->duty,&out->sector);
    if(in->ticks)out->svpwm_tick=in->ticks();
    return out->valid;
}

bool FOC_ApplyTuningConfig(Foc_t *f,const FocConfig_t *c)
{
    if(!f || !c || !PI_ConfigValid(&c->id_pi) || !PI_ConfigValid(&c->iq_pi) ||
       !(c->modulation_limit>0 && c->modulation_limit<=1) ||
       !isfinite(c->voltage_limit_v) || c->voltage_limit_v<=0)return false;
    f->config=*c;
    PI_ApplyValidatedConfig(&f->id_pi,&c->id_pi);
    PI_ApplyValidatedConfig(&f->iq_pi,&c->iq_pi);
    return true;
}
