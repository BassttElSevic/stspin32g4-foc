#include "hfi_flux_handoff.h"
#include <math.h>
volatile struct {unsigned updates,missed,accepted,first_tick;float emf,omega,flux,cos_error,angle;} rotating_hfi_shadow;
volatile struct {uint32_t tick;float omega,emf,flux,cos_error;} rotating_hfi_handoff;
void CarrierFlux_ResetTrace(void)
{
    rotating_hfi_shadow=(typeof(rotating_hfi_shadow)){0};
    rotating_hfi_handoff=(typeof(rotating_hfi_handoff)){0};
}
bool CarrierFlux_Qualify(CarrierFluxEvidence_t *s,const HsoConfig_t *cfg,const HsoInput_t *in,
                         const HsoResult_t *h,unsigned gap,float min_speed,float min_emf,unsigned count)
{
    if(gap>1u){rotating_hfi_shadow.missed+=gap-1u;s->streak=0;}
    if(!h->valid){s->streak=0;return false;}
    ++rotating_hfi_shadow.updates;
    float dt=cfg->dt_s*gap,k=dt/(.0025f+dt),l=cfg->inductance_h/dt;
    AlphaBeta_t i=in->current_a,v=in->voltage_v;
    s->emf.alpha+=k*(v.alpha-cfg->resistance_ohm*i.alpha-l*(i.alpha-s->prior_i.alpha)-s->emf.alpha);
    s->emf.beta+=k*(v.beta-cfg->resistance_ohm*i.beta-l*(i.beta-s->prior_i.beta)-s->emf.beta);
    s->prior_i=i;
    float amp=hypotf(s->emf.alpha,s->emf.beta),speed=fabsf(h->speed_rad_s),sn,cs;
    Math_FastSinCos(h->angle_rad-atanf(h->speed_rad_s*.0025f),&sn,&cs);
    float cosine=copysignf(1.0f,h->speed_rad_s)*(-sn*s->emf.alpha+cs*s->emf.beta)/fmaxf(.001f,amp);
    float expected=speed*cfg->phase_flux_wb;
    rotating_hfi_shadow.emf=amp;rotating_hfi_shadow.omega=h->speed_rad_s;
    rotating_hfi_shadow.flux=h->flux_wb;rotating_hfi_shadow.cos_error=cosine;rotating_hfi_shadow.angle=h->angle_rad;
    if(!s->accepted){
        if(amp>=min_emf && cosine>.75f && amp>.50f*expected && amp<1.80f*expected &&
           h->flux_wb>.50f*cfg->phase_flux_wb && h->flux_wb<1.60f*cfg->phase_flux_wb &&
           speed>=min_speed && gap==1u)++s->streak;
        else s->streak=0;
        if(s->streak>=count){
            s->accepted=true;rotating_hfi_shadow.accepted=1;rotating_hfi_shadow.first_tick=in->voltage_tick;
            rotating_hfi_handoff=(typeof(rotating_hfi_handoff)){in->voltage_tick,h->speed_rad_s,amp,h->flux_wb,cosine};
        }
    }
    return s->accepted;
}
