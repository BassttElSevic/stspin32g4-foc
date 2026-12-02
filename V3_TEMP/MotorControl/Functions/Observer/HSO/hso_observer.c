#include "hso_observer.h"
#include "hso.h"
#include "impedcorr.h"
#include <math.h>
#define TWO_PI 6.28318530718f

typedef struct {
 AlphaBeta_t dc_sum,rotating_sum,first_mean;
 uint32_t period_ticks,elapsed_ticks,last_tick;
 bool second_cycle,complete,settling;
} HsoIfZero_t;
static struct {
    _Alignas(8) HSO_Obj storage;
    _Alignas(8) IMPEDCORR_Obj correction;
    HSO_Handle hso;
    IMPEDCORR_Handle impedance;
    float current_inverse,voltage_inverse,speed_scale,speed_inverse,voltage_scale;
    HsoConfig_t config;
    HsoIfZero_t cycle;
    AlphaBeta_t residual;
    unsigned alignment_samples;
    bool running;
} instance;

bool HsoObserver_Init(const HsoConfig_t *c)
{
    if (!c || instance.running || !c->tick_hz || !(c->dt_s>0) ||
        !(c->terminal_tau_s>0) || !(c->speed_lp_hz>0 && c->speed_lp_hz*c->dt_s<0.25f) ||
        !(c->resistance_ohm>0 && c->phase_flux_wb>0 && c->inductance_h>0)) return false;
    float current_scale=c->maximum_current_a;
    float voltage_scale=c->maximum_voltage_v;
    float frequency_scale=fmaxf(1000.0f,c->maximum_electrical_speed_rad_s/TWO_PI);
    if (!(current_scale>0.0f && voltage_scale>0.0f && frequency_scale*c->dt_s<0.5f))
        return false;

    instance.hso=HSO_init(&instance.storage,sizeof(instance.storage));
    instance.impedance=IMPEDCORR_init(&instance.correction,sizeof(instance.correction));
    if (!instance.hso || !instance.impedance) return false;
    const float speed_pole_rps=TWO_PI*c->speed_lp_hz;
    HSO_Params settings={
        .Flux_Wb=c->phase_flux_wb, .CrossOver_Hz=20.0f,
        .isrTime_s=c->dt_s, .FullScaleVoltage_V=voltage_scale,
        .FullScaleFreq_Hz=frequency_scale, .speedPole_rps=speed_pole_rps,
        .flag_FilterAdaptive=true, .Filter_adapt_fmin_Hz=10.0f,
        .Filter_adapt_fmax_Hz=500.0f, .CheckDirBW_Hz=0.5f
    };
    const IMPEDCORR_Params model={
        .voltageFilterPole_rps=1.0f/c->terminal_tau_s, .cycleFreq_Hz=1.0f/c->dt_s,
        .fullScaleFreq_Hz=frequency_scale, .KsampleDelay=0.0f,
        .fullScaleCurrent_A=current_scale, .fullScaleVoltage_V=voltage_scale
    };
    HSO_setParams(instance.hso,&settings);
    HSO_setMinCrossOver_Hz(instance.hso,1.5f);
    HSO_setLPfiltcompPole_rps(instance.hso,speed_pole_rps);
    HSO_setFlag_TrackAngle(instance.hso,true);
    HSO_setFlag_EnableOffsetUpdate(instance.hso,true);
    IMPEDCORR_setParams(instance.impedance,&model);
    IMPEDCORR_setRs_si(instance.impedance,c->resistance_ohm);
    IMPEDCORR_setLs_si(instance.impedance,c->inductance_h);
    instance.current_inverse=1.0f/current_scale;
    instance.voltage_inverse=1.0f/voltage_scale;
    instance.voltage_scale=voltage_scale;
    instance.speed_scale=TWO_PI*frequency_scale;
    instance.speed_inverse=1.0f/instance.speed_scale;
    instance.config=*c;
    instance.cycle=(HsoIfZero_t){0};
    instance.residual=(AlphaBeta_t){0};
    instance.alignment_samples=0;
    instance.running=true;
    return true;
}
__attribute__((optimize("Os"),noinline)) void HsoObserver_SeedAngle(float angle_rad)
{
    if(!instance.running)return;
    float turns=angle_rad/TWO_PI;
    turns-=floorf(turns);
    HSO_setFlag_TrackAngle(instance.hso,false);
    HSO_setAngle_pu(instance.hso,FIXP30(turns));
    HSO_adjustAngle_pu(instance.hso,0);
    HSO_setFlag_TrackAngle(instance.hso,true);
}

void HsoObserver_Stop(void)
{
    instance.running=false;
}

void HsoObserver_AlignmentSample(AlphaBeta_t v,AlphaBeta_t i)
{
    if(instance.alignment_samples>=UINT16_MAX)return;
    const float weight=1.0f/++instance.alignment_samples;
    float rs=instance.config.resistance_ohm;
    instance.residual.alpha+=weight*(v.alpha-rs*i.alpha-instance.residual.alpha);
    instance.residual.beta+=weight*(v.beta-rs*i.beta-instance.residual.beta);
}

bool HsoObserver_AlignmentReady(void)
{
    return instance.alignment_samples>=50 && fabsf(instance.residual.alpha)<=0.080f &&
           fabsf(instance.residual.beta)<=0.080f;
}

bool HsoObserver_PlateauSample(const HsoInput_t *input)
{
 HsoIfZero_t *z=&instance.cycle;
 if(z->complete || !instance.running || !input || !(fabsf(input->model_omega_e)>0.0f))return z->complete;
 const uint32_t tick=input->voltage_tick;
 const AlphaBeta_t u=input->voltage_v,i=input->current_a;
  if(z->settling){
   /* first_mean is the accepted two-period residual, dc_sum is the old offset. */
   const float mix=Math_Clamp((float)(tick-z->last_tick)/(0.020f*instance.config.tick_hz),0.0f,1.0f);
   instance.residual.alpha=z->dc_sum.alpha+mix*(z->first_mean.alpha-z->dc_sum.alpha);
   instance.residual.beta=z->dc_sum.beta+mix*(z->first_mean.beta-z->dc_sum.beta);
   if(mix>=1.0f){
    z->settling=false;z->complete=true;
   }
   return z->complete;
  }
 const float omega=fabsf(input->model_omega_e);
 if(!z->period_ticks){
  const float period=TWO_PI*instance.config.tick_hz/omega+0.5f;
  if(!(period>=1.0f && period<4294967296.0f))return z->complete;
  z->period_ticks=(uint32_t)period;
  z->last_tick=tick;
  return z->complete;
 }
 uint32_t weight=tick-z->last_tick;
 /* A 2 kHz terminal-voltage average is sufficient for this low-speed check. */
 if(weight<instance.config.tick_hz/2000u)return z->complete;
 z->last_tick=tick;
 if(weight>instance.config.tick_hz/1000u){*z=(HsoIfZero_t){0};return z->complete;}
 const uint32_t remaining=z->period_ticks-z->elapsed_ticks;
 if(weight>remaining){
  z->last_tick-=weight-remaining;
  weight=remaining;
 }
 const float phase=copysignf(TWO_PI,input->model_omega_e)*(z->elapsed_ticks+0.5f*weight)/z->period_ticks;
 float sn,cs;
 if(!Math_FastSinCos(phase,&sn,&cs))return z->complete;
 const float r=instance.config.resistance_ohm;
 const AlphaBeta_t e={u.alpha-r*i.alpha,u.beta-r*i.beta};
 const DQ_t rotating=Math_Park(e,sn,cs);
 z->dc_sum.alpha+=weight*e.alpha;
 z->dc_sum.beta+=weight*e.beta;
 z->rotating_sum.alpha+=weight*rotating.d;
 z->rotating_sum.beta+=weight*rotating.q;
 z->elapsed_ticks+=weight;
 if(z->elapsed_ticks!=z->period_ticks)return z->complete;

 const float inv=1.0f/z->period_ticks;
 const AlphaBeta_t mean={inv*z->dc_sum.alpha,inv*z->dc_sum.beta};
 const float fundamental=hypotf(z->rotating_sum.alpha,z->rotating_sum.beta)*inv;
 const float nominal=omega*instance.config.phase_flux_wb;
 if(!(fundamental>=0.55f*nominal && fundamental<=1.55f*nominal) ||
    fmaxf(fabsf(mean.alpha),fabsf(mean.beta))>0.08f){
  *z=(HsoIfZero_t){0};
  return z->complete;
 }
 /* Compare adjacent electrical periods, keeping the newest valid reference while settling. */
 if(!z->second_cycle || hypotf(mean.alpha-z->first_mean.alpha,mean.beta-z->first_mean.beta)>0.008f){
  z->first_mean=mean;
  z->dc_sum=z->rotating_sum=(AlphaBeta_t){0};
  z->elapsed_ticks=0;z->second_cycle=true;
  return z->complete;
 }
 const AlphaBeta_t corrected={0.5f*(mean.alpha+z->first_mean.alpha),
                              0.5f*(mean.beta+z->first_mean.beta)};
  z->dc_sum=instance.residual;
  z->first_mean=corrected;
  z->last_tick=tick;
  z->settling=true;
 return z->complete;
}

bool HsoObserver_Step(const HsoInput_t *input,HsoResult_t *out)
{
    if (!out) return false;
    *out=(HsoResult_t){0};
    if (!instance.running || !input) return false;
    float ia=input->current_a.alpha*instance.current_inverse;
    float ib=input->current_a.beta*instance.current_inverse;
    float ua=(input->voltage_v.alpha-instance.residual.alpha)*instance.voltage_inverse;
    float ub=(input->voltage_v.beta-instance.residual.beta)*instance.voltage_inverse;
    float speed=input->model_omega_e*instance.speed_inverse;
    if (!(fabsf(ia)<1 && fabsf(ib)<1 && fabsf(ua)<1 && fabsf(ub)<1 && fabsf(speed)<1)) return false;
    Currents_Iab_t i={.A=FIXP30(ia),.B=FIXP30(ib)};
    Voltages_Uab_t u={.A=FIXP30(ua),.B=FIXP30(ub)};
    Voltages_Uab_t emf=IMPEDCORR_run(instance.impedance,&i,&u,FIXP30(speed));
    HSO_run(instance.hso,&emf,0);
    *out=(HsoResult_t){.angle_rad=TWO_PI*FIXP30_toF(HSO_getAngle_pu(instance.hso)),
        .speed_rad_s=instance.speed_scale*FIXP30_toF(HSO_getSpeedLP_pu(instance.hso)),
        .flux_wb=FIXP30_toF(HSO_getFluxAmpl_Wb(instance.hso)),.measurement_tick=input->voltage_tick,.valid=true};
    return true;
}
