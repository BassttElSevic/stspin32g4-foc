#include "start_hfi.h"
#include "hfi_d_axis.h"
#include "hfi_bias_probe.h"
#include "motor_modules.h"
#include "hfi_startup.h"
#include "hfi_flux_handoff.h"
#ifdef HFI_FW_TRIAL
#include "hfi_trial_config.h"
#endif
static HfiBiasProbe rotating_hfi_bias;
volatile HfiBiasResult rotating_hfi_pole[2];
volatile float rotating_hfi_decision[3];
volatile struct {unsigned tick;float axis_offset,real,imag;} rotating_hfi_bias_reference;
static const HfiBiasCalibration pole_fit=RHFI_POLE_FIT;
#include <math.h>

/* IRQ producer and PendSV consumer. A publication counter validates the whole read. */
typedef struct {
    TerminalInput_t terminal;
    uint32_t tick, sequence;
    float seed_angle,bus_v;
    bool torque;
} CarrierWindow_t;
static struct {
    CarrierWindow_t slot[2];
    unsigned written, consumed, gap;
    float model_omega_e;
    bool seeded;
    CarrierFluxEvidence_t evidence;
} auxiliary;
static void publish_aux(TerminalInput_t terminal,float angle,bool torque,uint32_t tick,uint32_t frame,float bus_v)
{
    unsigned next=auxiliary.written+1u;
    auxiliary.slot[next&1u]=(CarrierWindow_t){.terminal=terminal,.tick=tick,.sequence=frame,.seed_angle=angle,.bus_v=bus_v,.torque=torque};
    __atomic_store_n(&auxiliary.written,next,__ATOMIC_RELEASE);
}
static bool aux_pending(void)
{
    return __atomic_load_n(&auxiliary.written,__ATOMIC_ACQUIRE)!=auxiliary.consumed;
}
static bool read_aux(ObserverInput_t *out)
{
    unsigned n=__atomic_load_n(&auxiliary.written,__ATOMIC_ACQUIRE);
    if(n==auxiliary.consumed)return false;
    const CarrierWindow_t sample=auxiliary.slot[n&1u];
    if(__atomic_load_n(&auxiliary.written,__ATOMIC_ACQUIRE)!=n)return false;
    *out=(ObserverInput_t){.valid_mask=INPUT_PHASE|INPUT_AUX|INPUT_BUS,.terminal=sample.terminal,.bus_voltage_v=sample.bus_v,
        .measurement_tick=sample.tick,.source_sequence=sample.sequence,.seed_angle_rad=sample.seed_angle,
        .align=!sample.torque,.update_zero=!sample.torque,.startup_qualifies=sample.torque};
    out->terminal.model_omega_e=auxiliary.model_omega_e;
    if(sample.torque && !auxiliary.seeded){
        out->seed=true;
        auxiliary.evidence.prior_i=sample.terminal.current_a;
        auxiliary.seeded=true;
    }
    auxiliary.gap=n-auxiliary.consumed;
    auxiliary.consumed=n;
    return true;
}
static bool accept_estimate(const StartupInput_t *view,const ObserverInput_t *in,const RotorEstimate_t *candidate)
{
    const MotorControlConfig_t *c=view->config;
    const HsoResult_t raw={.angle_rad=candidate->electrical_angle_rad,
        .speed_rad_s=candidate->mechanical_speed_rad_s*c->motor.pole_pairs,
        .flux_wb=candidate->flux_wb,.valid=candidate->valid};
    if(raw.valid)auxiliary.model_omega_e=raw.speed_rad_s;
    return CarrierFlux_Qualify(&auxiliary.evidence,&c->hso,&in->terminal,&raw,auxiliary.gap,
        c->startup.revup_ceiling_rad_s*c->motor.pole_pairs,RHFI_SPEED_HSO_MIN_EMF_V,20);
}
typedef enum { AXIS_SCAN, POLE_TEST, COMMUTATE, FIXTURE_PULSE, BIAS_BUILD } HfiStage;
static struct {
    Foc_t foc;
    HfiTracking_t *tracking;
    HfiStage stage;
    PhaseCurrent_t sum;
    DQ_t measured, reference;
    AlphaBeta_t base;
    Phasor sum_axis;
    float theta, dt, axis;
    unsigned windows, valid;
    bool external_reference, start_angle_valid,retain_excitation;
    HfiStartup startup;
    HfiEmfSampler emf;
    unsigned retries;
    float start_direction;
    unsigned start_emf_window;
    float initial_angle;
} h;
static HfiFixtureInput_t next_fixture;
#ifdef HFI_FW_TRIAL
static bool fw_active;
static struct {
    DQ_t applied_reference;
    float electrical_to_rpm;
    float handoff_rpm;
    uint32_t last_tick,last_latch;
    bool observe_motion;
    uint8_t rolling_voltage_valid;
} fw;
static const HfiStartupConfig fw_start_config={
    .initial_a=0.0f,.ramp_a_per_s=RHFI_ADAPT_RAMP_A_PER_S,.limit_a=FW_TRIAL_START_IQ_LIMIT_A,
    .limit_hold_s=0.22f,.timeout_s=FW_TRIAL_HANDOFF_TIMEOUT_S,.confirmation_s=RHFI_ADAPT_CONFIRM_S
};

#endif
volatile RotatingHfiRecord rotating_hfi_record;
volatile struct { unsigned samples; struct {float contrast,cross,omega;} row[40]; } rotating_hfi_tensor;
volatile struct {
    unsigned samples,ready;
    float preflip,positive_gain,negative_gain,positive_id,negative_id;
    struct {unsigned tick;float angle,omega,id,iq,ripple,contrast;} rows[RHFI_TRACE_ROWS];
} rotating_hfi_dtrace;
volatile struct {
    float absolute_a;
    unsigned tick,stage;
    PhaseCurrent_t current;
    DQ_t measured,reference;
    AlphaBeta_t base;
    float drive;
} rotating_hfi_peak;
void StartHfi_SetFixture(HfiFixtureInput_t fixture){next_fixture=fixture;}
bool StartHfi_ReadFixture(HfiFixtureFeedback_t *sample)
{
    if(!h.external_reference || h.stage!=COMMUTATE)return false;
    *sample=(HfiFixtureFeedback_t){.reference_a=h.reference,.angle_rad=h.tracking->track.angle,
        .initial_angle_rad=h.initial_angle,.speed_e_rad_s=h.tracking->track.omega,
        .window_period_s=4.0f*h.dt,.windows=h.windows,.motion_window=h.start_emf_window,
        .angle_valid=h.start_angle_valid};
    return true;
}
void StartHfi_SetFixtureReference(DQ_t reference_a){h.reference=reference_a;}
static void observe_start_emf(AlphaBeta_t emf,float angle_rad)
{
    if(h.stage!=COMMUTATE)return;
    h.start_emf_window=HfiStartup_EmfAgrees(emf,angle_rad,h.start_direction,RHFI_ADAPT_MIN_EMF_V)
        ? h.windows : 0u;
}
bool StartHfi_ReadEmf(uint32_t tick, AlphaBeta_t *emf)
{
    if(!emf || !h.emf.prior_tick || tick!=h.emf.sample_tick)return false;
    *emf=h.emf.last_v;
    return true;
}
static MotorPhase_t startup_phase(void){return h.stage==COMMUTATE?MC_REVUP:MC_ALIGN;}
static MotorStatus_t start_core(const StartupInput_t *m)
{
    HfiFixtureInput_t fixture=next_fixture;
    next_fixture=(HfiFixtureInput_t){0};
    float goal=m->command->mode==MOTOR_SPEED?m->command->speed_rad_s:m->command->iq_a;
    h=(typeof(h)){.dt=m->config->current_period_s,.tracking=HfiTracking_Instance(),
        .external_reference=fixture.external_reference,.retain_excitation=m->handover->retain_excitation,
        .start_direction=copysignf(1.0f,goal)};
    HfiTracking_Reset(h.tracking,0.8f);
#ifdef HFI_FW_TRIAL
    fw_active=!h.external_reference && !fixture.pulse;
    if (fw_active) {
        fw=(typeof(fw)){.electrical_to_rpm=9.549296586f/m->config->motor.pole_pairs,
            .handoff_rpm=9.549296586f*m->config->startup.revup_ceiling_rad_s};
        if(m->config->observer_stride!=2u || !HfiStartup_ConfigValid(&fw_start_config))
            return MC_BAD_CONFIG;
    }
#endif
    HfiBias_Reset(&rotating_hfi_bias);
    if(fixture.pulse){h.stage=FIXTURE_PULSE;h.theta=fixture.pulse_angle_rad;}
    rotating_hfi_record=(RotatingHfiRecord){.period_s=h.dt,.probe_v=h.tracking->drive};
    rotating_hfi_dtrace=(typeof(rotating_hfi_dtrace)){0};
    rotating_hfi_peak=(typeof(rotating_hfi_peak)){0};
    rotating_hfi_tensor.samples=0;
    rotating_hfi_bias_reference=(typeof(rotating_hfi_bias_reference)){0};
    FocConfig_t cfg=m->config->foc;
    cfg.current_trim=NULL;
    if(!Controller_DesignCurrentPI(m->config->motor.resistance_ohm,m->config->motor.ld_h,250,4*h.dt,2,&cfg.id_pi) ||
       !Controller_DesignCurrentPI(m->config->motor.resistance_ohm,m->config->motor.lq_h,250,4*h.dt,2,&cfg.iq_pi) ||
       !FOC_Init(&h.foc,&cfg))return MC_BAD_CONFIG;
    auxiliary=(typeof(auxiliary)){0};
    CarrierFlux_ResetTrace();
    return MC_OK;
}

static bool fresh_estimate(const StartupInput_t *in,uint32_t tick)
{
    return in->estimate->valid && tick-in->estimate->measurement_tick<in->config->tick_hz/500u;
}

#ifdef HFI_FW_TRIAL
static MotorStatus_t hfi_launch_medium(float dt)
{
    const float period_s=4.0f*h.dt;
    const unsigned windows=h.windows,emf_window=h.start_emf_window;
    const float age_s=period_s*windows;
    if(h.retain_excitation)
        return age_s>=FW_TRIAL_HANDOFF_TIMEOUT_S?MC_OBSERVER_NOT_CONVERGED:MC_OK;
    const float rpm=h.start_direction*h.tracking->track.omega*fw.electrical_to_rpm;
    const bool motion=rpm>=RHFI_ADAPT_MIN_RPM && emf_window &&
        period_s*(windows-emf_window)<=RHFI_ADAPT_EMF_MAX_AGE_S;
    const HfiStartupStatus result=HfiStartup_Step(&h.startup,&fw_start_config,age_s,dt,
        h.start_angle_valid,motion && rpm>=fw.handoff_rpm);
    if(h.start_angle_valid && motion)fw.observe_motion=true;
    if(result==HFI_START_TIMEOUT || age_s>=FW_TRIAL_HANDOFF_TIMEOUT_S)
        return MC_OBSERVER_NOT_CONVERGED;
    h.reference=(DQ_t){RHFI_TRACK_BIAS_A,h.start_direction*h.startup.current_a};
    return MC_OK;
}
#endif

static MotorStatus_t medium_core(float dt)
{
#ifdef HFI_FW_TRIAL
    if(h.stage==COMMUTATE && fw_active)return hfi_launch_medium(dt);
#else
    (void)dt;
#endif
    return MC_OK;
}
/* A rejected acquisition repeats the scan once at zero torque. Continue the
 * physical carrier counter so the next ADC aperture keeps its original slot. */
static MotorStatus_t retry_acquisition(void)
{
    if(h.retries>=RHFI_ACQUIRE_RETRIES)return MC_OBSERVER_NOT_CONVERGED;
    ++h.retries;
    h.stage=AXIS_SCAN;h.windows=0;h.valid=0;h.sum_axis=(Phasor){0};
    h.tracking->track=(HfiCarrierTrack){0};h.reference=(DQ_t){0};h.base=(AlphaBeta_t){0};
    h.theta=0;rotating_hfi_record.sweeps=0;rotating_hfi_record.polarized=0;
    HfiBias_Reset(&rotating_hfi_bias);
    FOC_Reset(&h.foc);
    return MC_OK;
}
static MotorStatus_t observe(const StartupInput_t *m,HfiCarrierResult s,unsigned tick)
{
    const float period=4*h.dt;
    ++h.windows;
    if(h.stage!=POLE_TEST && s.ripple_peak_a>0.15f){
        HfiTracking_AdjustDrive(h.tracking,s.ripple_peak_a);
        rotating_hfi_record.probe_v=h.tracking->drive;
    }
    if(h.stage==AXIS_SCAN){
        if(s.valid){
            h.sum_axis.real+=s.contrast.real;h.sum_axis.imag+=s.contrast.imag;++h.valid;
        }
        if(h.windows%16u==0){
            unsigned n=rotating_hfi_record.sweeps++;
            float phase=0.5f*Math_Phase(&m->config->foc.math,h.sum_axis.imag,h.sum_axis.real);
            float contrast=hypotf(h.sum_axis.imag,h.sum_axis.real)/fmaxf(h.valid,1);
            if(n<RHFI_ACQUIRE_SWEEPS)rotating_hfi_record.row[n]=(RotatingHfiRow){
                .tick=tick,.axis=phase,.first=s.ripple_peak_a,.second=contrast,.low_uH=s.mean_inverse_h>0?1e6f/s.mean_inverse_h:0};
            if(n+1==RHFI_ACQUIRE_SWEEPS){
                if(h.valid<h.windows/2 || contrast<0.025f)return retry_acquisition();
                h.theta=h.axis=phase;h.tracking->track.angle=phase;
                h.tracking->track.mean=(Phasor){h.sum_axis.real/h.valid,h.sum_axis.imag/h.valid};
                rotating_hfi_dtrace.preflip=phase;h.stage=POLE_TEST;h.windows=0;
                HfiBias_SetAxis(&rotating_hfi_bias,phase,RHFI_POLARITY_A);
            }
        }
    }else if(h.stage==POLE_TEST){
        AlphaBeta_t mean=Math_Clarke(HfiDAxis_Average(h.sum));
        if(HfiBias_Step(&rotating_hfi_bias,s,mean,&h.reference.d)){
            const HfiBiasResult first=rotating_hfi_pole[0],second=rotating_hfi_pole[1];
            if(first.paired<3 || second.paired<3)return retry_acquisition();
            Phasor last=rotating_hfi_bias.neutral[4];
            float end_axis=.5f*Math_Phase(&m->config->foc.math,last.imag,last.real);
            h.theta=h.axis+remainderf(end_axis-h.axis,3.141592654f);
            float score=HfiBias_Score(&rotating_hfi_bias,&first,&second,&pole_fit);
            if(score<0)h.theta+=3.141592654f;
            rotating_hfi_decision[0]=h.theta;rotating_hfi_decision[1]=score;rotating_hfi_decision[2]=h.axis;
            h.theta=Math_WrapNearbyRadians(h.theta);h.tracking->track.angle=h.theta;
            h.initial_angle=h.theta;
            h.tracking->track.mean=(Phasor){last.real/12,last.imag/12};h.tracking->track.omega=0;
            h.windows=0;h.stage=COMMUTATE;h.reference=(DQ_t){0};
            float startup_bias=h.external_reference?m->command->id_a:0.0f;
#ifdef HFI_FW_TRIAL
            if(fw_active)startup_bias=RHFI_TRACK_BIAS_A;
#endif
            if(startup_bias>0.0f){
                h.stage=BIAS_BUILD;h.reference.d=startup_bias;
                h.sum_axis=(Phasor){0};h.valid=0;
            }
            rotating_hfi_dtrace.ready=rotating_hfi_record.polarized=1;
            rotating_hfi_dtrace.positive_gain=first.gd;rotating_hfi_dtrace.negative_gain=second.gd;
            rotating_hfi_dtrace.positive_id=.5f*(first.positive_a+second.positive_a);
            rotating_hfi_dtrace.negative_id=.5f*(first.negative_a+second.negative_a);
        }
    }else if(h.stage==BIAS_BUILD){
        if(s.valid && period*h.windows>0.5f*RHFI_LOAD_BIAS_SETTLE_S){
            h.sum_axis.real+=s.contrast.real;h.sum_axis.imag+=s.contrast.imag;++h.valid;
        }
        if(period*h.windows>=RHFI_LOAD_BIAS_SETTLE_S){
            if(!h.valid)return MC_OBSERVER_NOT_CONVERGED;
            Phasor biased={h.sum_axis.real/h.valid,h.sum_axis.imag/h.valid};
            if(!HfiCarrier_ReferenceBias(&h.tracking->track,biased,h.theta))return MC_OBSERVER_NOT_CONVERGED;
            rotating_hfi_bias_reference=(typeof(rotating_hfi_bias_reference)){tick,h.tracking->track.axis_offset,biased.real,biased.imag};
            h.windows=0;h.stage=COMMUTATE;
        }
    }else if(h.stage==COMMUTATE){
        if(!h.external_reference && !h.retain_excitation && fresh_estimate(m,tick)){
            float age=(tick-m->estimate->measurement_tick)/(float)m->config->tick_hz;
            float predicted=h.tracking->track.angle+period*h.tracking->track.omega;
            float error=remainderf(m->estimate->electrical_angle_rad+age*(m->estimate->mechanical_speed_rad_s*m->config->motor.pole_pairs)-predicted,6.283185307f);
            h.tracking->track.angle=Math_WrapNearbyRadians(predicted+.12f*error);
            h.tracking->track.omega+=.12f*((m->estimate->mechanical_speed_rad_s*m->config->motor.pole_pairs)-h.tracking->track.omega);
        }else h.start_angle_valid=HfiCarrier_UpdateTrack(&h.tracking->track,s,period,RHFI_TRACK_BANDWIDTH_RAD_S);
        h.theta=Math_WrapNearbyRadians(h.tracking->track.angle+1.5f*h.dt*h.tracking->track.omega);
    }
    if(h.stage!=AXIS_SCAN && h.windows%16u==0){
        unsigned n=rotating_hfi_dtrace.samples;
        rotating_hfi_dtrace.rows[n%RHFI_TRACE_ROWS]=(typeof(rotating_hfi_dtrace.rows[0])){tick,h.theta,h.tracking->track.omega,h.measured.d,h.measured.q,s.ripple_peak_a,s.valid?s.contrast.real:0};
        if(n%4u==0){rotating_hfi_tensor.row[(n/4)%40]=(typeof(rotating_hfi_tensor.row[0])){s.contrast.real,s.contrast.imag,h.tracking->track.omega};rotating_hfi_tensor.samples=n/4+1;}
        rotating_hfi_dtrace.samples=n+1;
    }
    return MC_OK;
}
static MotorStatus_t step_core(const StartupInput_t *m,PhaseCurrent_t i,uint32_t epoch,uint32_t tick,
                                   uint32_t latch_tick,float bus,
                                   const HfiVoltageAperture *v,AlphaBeta_t *voltage,unsigned *vector_slot)
{
    if(!HfiTracking_AcceptFrame(h.tracking,epoch)){
        ++rotating_hfi_record.epoch_gaps;return MC_CURRENT_INVALID;
    }
    unsigned slot=h.tracking->frame&3u;
#ifdef HFI_FW_TRIAL
    if (fw_active) {
        fw.last_tick=tick;
        fw.last_latch=latch_tick;
        const unsigned bit=1u<<slot;
        fw.rolling_voltage_valid=(fw.rolling_voltage_valid & ~bit) |
            (v && v->scans?bit:0u);
    }
#else
    (void)latch_tick;
#endif
    /* Both measurements use the same four-aperture current average. */
    /* Independent spin-and-coast fixture stimulus. A subsequent HFI start
     * clears this angle and all estimator state. */
    if(h.stage==FIXTURE_PULSE)
        h.theta=Math_WrapNearbyRadians(h.theta+146.608f*h.dt);
    HfiDAxis_Accumulate(&h.sum,i,slot==0);
    HfiCarrierResult s={0};
    if(h.stage!=FIXTURE_PULSE)
        s=HfiCarrier_Sample(&h.tracking->probe,slot,i,v,h.dt,m->config->motor.resistance_ohm,true);
    if(slot==3){
        if(h.stage!=FIXTURE_PULSE){MotorStatus_t status=observe(m,s,tick);if(status!=MC_OK)return status;}
        else h.reference.d=2.5f;
    }else if(h.stage==COMMUTATE)h.theta=Math_WrapNearbyRadians(h.theta+h.dt*h.tracking->track.omega);
    if(slot==3) {
        /* Mean current is centred 1.5 apertures before the fourth sample;
         * the new base voltage is held for the following four apertures. */
        float tc=h.theta-1.5f*h.dt*h.tracking->track.omega,tv=h.theta+2.5f*h.dt*h.tracking->track.omega;
        FocInput_t in={.theta_current_rad=tc,.theta_voltage_rad=tv,.current_a=HfiDAxis_Average(h.sum),
            .bus_voltage_v=bus,.id_reference_a=h.reference.d,.iq_reference_a=h.reference.q};
        FocOutput_t out;
        if(!FOC_Step(&h.foc,&in,&out)||out.voltage_limited)return MC_MATH_ERROR;
        h.measured=out.current_dq_a;
        h.base=out.applied_stationary_v;
#ifdef HFI_FW_TRIAL
        if(fw_active)fw.applied_reference=h.reference;
#endif
    }
    AlphaBeta_t pulse=h.stage==FIXTURE_PULSE?(AlphaBeta_t){0}:HfiCarrier_Vector(slot,h.tracking->drive);
    *voltage=(AlphaBeta_t){h.base.alpha+pulse.alpha,h.base.beta+pulse.beta};*vector_slot=slot;
    return MC_OK;
}
#ifdef HFI_FW_TRIAL
static void finish_startup(uint32_t tick)
{
    fw_active=false;
    rotating_hfi_record.carrier_off_tick=tick;
    rotating_hfi_record.probe_v=0.0f;
}
#endif

static MotorStatus_t applied_core(const StartupInput_t *m,PhaseCurrent_t i,uint32_t tick,float bus_v,MotorOutput_t *out)
{
    bool observer_window=(h.tracking->frame&3u)==3u && h.tracking->probe.mask==15u;
#ifdef HFI_FW_TRIAL
    const bool rolling=fw_active;
    if (rolling) observer_window=(h.tracking->frame&1u)==1u && fw.rolling_voltage_valid==15u &&
        (h.stage==AXIS_SCAN || fw.observe_motion);
#endif
    if(!h.external_reference && !h.retain_excitation && observer_window &&
       (h.stage==COMMUTATE || h.stage==AXIS_SCAN)){
        float u=0,v=0,w=0;
        for(unsigned j=0;j<4;j++){u+=h.tracking->probe.volts[j][0];v+=h.tracking->probe.volts[j][1];w+=h.tracking->probe.volts[j][2];}
        float lag=h.tracking->probe.lag_s-1.5f*h.dt;
        PhaseCurrent_t mean=HfiDAxis_Average(h.sum);
#ifdef HFI_FW_TRIAL
        if (rolling && (h.tracking->frame&3u)==1u) {
            PhaseCurrent_t sum={0};
            for (unsigned j=0;j<4;j++) HfiDAxis_Accumulate(&sum,h.tracking->probe.current[j],j==0);
            mean=HfiDAxis_Average(sum);
        }
#endif
        TerminalInput_t in={.current_a=Math_Clarke(mean),
            .voltage_v={(2*u-v-w)/12,(v-w)*.1443375673f},
            .voltage_tick=tick+(int32_t)(lag*m->config->tick_hz)};
        publish_aux(in,h.theta,h.stage==COMMUTATE,tick,h.tracking->frame+1u,bus_v);
    }
    rotating_hfi_record.frames=++h.tracking->frame;
    rotating_hfi_record.final_angle=h.theta;
    *out=(MotorOutput_t){.current_a=i,.applied_reference_a=h.reference,.foc.current_dq_a=h.measured,
        .mechanical_speed_rad_s=h.tracking->track.omega/m->config->motor.pole_pairs,.electrical_angle_rad=h.theta,
        .electrical_angle_valid=h.stage==COMMUTATE,.valid=true};
    return MC_OK;
}

static ModuleResult_t status_result(MotorStatus_t status)
{
    if(status==MC_OK)return Module_Result(MODULE_OK,FAILURE_NONE,status);
    return Module_Result(MODULE_FAILED,status==MC_OBSERVER_NOT_CONVERGED?STARTUP_TIMEOUT:INTERNAL_FAILURE,status);
}
static ModuleResult_t start(const StartupInput_t *in){return status_result(start_core(in));}
static ModuleResult_t medium(const StartupInput_t *in,float dt,float iq)
{
    (void)in;(void)iq;
    return status_result(medium_core(dt));
}
static void plan(const StartupInput_t *in,StartupOutput_t *out)
{
    out->plan=(ControlPlan_t){.phase=startup_phase(),.startup_fast=true,.auxiliary_sampling=!h.retain_excitation,
                             .direction=h.start_direction<0?-1:1};
    out->ready_for_handover=fw_active && h.stage==COMMUTATE && h.tracking->frame &&
        fresh_estimate(in,fw.last_tick) &&
        (h.retain_excitation || h.start_direction*in->estimate->mechanical_speed_rad_s>0);

}
static ModuleResult_t fast(const StartupInput_t *in,const StartupFastInput_t *f,ActuationRequest_t *request)
{
    AlphaBeta_t voltage; uint8_t sector;
    MotorStatus_t s=step_core(in,f->current,f->epoch,f->tick,f->latch_tick,f->bus_v,&f->aperture,&voltage,&request->carrier_slot);
    if(s!=MC_OK)return status_result(s);
    request->kind=FINAL_DUTY;
    return status_result(SVPWM_Calculate(voltage,f->bus_v,in->config->foc.modulation_limit,&request->duty,&sector)?MC_OK:MC_PWM_INVALID_DUTY);
}
static void applied(const StartupInput_t *in,const StartupFastInput_t *f,const ActuationRequest_t *request,AppliedActuation_t *a)
{
    const PhaseCurrent_t i=f->current;
    float peak=fmaxf(fabsf(i.ia),fmaxf(fabsf(i.ib),fabsf(i.ic)));
    if(peak>rotating_hfi_peak.absolute_a)
        rotating_hfi_peak=(typeof(rotating_hfi_peak)){peak,f->tick,h.stage,i,h.measured,
                                                     h.reference,h.base,h.tracking->drive};
    unsigned pair;
    if(h.stage==POLE_TEST && request->carrier_slot==3 &&
       HfiBias_CompletedPair(&rotating_hfi_bias,&pair))
        rotating_hfi_pole[pair]=HfiBias_Solve(&rotating_hfi_bias,pair);
    applied_core(in,f->current,f->tick,f->bus_v,&a->output);
    if(!h.retain_excitation && a->output.electrical_angle_valid &&
       HfiStartup_SampleEmf(&h.emf,f->aperture.phase_v,f->aperture.scans!=0,
                            Math_Clarke(f->current),f->tick,in->config->tick_hz,
                            in->config->motor.resistance_ohm)){
        observe_start_emf(h.emf.last_v,h.theta);
    }
    a->frame=(StartupHandover_t){.current_a=f->current,.reference_a=fw.applied_reference,.fundamental_v=h.base,
        .startup_angle_rad=h.theta,.startup_speed_e_rad_s=h.tracking->track.omega,.current_tick=f->tick,.voltage_latch_tick=f->latch_tick,
        .source_sequence=f->sequence,.pwm_effective_epoch=f->epoch+1u,.angle_polarity_resolved=rotating_hfi_record.polarized};
#ifdef CONTINUOUS_HFI
    if(h.retain_excitation && h.stage==COMMUTATE && request->carrier_slot==3u){
        uint32_t delay=(uint32_t)(1.5f*h.dt*in->config->tick_hz+0.5f);
        HfiTracking_Publish(h.tracking,f->tick-delay,f->sequence,h.start_angle_valid);
    }
#endif
}
static void stop(uint32_t tick,bool handed_over)
{
    if(handed_over && !h.retain_excitation)finish_startup(tick);
    else fw_active=false;
    h.external_reference=false;
    auxiliary.consumed=__atomic_load_n(&auxiliary.written,__ATOMIC_ACQUIRE);
}
static const StartupOps_t ops={.start=start,.medium=medium,.plan=plan,.fast=fast,.on_applied=applied,
    .read_aux=read_aux,.aux_pending=aux_pending,.accept_estimate=accept_estimate,.stop=stop};
const StartupDescriptor_t StartHfi_Descriptor={START_HFI,&ops,INPUT_PHASE|INPUT_BUS,INPUT_AUX,1u<<DIRECT_MATCH,false,false,NULL};
