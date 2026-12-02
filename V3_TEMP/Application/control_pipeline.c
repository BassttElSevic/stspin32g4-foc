#include "control_pipeline.h"
#include "bench_hooks.h"

#include "control_timing.h"
#ifdef SWD_BENCH
#include "observer_trace.h"
#endif
#include "board_config.h"
#include "pwm_driver.h"
#include "phase_sampling.h"
#include "motor_reference.h"
#include <math.h>

static PhaseSampling_t phase_sampling;

typedef struct {
    PhaseCurrent_t amps;
    uint32_t epoch,sequence,current_tick;
    IfCommand_t applied_if;
    PhaseSamplingWindow_t window;
    bool has_if;
    uint8_t captured_phase;
} MeasurementFrame_t;
static MeasurementFrame_t slots[3];
static volatile uint8_t published_slot,claimed_slot;
static volatile uint32_t queued,consumed;
static PhaseCurrent_t fast_current;
static StartupHandover_t last_applied;
/* One handover record per START. All fields are from accepted/preloaded frames. */
static volatile struct {
    uint32_t last_epoch, first_epoch, last_sequence, first_sequence;
    DQ_t last_reference, first_reference;
    float last_angle, first_angle;
    AlphaBeta_t last_voltage, first_voltage;
} handover_witness;
volatile struct { uint32_t fast_ticks, startup_ticks, observer_ticks, critical_ticks; } pipeline_maximum;
#ifdef CONTINUOUS_HFI
/* Only counts the common RUN path with an active observer. */
volatile struct {
    uint32_t frames,max_irq_to_ccr,min_slack,max_excitation_prepare,max_excitation_after_ccr,max_frame_ticks;
} active_observer_timing;
#endif
static volatile uint32_t fast_epoch;
static bool epoch_valid;
/* Current IRQ owns the imposed stator field. HSO consumes an immutable copy
 * paired with its voltage/current group. The final ALIGN sample starts the watchdog. */
static IfCommand_t driven_if;
static float if_ramp_time_s;
static bool fast_has_if;
static ControlPlan_t snapshots[2];
static uint32_t published_version;

static const ControlPlan_t *current_snapshot(void)
{
    return &snapshots[__atomic_load_n(&published_version,__ATOMIC_ACQUIRE)&1u];
}
volatile uint32_t observation_queue_losses,observation_voltage_losses,observation_gaps;
volatile uint32_t max_voltage_capture_ticks;

void Pipeline_Reset(void)
{
    queued=consumed=0;published_slot=0;claimed_slot=3;
    epoch_valid=false;fast_has_if=false;last_applied=(StartupHandover_t){0};
    PhaseSampling_Reset(&phase_sampling);
    driven_if=(IfCommand_t){0};if_ramp_time_s=0;
}
void Pipeline_UpdatePlan(const MotorControl_t *m)
{
    uint32_t next=__atomic_load_n(&published_version,__ATOMIC_RELAXED)+1u;
    ControlPlan_t *s=&snapshots[next&1u];
    MotorSupervisor_MakePlan(m,s);
    __atomic_store_n(&published_version,next,__ATOMIC_RELEASE);
}
const ControlPlan_t *Pipeline_CurrentPlan(void){return current_snapshot();}

__attribute__((optimize("O2"))) MotorStatus_t FastControlTask(MotorControl_t *m,const AdcFrame_t *f,const CurrentADCData_t *raw,
                            MotorOutput_t *o)
{
    const CurrentSensing_t *sensing=&m->current_sensing;
    const MotorControlConfig_t *config=&m->config;
    const ControlPlan_t *plan=current_snapshot();
    const BoardTiming_t *t=Board_Timing();
    const uint32_t mode=plan->phase;
    const uint32_t start=Board_NowTicks();
#if BOARD_SELECT_CURRENT_PAIR
    const CurrentStatus_t result=CurrentSensing_UpdatePair(sensing,raw,
        f->current_pair_vw?0u:1u,&fast_current);
#else
    const CurrentStatus_t result=CurrentSensing_Update(sensing,raw,&fast_current);
#endif
    /* Rotate detailed profiling across carrier phases. Every CCR write still has
       an individual deadline check, elapsed time, and minimum slack record. */
    /* Spread the five timing histogram updates across separate IRQ returns. */
    const unsigned timing_slot=f->control_epoch%13u;
    const bool detailed=timing_slot<5u;
    uint32_t corrected=timing_slot<=1u?Board_NowTicks():start;
    if(result!=CURRENT_OK){ControlTiming_AdcError();return result==CURRENT_OVER_LIMIT?MC_CURRENT_LIMIT:MC_CURRENT_INVALID;}
    if(epoch_valid && f->control_epoch==fast_epoch)return MC_CURRENT_INVALID;
    if(!Protection_CheckPhaseCurrent(fast_current,config->protection.phase_trip_a))
        return MC_CURRENT_LIMIT;

    StartupFastInput_t input={.current=fast_current,.epoch=f->control_epoch,.tick=f->reference_tick,
        .latch_tick=f->next_latch_tick,.sequence=f->frame_seq,.bus_v=f->bus_voltage_v};
    ActuationRequest_t request={.kind=CURRENT_REFERENCE};
    const uint32_t latch=f->next_latch_tick;
    if(plan->startup_fast || plan->active_excitation){
        AdcPhaseInterval measured;
        if(Adc_ReadPhaseInterval(f->control_epoch-1u,&measured)==PLATFORM_OK && measured.scans){
            float seconds=t->seconds_per_tick,scale=t->terminal_volts_per_count/measured.scans;
            input.aperture.scans=measured.scans;
            input.aperture.lag_s=(int32_t)(measured.tick-f->reference_tick)*seconds;
            input.aperture.rank_s=t->terminal_rank_ticks*seconds;
            input.aperture.stride_s=t->terminal_stride_ticks*seconds;
            input.aperture.tau_s=t->terminal_filter_tau_s;
            for(unsigned i=0;i<3;i++)input.aperture.phase_v[i]=measured.phase_sum[i]*scale;
        }
    }
    if(plan->startup_fast || plan->observer_fast){
        uint32_t step_start=Board_NowTicks();
        MotorStatus_t status=MotorSupervisor_FastStep(m,&input,&request);
        uint32_t ticks=Board_NowTicks()-step_start;
        if(ticks>pipeline_maximum.startup_ticks)pipeline_maximum.startup_ticks=ticks;
        if(status!=MC_OK)return status;
    }
    const ObserverExcitationOps_t *active=plan->active_excitation?m->modules.observer->ops->excitation:NULL;
    ObserverExcitation_t excitation;
    if(active){
#ifdef CONTINUOUS_HFI
        uint32_t begin=Board_NowTicks();
#endif
        if(!active->prepare(&input,&excitation))return MC_CURRENT_INVALID;
#ifdef CONTINUOUS_HFI
        uint32_t ticks=Board_NowTicks()-begin;
        if(ticks>active_observer_timing.max_excitation_prepare)active_observer_timing.max_excitation_prepare=ticks;
#endif
    }
    ControlReference_t reference;
    float theta_current=0;
    if(request.kind==CURRENT_REFERENCE){
        fast_has_if=plan->advance_if;
        float dt=0.0f;
        if(fast_has_if){
            if(!epoch_valid || f->control_epoch!=fast_epoch+1u ||
               !PhaseSampling_Elapsed(&phase_sampling,f,t,&dt))return MC_CURRENT_INVALID;
        }
        reference=MotorReference_ForFrame(plan,f->reference_tick,f->frame_seq,config->motor.pole_pairs,
                                          dt,&driven_if,&if_ramp_time_s);
        if(!reference.rotor.valid)return MC_CURRENT_INVALID;
        uint32_t age=f->reference_tick-reference.rotor.tick;
        ControlTiming_EstimateAge(age);
        int rotation=plan->mechanical_speed_rad_s>0?1:plan->mechanical_speed_rad_s<0?-1:plan->direction;
        if(active){
            reference.reference_a.d=fmaxf(reference.reference_a.d,excitation.minimum_id_a);
            reference.reference_a.q=Math_Clamp(reference.reference_a.q,-excitation.maximum_iq_a,excitation.maximum_iq_a);
        }
        if(!Protection_LimitCurrentReference(reference.reference_a,config->motor.maximum_current_a,
                                             f->bus_voltage_v,rotation,reference.tracking,&config->protection,&reference.reference_a))
            return MC_MATH_ERROR;
        theta_current=MotorReference_AngleAt(&reference.rotor,
            active?excitation.current_tick:f->reference_tick,t->seconds_per_tick);
        const FocInput_t in={
            .current_a=active?excitation.fundamental_a:fast_current,
            .theta_current_rad=theta_current,
            .theta_voltage_rad=MotorReference_AngleAt(&reference.rotor,latch,t->seconds_per_tick),
            .bus_voltage_v=f->bus_voltage_v,.id_reference_a=reference.reference_a.d,.iq_reference_a=reference.reference_a.q,
            .omega_e=reference.tracking?reference.rotor.omega_e:0,.ld_h=config->motor.ld_h,.lq_h=config->motor.lq_h,
            .flux_wb=config->motor.flux_linkage_wb,.ticks=detailed?Board_NowTicks:NULL,
            .excitation=active?&excitation.voltage:NULL};
        if(!FOC_Step(&m->foc,&in,&o->foc))return MC_MATH_ERROR;
        request.duty=o->foc.duty;
    }else if(request.kind!=FINAL_DUTY)return MC_BAD_CONFIG;
    const PwmCommand_t c={request.duty.a,request.duty.b,request.duty.c};
    const PlatformStatus_t commit=Pwm_Commit(&c);
    if(commit!=PLATFORM_OK){
        if(commit==PLATFORM_DEADLINE_MISSED || Pwm_HasTimingFault()){ControlTiming_LateWrite();return MC_PWM_DEADLINE;}
        return commit==PLATFORM_BAD_CONFIG?MC_PWM_INVALID_DUTY:MC_PWM_UNAVAILABLE;
    }
    const uint32_t written=Pwm_LastWriteTick();
    ControlTiming_RecordCommit(t,mode,f->reference_tick,latch,f->irq_tick,written);
    if(active){
#ifdef CONTINUOUS_HFI
        uint32_t begin=Board_NowTicks();
#endif
        active->on_applied(&input);
#ifdef CONTINUOUS_HFI
        uint32_t ticks=Board_NowTicks()-begin;
        uint32_t to_ccr=written-f->irq_tick;
        uint32_t slack=latch-t->commit_guard_ticks-written;
        if(ticks>active_observer_timing.max_excitation_after_ccr)active_observer_timing.max_excitation_after_ccr=ticks;
        if(to_ccr>active_observer_timing.max_irq_to_ccr)active_observer_timing.max_irq_to_ccr=to_ccr;
        if(!active_observer_timing.frames || slack<active_observer_timing.min_slack)active_observer_timing.min_slack=slack;
        ++active_observer_timing.frames;
#endif
    }
    if(request.kind==FINAL_DUTY){
        AppliedActuation_t applied;
        MotorSupervisor_OnApplied(m,&input,&request,&applied);
        *o=applied.output;
        last_applied=applied.frame;
        Bench_Driven(f,&input,&request,o,config);
        fast_has_if=false;
    }else{
        if(active)theta_current=MotorReference_AngleAt(&reference.rotor,f->reference_tick,t->seconds_per_tick);
        o->current_a=fast_current;o->electrical_angle_rad=Math_WrapNearbyRadians(theta_current);
        o->electrical_angle_valid=reference.tracking;
        o->mechanical_speed_rad_s=reference.rotor.omega_e/config->motor.pole_pairs;
        o->speed_reference_rad_s=plan->speed_reference_rad_s;
        o->applied_reference_a=reference.reference_a;
        o->valid=true;
        ControlTiming_RecordFastStage(timing_slot,mode,start,corrected,o->foc.park_tick,o->foc.pi_tick,o->foc.svpwm_tick,written);
        FOC_TrackOperatingCurrent(&m->foc,o->foc.current_dq_a,f->bus_voltage_v);
        if(m->state==RUN && m->effective_epoch==f->control_epoch+1u){
            handover_witness.first_epoch=f->control_epoch+1u;
            handover_witness.first_sequence=f->frame_seq;
            handover_witness.first_reference=o->applied_reference_a;
            handover_witness.first_angle=o->electrical_angle_rad;
            handover_witness.first_voltage=o->foc.applied_stationary_v;
        }
        if(m->state!=RUN)last_applied=(StartupHandover_t){.current_a=fast_current,.reference_a=o->applied_reference_a,
            .fundamental_v=o->foc.applied_stationary_v,.startup_angle_rad=o->electrical_angle_rad,
            .startup_speed_e_rad_s=o->mechanical_speed_rad_s*config->motor.pole_pairs,
            .current_tick=f->reference_tick,.voltage_latch_tick=latch,.source_sequence=f->frame_seq,
            .pwm_effective_epoch=f->control_epoch+1u,.angle_polarity_resolved=true,.can_resume=true};
    }
    epoch_valid=true;fast_epoch=f->control_epoch;
    uint32_t elapsed=Board_NowTicks()-start;
    if(elapsed>pipeline_maximum.fast_ticks)pipeline_maximum.fast_ticks=elapsed;
#ifdef CONTINUOUS_HFI
    if(active && elapsed>active_observer_timing.max_frame_ticks)active_observer_timing.max_frame_ticks=elapsed;
#endif
    return MC_OK;
}
__attribute__((optimize("O2"),noinline)) bool Pipeline_Capture(const ControlPlan_t *plan,const AdcFrame_t *f)
{
    if(plan->auxiliary_sampling)return false;
    if(!epoch_valid || f->control_epoch!=fast_epoch){ControlTiming_Missing(1);return false;}
    unsigned mask=Board_Timing()->driven_observer.group_mask;
    bool request=plan->sample_voltage && (!plan->align_window || ((0u-f->frame_seq)&7u)<plan->stride);
    PhaseSampling_Add(&phase_sampling,f,fast_current,mask,f->sampling_window_valid && f->bus_valid,request);
    if(f->frame_seq&mask)return false;
    uint8_t next=(uint8_t)((published_slot+1u)%3u);
    if(next==claimed_slot)next=(uint8_t)((next+1u)%3u);
    MeasurementFrame_t *s=&slots[next];
    s->amps=fast_current;s->epoch=f->control_epoch;s->sequence=f->frame_seq;
    s->current_tick=f->reference_tick;s->captured_phase=plan->phase;s->has_if=fast_has_if;
    if(fast_has_if)s->applied_if=driven_if;
    s->window=PhaseSampling_Window(&phase_sampling);
    __atomic_thread_fence(__ATOMIC_RELEASE);published_slot=next;++queued;
    return true;
}
bool Pipeline_ObservationPending(const MotorControl_t *m)
{
    return queued!=consumed || MotorSupervisor_AuxPending(m);
}
/* Publish the new plan and FOC state in the same critical section. Decode,
 * observer arithmetic and qualification execute with the ADC IRQ enabled. */
static MotorStatus_t publish_after_observation(MotorControl_t *m,MotorStatus_t status)
{
    if(status!=MC_OK)return status;
    if(!m->ready_to_commit){Pipeline_UpdatePlan(m);return MC_OK;}
    uint32_t key=Board_EnterControlCritical(),begin=Board_NowTicks();
    status=MotorSupervisor_CommitHandover(m,&last_applied);
    if(status==MC_OK){
        handover_witness.last_epoch=last_applied.pwm_effective_epoch;
        handover_witness.last_sequence=last_applied.source_sequence;
        handover_witness.last_reference=last_applied.reference_a;
        handover_witness.last_angle=last_applied.startup_angle_rad;
        handover_witness.last_voltage=last_applied.fundamental_v;
        handover_witness.first_epoch=0;
        if(current_snapshot()->auxiliary_sampling){
            PhaseSampling_Reset(&phase_sampling);
            queued=consumed=0;claimed_slot=3;published_slot=0;
        }
        Pipeline_UpdatePlan(m);
    }
    uint32_t elapsed=Board_NowTicks()-begin;
    if(elapsed>pipeline_maximum.critical_ticks)pipeline_maximum.critical_ticks=elapsed;
    Board_ExitControlCritical(key);
    return status;
}
MotorStatus_t ObserverTask(MotorControl_t *m)
{
    ObserverInput_t aux;
    if(MotorSupervisor_ReadAux(m,&aux)){
        uint32_t begin=Board_NowTicks();
        MotorStatus_t r=publish_after_observation(m,MotorSupervisor_ObserverStep(m,NULL,&aux));
        uint32_t elapsed=Board_NowTicks()-begin;
        if(elapsed>pipeline_maximum.observer_ticks)pipeline_maximum.observer_ticks=elapsed;
        ControlTiming_Record(CT_HSO,elapsed,MotorSupervisor_GetPhase(m));
        return r;
    }
    uint32_t key=Board_EnterControlCritical(),n=queued;
    if(n==consumed){Board_ExitControlCritical(key);return MC_OK;}
    uint32_t lost=n-consumed-1u;
    claimed_slot=published_slot;
    const MeasurementFrame_t *s=&slots[claimed_slot];
    consumed=n;
    Board_ExitControlCritical(key);
    const BoardTiming_t *t=Board_Timing();
    const uint32_t start=Board_NowTicks();
    observation_queue_losses+=lost;
    ControlTiming_Missing(lost);
    MotorFeedback_t f={.current_tick=s->current_tick,.sequence=s->sequence,.current=s->amps,
                       .epoch=s->epoch,.has_if=s->has_if,.field=s->applied_if};
    PhaseSamplingResult_t pair=PhaseSampling_Decode(&s->window,m->config.observer_stride);
    if(pair.status==PLATFORM_INVALID_DATA || (pair.status==PLATFORM_OK &&
       (!Protection_CheckBusVoltage(pair.min_bus,m->config.protection.bus_min_v,m->config.protection.bus_max_v) ||
        !Protection_CheckBusVoltage(pair.max_bus,m->config.protection.bus_min_v,m->config.protection.bus_max_v)))){ControlTiming_AdcError();return MC_PHASE_VOLTAGE_INVALID;}
    f.voltage_valid=!lost && pair.status==PLATFORM_OK && start-s->current_tick<=t->driven_observer.input_deadline_ticks;
    f.bus_voltage_v=pair.bus;
    f.terminal=(HsoInput_t){.voltage_v=pair.voltage,.current_a=pair.current,.voltage_tick=pair.tick};
    if(!f.voltage_valid && s->window.voltage_requested){
        ++observation_voltage_losses;ControlTiming_Missing(1);
#ifdef SWD_BENCH
        SwdTrace_VoltageDrop((VoltageDropSample){s->sequence,s->epoch,s->current_tick,s->window.rejected_sequence,
            s->window.rejected_reason?s->window.rejected_reason:VOLTAGE_GROUP_INCOMPLETE,
            pair.status,s->captured_phase,MotorSupervisor_GetPhase(m)});
#endif
    }
    MotorStatus_t status=MotorSupervisor_ObserverStep(m,&f,NULL);
    status=publish_after_observation(m,status);
    uint32_t duration=Board_NowTicks()-start;
    if(duration>pipeline_maximum.observer_ticks)pipeline_maximum.observer_ticks=duration;
    const MotorPhase_t phase=MotorSupervisor_GetPhase(m);
    if(phase!=MC_ALIGN)ControlTiming_Record(CT_HSO,duration,phase);
    ControlTiming_Record(CT_DEFERRED,duration,phase);
    return status;
}
