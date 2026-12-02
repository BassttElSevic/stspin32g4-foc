#include "motor_supervisor.h"
#include "motor_reference.h"
#include <math.h>
static StartupInput_t inputs(MotorControl_t *m)
{
    return (StartupInput_t){&m->config,&m->command,&m->estimate,&m->modules.profile};
}
static ElectricalReference_t electrical(const MotorControl_t *m)
{
    return (ElectricalReference_t){.theta_e=m->estimate.electrical_angle_rad,
        .omega_e=m->estimate.mechanical_speed_rad_s*m->config.motor.pole_pairs,
        .tick=m->estimate.measurement_tick,.sequence=m->estimate.sequence,.valid=m->estimate.valid};
}
static MotorStatus_t reaction(MotorControl_t *m,ModuleRole_t role,ModuleResult_t r,uint32_t now)
{
    if(r.status>=MODULE_DEGRADED){
        if(!r.event_tick)r.event_tick=now;
        m->last_failure=r;
    }
    if(r.failure==INTERNAL_FAILURE || r.failure==RESOURCE_UNAVAILABLE)
        return r.detail_code==MC_OK?MC_BAD_CONFIG:r.detail_code;
    FailureAction_t action=FailurePolicy_Decide(&m->policy,&m->budget[role],role,m->state,r,now);
    switch(action){
    case ACTION_CONTINUE:
    case HOLD_LAST_VALID_BOUNDED:return MC_OK;
    case RETRY_MODULE:
        if(role==ROLE_STARTUP && m->modules.startup->ops->resume){
            m->modules.startup->ops->resume(r.failure);return MC_OK;
        }
        break;
    case ROLLBACK_TO_STARTUP:
        if(m->modules.startup->resumable && m->modules.startup->ops->resume){
            m->modules.startup->ops->resume(r.failure);m->state=STARTING;
            m->stable_s=0;m->blend_fraction=0;m->ready_to_commit=false;
            return MC_OK;
        }
        break;
    case LIMIT_OUTPUT:
        m->output_limited=true;
        m->run.target.q=0;m->reference.reference_a.q=0;return MC_OK;
    case STOP_COAST:return MC_STOP_COAST;
    case LATCH_FAULT:break;
    }
    return r.detail_code==MC_OK?MC_OBSERVER_LOST:r.detail_code;
}
MotorStatus_t MotorSupervisor_Init(MotorControl_t *m,const MotorControlConfig_t *c,FailurePolicy_t policy)
{
    if(!m||!c||!FailurePolicy_Valid(&policy))return MC_BAD_CONFIG;
    *m=(MotorControl_t){.config=*c,.policy=policy};
    if(CurrentSensing_Init(&m->current_sensing,&c->sampling)!=CURRENT_OK || !FOC_Init(&m->foc,&c->foc) ||
       !MotorRun_Init(&m->run,c))return MC_BAD_CONFIG;
    return MC_OK;
}
MotorStatus_t MotorSupervisor_Start(MotorControl_t *m,const MotorSelectionConfig_t *selection)
{
    if(m->state!=STOPPED || !CurrentSensing_IsCalibrated(&m->current_sensing))return MC_BAD_CONFIG;
    if(MotorRegistry_Resolve(selection,&m->config,&m->modules)!=MC_OK ||
       !(selection->run_modes&(1u<<m->command.mode)))return MC_BAD_CONFIG;
    m->allowed_modes=selection->run_modes;
    m->run.position_step=selection->position_controller;
    m->run.position_context=selection->position_context;
    m->snapshot_version=0;m->fast_snapshot[0]=(RotorEstimate_t){0};m->output_limited=false;
    m->estimate=(RotorEstimate_t){0};m->reference=(ControlReference_t){0};
    m->have_group=false;m->ready_to_commit=false;m->stable_s=0;m->blend_fraction=0;m->effective_epoch=0;
    for(unsigned i=0;i<3;i++)m->budget[i]=(FailureBudget_t){0};
    float goal=m->command.mode==MOTOR_SPEED?m->command.speed_rad_s:m->command.iq_a;
    m->direction=goal>0?1:goal<0?-1:m->config.startup.direction;
    if(!m->modules.observer->ops->start(&m->config,&m->modules.profile))return MC_BAD_CONFIG;
    StartupInput_t in=inputs(m);
    ModuleResult_t r=m->modules.startup->ops->start(&in);
    if(r.status!=MODULE_OK){m->modules.observer->ops->stop();return r.detail_code;}
    MotorRun_Stop(&m->run);FOC_Reset(&m->foc);
    m->state=STARTING;return MC_OK;
}
MotorStatus_t MotorSupervisor_SetCommand(MotorControl_t *m,const MotorCommand_t *c,float applied)
{
    if(!c || (unsigned)c->mode>MOTOR_POSITION || (m->state!=STOPPED && !(m->allowed_modes&(1u<<c->mode))))
        return MC_COMMAND_INVALID;
    if(m->state==RUN)MotorRun_CommandChanging(&m->run,&m->command,c,&m->estimate,applied);
    m->command=*c;
    return MC_OK;
}
void MotorSupervisor_Stop(MotorControl_t *m)
{
    if(m->state==STOPPED)return;
    bool startup_active=m->state!=RUN;
    m->state=STOPPING;
    if(startup_active && m->modules.startup->ops->stop)m->modules.startup->ops->stop(m->last_group_tick,false);
    m->modules.observer->ops->stop();
    MotorRun_Stop(&m->run);
    m->estimate=(RotorEstimate_t){0};m->reference=(ControlReference_t){0};
    m->ready_to_commit=false;m->state=STOPPED;
}
MotorStatus_t MotorSupervisor_MediumStep(MotorControl_t *m,float iq,float applied,float dt,uint32_t now)
{
    if(m->state==STOPPED || m->state==STOPPING)return MC_OK;
    if(m->state==RUN){
        if(!m->estimate.valid || (uint32_t)(now-m->estimate.measurement_tick)>=
            (uint32_t)(m->config.protection.loss_s*m->config.tick_hz))
            return reaction(m,ROLE_OBSERVER,Module_Result(MODULE_FAILED,INPUT_STALE,MC_OBSERVER_LOST),now);
        ModuleResult_t r=MotorRun_Step(&m->run,&m->command,&m->estimate,iq,applied,dt);
        if(m->output_limited)m->run.target.q=0;
        m->reference.reference_a=m->run.target;
        return reaction(m,ROLE_RUN,r,now);
    }
    StartupInput_t in=inputs(m);
    return reaction(m,ROLE_STARTUP,m->modules.startup->ops->medium(&in,dt,iq),now);
}
MotorStatus_t MotorSupervisor_SoftOverspeed(MotorControl_t *m,uint32_t now)
{
    return reaction(m,ROLE_RUN,Module_Result(MODULE_FAILED,SOFT_OVERSPEED,MC_SPEED_LIMIT),now);
}
void MotorSupervisor_MakePlan(const MotorControl_t *m,ControlPlan_t *p)
{
    if(m->state==RUN){
        const ObserverDescriptor_t *observer=m->modules.observer;
        *p=(ControlPlan_t){.phase=MC_RUN,.sample_voltage=(observer->execution_mask&EXEC_MEASUREMENT)!=0,
            .reference_source=REF_OBSERVER,.active_excitation=observer->ops->excitation!=NULL,
            .observer_fast=observer->ops->fast!=NULL,
            .stride=m->config.observer_stride,.reference=m->reference,.direction=m->direction,
            .mechanical_speed_rad_s=m->estimate.mechanical_speed_rad_s,.speed_reference_rad_s=m->run.speed_reference_rad_s,
            .effective_epoch=m->effective_epoch};
    }else if(m->state==STARTING||m->state==HANDOVER){
        StartupInput_t in={.config=&m->config,.command=&m->command,.estimate=&m->estimate,.handover=&m->modules.profile};
        StartupOutput_t out={0};m->modules.startup->ops->plan(&in,&out);*p=out.plan;
        p->observer_fast=m->modules.observer->ops->fast!=NULL;
        p->mechanical_speed_rad_s=m->estimate.mechanical_speed_rad_s;
        if(m->state==HANDOVER && m->modules.profile.method==ANGLE_BLEND){
            p->phase=MC_BLEND;p->reference=m->reference;p->reference_source=REF_OBSERVER;
        }
    }else *p=(ControlPlan_t){.phase=MC_STOPPED};
}
MotorPhase_t MotorSupervisor_GetPhase(const MotorControl_t *m)
{
    if(m->state==RUN)return MC_RUN;
    if(m->state==HANDOVER)return MC_BLEND;
    if(m->state!=STARTING)return MC_STOPPED;
    StartupInput_t in={.config=&m->config,.command=&m->command,.estimate=&m->estimate,.handover=&m->modules.profile};
    StartupOutput_t out={0};m->modules.startup->ops->plan(&in,&out);return out.plan.phase;
}
MotorStatus_t MotorSupervisor_FastStep(MotorControl_t *m,const StartupFastInput_t *in,ActuationRequest_t *out)
{
    StartupInput_t view=inputs(m);
    view.estimate=&m->fast_snapshot[__atomic_load_n(&m->snapshot_version,__ATOMIC_ACQUIRE)&1u];
    if(m->modules.observer->ops->fast){
        ModuleResult_t r=m->modules.observer->ops->fast(in);
        if(r.status==MODULE_FAILED)return reaction(m,ROLE_OBSERVER,r,in->tick);
    }
    if(m->state!=RUN && m->modules.startup->ops->fast){
        ModuleResult_t r=m->modules.startup->ops->fast(&view,in,out);
        return r.status==MODULE_OK?MC_OK:reaction(m,ROLE_STARTUP,r,in->tick);
    }
    out->kind=CURRENT_REFERENCE;return MC_OK;
}
void MotorSupervisor_OnApplied(MotorControl_t *m,const StartupFastInput_t *f,const ActuationRequest_t *r,AppliedActuation_t *out)
{
    StartupInput_t in=inputs(m);
    if(m->state!=RUN && m->modules.startup->ops->on_applied)m->modules.startup->ops->on_applied(&in,f,r,out);
}
bool MotorSupervisor_AuxPending(const MotorControl_t *m)
{
    return (m->state==STARTING||m->state==HANDOVER) && m->modules.startup->ops->aux_pending &&
        m->modules.startup->ops->aux_pending();
}
bool MotorSupervisor_ReadAux(const MotorControl_t *m,ObserverInput_t *out)
{
    return MotorSupervisor_AuxPending(m) && m->modules.startup->ops->read_aux(out);
}
MotorStatus_t MotorSupervisor_ObserverStep(MotorControl_t *m,const MotorFeedback_t *f,ObserverInput_t *aux)
{
    if(m->state==STOPPED||m->state==STOPPING)return MC_OK;
    ObserverInput_t o=aux?*aux:(ObserverInput_t){.terminal=f->terminal,.measurement_tick=f->current_tick,
        .source_sequence=f->sequence,.bus_voltage_v=f->bus_voltage_v,
        .valid_mask=f->voltage_valid?(INPUT_PHASE|INPUT_BUS):0};
    o.dt_s=m->have_group?(uint32_t)(o.measurement_tick-m->last_group_tick)/(float)m->config.tick_hz:m->config.observer_period_s;
    m->last_group_tick=o.measurement_tick;m->have_group=true;
    if(!(o.dt_s>0))return MC_CURRENT_INVALID;
    o.forced=m->state!=RUN;o.handover=m->state==HANDOVER;
    o.baseline_rad_s=m->estimate.mechanical_speed_rad_s;o.direction=m->direction;
    if(!aux)o.terminal.model_omega_e=o.baseline_rad_s*m->config.motor.pole_pairs;
    o.allow_reverse=!o.forced && m->command.mode==MOTOR_SPEED && m->command.speed_rad_s*m->direction<0;
    StartupInput_t view=inputs(m);
    if(o.forced && f && m->modules.startup->ops->prepare_measurement)m->modules.startup->ops->prepare_measurement(&view,f,&o);
    const HandoverProfile_t *profile=&m->modules.profile;
    if(o.handover && profile->blend_model_speed){
        float t=fminf(1,m->blend_fraction+o.dt_s/profile->blend_s);
        o.terminal.model_omega_e=MotorReference_BlendSpeed(o.terminal.model_omega_e,
                    m->estimate.mechanical_speed_rad_s*m->config.motor.pole_pairs,t);
    }
    const ObserverDescriptor_t *observer=m->modules.observer;
    if(o.seed && observer->ops->seed)observer->ops->seed(o.seed_angle_rad);
    ModuleResult_t r;
    if(o.startup_qualifies){
        if(!observer->ops->measurement || !m->modules.startup->ops->accept_estimate)return MC_BAD_CONFIG;
        RotorEstimate_t candidate={0};
        r=observer->ops->measurement(&o,&candidate);
        bool accepted=m->modules.startup->ops->accept_estimate(&view,&o,&candidate);
        if(accepted && r.status==MODULE_OK)
            m->estimate=candidate;
        else if(r.status!=MODULE_FAILED)r=Module_Result(MODULE_WAITING,FAILURE_NONE,MC_OK);
    }else r=(observer->execution_mask&EXEC_MEASUREMENT)
        ? observer->ops->measurement(&o,&m->estimate) : observer->ops->read_estimate(&m->estimate);
    m->estimate.result=r;
    if(m->modules.startup->ops->fast && m->state!=RUN){
        unsigned next=m->snapshot_version+1u;
        m->fast_snapshot[next&1u]=m->estimate;
        __atomic_store_n(&m->snapshot_version,next,__ATOMIC_RELEASE);
    }
    if(r.status!=MODULE_OK){
        if(!m->estimate.hold_handover)m->stable_s=0;
        if(o.handover && !m->estimate.hold_handover)r.failure=HANDOVER_REJECTED;
        return reaction(m,ROLE_OBSERVER,r,o.measurement_tick);
    }
    m->budget[ROLE_OBSERVER]=(FailureBudget_t){0};
    m->output_limited=false;
    ElectricalReference_t rotor=electrical(m);
    if(m->state==RUN){
        m->direction=m->estimate.mechanical_speed_rad_s<0?-1:m->estimate.mechanical_speed_rad_s>0?1:m->direction;
        m->reference=MotorReference_FromObserver(&rotor,m->run.target,m->estimate.sequence);
        return MC_OK;
    }
    StartupOutput_t out={0};m->modules.startup->ops->plan(&view,&out);
    if(m->state==STARTING){
        m->stable_s=out.ready_for_handover?m->stable_s+o.dt_s:0;
        if(!out.ready_for_handover||m->stable_s<profile->qualification_s)return MC_OK;
        m->state=HANDOVER;m->blend_fraction=0;
    }
    if(profile->method==DIRECT_MATCH)m->ready_to_commit=true;
    else{
        if(!f||!MotorReference_Blend(f,&rotor,m->config.motor.pole_pairs,m->config.tick_hz,o.dt_s,
            profile->blend_s,&m->blend_fraction,&m->reference))return MC_MATH_ERROR;
        m->ready_to_commit=m->blend_fraction>=1;
    }
    return MC_OK;
}
/* Called with the fast IRQ masked, on the last successfully committed frame. */
MotorStatus_t MotorSupervisor_CommitHandover(MotorControl_t *m,const StartupHandover_t *applied)
{
    if(!m->ready_to_commit)return MC_OK;
    if(!applied||!applied->angle_polarity_resolved||!m->estimate.valid)return MC_CURRENT_INVALID;
    /* ANGLE_BLEND already produced the first RUN command in the observer
     * frame. Keep its angle, timestamp and current target as in V2. Direct
     * handovers must import the previously applied command into the new frame. */
    ControlReference_t reference=m->reference;
    if(m->modules.profile.method==DIRECT_MATCH){
        ElectricalReference_t rotor=electrical(m);
        if(!MotorReference_ImportStartup(&m->foc,&m->config.motor,applied,&rotor,
            1.0f/m->config.tick_hz,m->modules.profile.preserve_current_vector,
            m->modules.profile.match_foc_voltage,&reference))return MC_MATH_ERROR;
    }
    MotorRun_Enter(&m->run,&m->estimate,reference.reference_a,m->modules.profile.match_run_output);
    m->reference=reference;m->direction=m->estimate.mechanical_speed_rad_s<0?-1:1;
    m->effective_epoch=applied->pwm_effective_epoch+1u;
    m->handover_sequence=applied->source_sequence;m->handover_tick=applied->current_tick;
    if(m->modules.startup->ops->stop)m->modules.startup->ops->stop(applied->current_tick,true);
    m->state=RUN;m->ready_to_commit=false;
    return MC_OK;
}
