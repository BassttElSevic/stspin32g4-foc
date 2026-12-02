#include "start_if.h"
#include "motor_reference.h"

/* One drive. Slow fields are owned by the deferred task. I/f phase integration
 * belongs to the per-frame reference generator and is copied into each sample. */
static struct {
    MotorPhase_t phase;
    int direction;
    float elapsed_s, acquisition_s, aligned_s;
    AlphaBeta_t alignment_current;
    IfCommand_t field;
    bool plateau, seed_requested, polarity_error;
} state;

static ModuleResult_t start(const StartupInput_t *in)
{
    float goal=in->command->mode==MOTOR_SPEED ? in->command->speed_rad_s : in->command->iq_a;
    state=(typeof(state)){.phase=MC_ALIGN, .direction=goal>0?1:goal<0?-1:in->config->startup.direction};
    return Module_Result(MODULE_OK,FAILURE_NONE,MC_OK);
}

static void plan(const StartupInput_t *in,StartupOutput_t *out)
{
    const MotorStartupConfig_t *c=&in->config->startup;
    bool align=state.phase==MC_ALIGN;
    out->plan=(ControlPlan_t){.phase=state.phase,.direction=state.direction,
        .stride=in->config->observer_stride,.reference_source=align?REF_ALIGNMENT:REF_CURRENT_FREQUENCY,
        .advance_if=!align,.align_window=align,.sample_voltage=!align||state.elapsed_s>c->align_ramp_s+.020f};
    if(align)out->plan.alignment_id_a=MotorReference_AlignmentId(c->alignment_current_a,state.elapsed_s,c->align_ramp_s);
    else out->plan.imposed_field=MotorReference_RevupRamp(c,in->command,state.direction,in->config->motor.pole_pairs);
    out->ready_for_handover=!align && state.plateau && in->estimate->plateau_ready;
    out->can_resume=true;
}

static ModuleResult_t medium(const StartupInput_t *in,float dt,float measured_iq)
{
    (void)measured_iq;
    const MotorStartupConfig_t *c=&in->config->startup;
    state.elapsed_s+=dt;
    if(state.phase==MC_ALIGN){
        if(state.polarity_error)return Module_Result(MODULE_FAILED,INTERNAL_FAILURE,MC_CURRENT_POLARITY);
        if(state.elapsed_s>=c->align_min_s && state.aligned_s>=c->align_stable_s && in->estimate->alignment_ready){
            state.phase=MC_REVUP;
            state.elapsed_s=0;
            state.seed_requested=true;
        }else if(state.elapsed_s>=c->align_timeout_s){
            return Module_Result(MODULE_FAILED,STARTUP_TIMEOUT,MC_ALIGNMENT_TIMEOUT);
        }
    }else{
        state.acquisition_s+=dt;
        if(state.acquisition_s>=c->revup_timeout_s &&
           (!state.plateau || state.acquisition_s>=c->revup_timeout_s+c->if_extra_wait_s))
            return Module_Result(MODULE_FAILED,STARTUP_TIMEOUT,MC_OBSERVER_NOT_CONVERGED);
    }
    return Module_Result(MODULE_OK,FAILURE_NONE,MC_OK);
}

static void prepare(const StartupInput_t *in,const MotorFeedback_t *f,ObserverInput_t *o)
{
    const MotorStartupConfig_t *c=&in->config->startup;
    o->direction=state.direction;
    if(state.phase==MC_ALIGN){
        AlphaBeta_t error=MotorReference_AlignmentError(&state.alignment_current,f->current,c->alignment_current_a,o->dt_s);
        if(state.elapsed_s>=c->align_ramp_s && error.alpha<c->align_tolerance_a && error.beta<c->align_tolerance_a)
            state.aligned_s+=o->dt_s;
        else state.aligned_s=0;
        state.polarity_error=state.elapsed_s>.010f && state.alignment_current.alpha<-.35f;
        o->align=true;
        o->update_zero=(f->sequence&7u)==0 && state.elapsed_s>c->align_ramp_s+.020f && error.alpha<.16f && error.beta<.12f;
        return;
    }
    if(f->has_if)state.field=f->field;
    else o->valid_mask&=~INPUT_PHASE;
    float goal=MotorReference_RevupGoal(in->command,c->revup_ceiling_rad_s);
    state.plateau=goal>0 && state.field.speed_rad_s*state.direction>=.995f*goal;
    o->baseline_rad_s=state.field.speed_rad_s;
    o->terminal.model_omega_e=state.field.speed_rad_s*in->config->motor.pole_pairs;
    o->plateau=f->has_if && state.plateau && state.acquisition_s>=c->revup_speed_s+.150f;
    o->seed=state.seed_requested;
    state.seed_requested=false;
    if(o->seed)o->seed_angle_rad=0;
    else if(o->plateau)o->seed_angle_rad=MotorReference_SeedAngle(f,o->terminal.model_omega_e,in->config->tick_hz);
}
static void resume(ModuleFailure_t reason){(void)reason;state.phase=MC_REVUP;state.elapsed_s=0;}
static const StartupOps_t ops={.start=start,.medium=medium,.plan=plan,.prepare_measurement=prepare,.resume=resume};
static bool config_valid(const MotorControlConfig_t *c)
{
    return c->startup.revup_speed_s>0 && c->startup.revup_current_s>0 &&
           c->startup.align_ramp_s>0 && c->startup.blend_s>0 && c->startup.handoff_stable_s>0;
}
const StartupDescriptor_t StartIf_Descriptor={START_IF,&ops,INPUT_PHASE|INPUT_BUS,0,1u<<ANGLE_BLEND,true,true,config_valid};
