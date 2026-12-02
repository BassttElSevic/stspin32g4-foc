#include "motor_run.h"
#include "motor_reference.h"
#include "ramp_feedforward.h"
#include <math.h>

bool MotorRun_Init(MotorRun_t *r,const MotorControlConfig_t *c)
{
    *r=(MotorRun_t){.release_rate=c->startup.handoff_id_release_a_per_s,.ramp=c->speed_ramp_rad_s2};
    return SpeedController_Init(&r->speed,&c->speed_control);
}
void MotorRun_Enter(MotorRun_t *r,const RotorEstimate_t *e,DQ_t applied,bool match_speed_output)
{
    r->age_s=0;
    r->target=applied;
    r->release_id=r->release_rate>0;
    r->speed_reference_rad_s=e->mechanical_speed_rad_s;
    if(match_speed_output)SpeedController_MatchOutput(&r->speed,applied.q);
}
void MotorRun_Stop(MotorRun_t *r)
{
    r->target=(DQ_t){0};r->release_id=false;r->speed_reference_rad_s=0;
    SpeedController_Reset(&r->speed,0);
}
void MotorRun_CommandChanging(MotorRun_t *r,const RunCommand_t *old,const RunCommand_t *next,
                              const RotorEstimate_t *e,float applied_iq)
{
    if(old->mode==MOTOR_CURRENT && next->mode!=MOTOR_CURRENT){
        r->speed_reference_rad_s=e->mechanical_speed_rad_s;
        SpeedController_MatchOutput(&r->speed,applied_iq);
    }
}
ModuleResult_t MotorRun_Step(MotorRun_t *r,const RunCommand_t *cmd,const RotorEstimate_t *e,
                             float iq,float applied_iq,float dt)
{
    float goal=cmd->speed_rad_s;
    if(cmd->mode==MOTOR_POSITION){
        if(!r->position_step || !(e->capabilities&CAP_POSITION))
            return Module_Result(MODULE_FAILED,RESOURCE_UNAVAILABLE,MC_POSITION_INVALID);
        goal=r->position_step(r->position_context,cmd->position_rad,e->mechanical_position_rad,dt);
    }
    if(cmd->mode==MOTOR_CURRENT)r->target.q=cmd->iq_a;
    else if((cmd->mode==MOTOR_SPEED || cmd->mode==MOTOR_POSITION) && (e->capabilities&CAP_SPEED)){
        float previous=r->speed_reference_rad_s;
        bool entering=r->speed.entering;
        r->speed_reference_rad_s=Math_SlewStep(r->speed_reference_rad_s,goal,r->ramp*dt);
        SpeedController_TrackAppliedOutput(&r->speed,applied_iq);
        r->target.q=SpeedController_Step(&r->speed,r->speed_reference_rad_s,e->mechanical_speed_rad_s,iq,dt);
        if(!entering && r->speed.config.ramp_feedforward && r->speed.config.type==SPEED_CTRL_LADRC){
            float weight=Math_Clamp(r->age_s/.010f,0,1);
            r->target.q+=RampFeedforward_Current(r->speed_reference_rad_s-previous,dt,
                                                  r->speed.config.input_gain_rad_s2_per_a,weight);
        }
    }else return Module_Result(MODULE_FAILED,RESOURCE_UNAVAILABLE,MC_COMMAND_INVALID);
    r->age_s+=dt;
    if(r->release_id)
        r->release_id=!MotorReference_ReleaseId(&r->target.d,cmd->id_a,r->release_rate,dt);
    else r->target.d=cmd->id_a;
    if(!isfinite(r->target.q+r->target.d))return Module_Result(MODULE_FAILED,INTERNAL_FAILURE,MC_MATH_ERROR);
    return Module_Result(MODULE_OK,FAILURE_NONE,MC_OK);
}
