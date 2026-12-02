#include "hso_module.h"
#include <math.h>

/* The vendor backend is single-instance. Its state survives the change of
 * measurement source at handover. Only start/stop own its lifetime. */
static struct {
    const MotorControlConfig_t *config;
    ProtectionContext_t health;
    bool plateau_seeded;
} observer;

static bool start(const MotorControlConfig_t *c,const HandoverProfile_t *profile)
{
    (void)profile;
    observer=(typeof(observer)){.config=c};
    return HsoObserver_Init(&c->hso);
}
static ModuleResult_t result(ModuleStatus_t s,ModuleFailure_t f,MotorStatus_t detail,const ObserverInput_t *in)
{
    return (ModuleResult_t){s,f,detail,in->source_sequence,in->measurement_tick};
}
static ModuleResult_t measurement(const ObserverInput_t *in,RotorEstimate_t *e)
{
    const MotorControlConfig_t *c=observer.config;
    HsoResult_t raw={0};
    bool sampled=(in->valid_mask&INPUT_PHASE)!=0;
    e->hold_handover=false;
    if(in->align){
        if(in->update_zero && sampled)HsoObserver_AlignmentSample(in->terminal.voltage_v,in->terminal.current_a);
        e->alignment_ready=HsoObserver_AlignmentReady();
        return result(MODULE_WAITING,FAILURE_NONE,MC_OK,in);
    }
    if(in->startup_qualifies){
        if(!sampled || !HsoObserver_Step(&in->terminal,&raw))
            return result(MODULE_WAITING,FAILURE_NONE,MC_OK,in);
    }else{
        if(in->plateau && sampled){
            e->plateau_ready=HsoObserver_PlateauSample(&in->terminal);
            if(e->plateau_ready && !observer.plateau_seeded){
                HsoObserver_SeedAngle(in->seed_angle_rad);
                observer.plateau_seeded=true;
            }
        }
        bool ok=sampled && HsoObserver_Step(&in->terminal,&raw);
        float speed=raw.speed_rad_s/c->motor.pole_pairs;
        int direction=in->direction;
        if(in->allow_reverse && speed*direction<0 && fabsf(in->baseline_rad_s)<=c->protection.run_speed_window.absolute_rad_s)
            direction=-direction;
        ObserverStatus_t q=ObserverQuality_Check(&observer.health,ok,raw.flux_wb,speed,c->motor.flux_linkage_wb,
            in->baseline_rad_s,direction,in->dt_s,&c->protection,
            in->forced?c->startup.hso_handoff.speed_window:c->protection.run_speed_window);
        if(q!=OBS_VALID){
            e->hold_handover=in->handover && HsoBlend_MayCoast(q,observer.health.invalid_s,ok,raw.flux_wb,
                speed,c->motor.flux_linkage_wb,in->baseline_rad_s,direction,in->dt_s,&c->protection,&c->startup.hso_handoff);
            if(q==OBS_LOST && !in->forced)return result(MODULE_FAILED,TRACKING_LOST,MC_OBSERVER_LOST,in);
            return result(MODULE_DEGRADED,sampled?ESTIMATE_INVALID:INPUT_INVALID,MC_OBSERVER_LOST,in);
        }
    }
    e->electrical_angle_rad=raw.angle_rad;
    e->mechanical_speed_rad_s=raw.speed_rad_s/c->motor.pole_pairs;
    e->flux_wb=raw.flux_wb;
    e->measurement_tick=raw.measurement_tick;
    e->sequence=in->source_sequence;
    e->capabilities=CAP_ANGLE|CAP_SPEED;
    e->valid=true;
    return result(MODULE_OK,FAILURE_NONE,MC_OK,in);
}
static const ObserverOps_t ops={.start=start,.seed=HsoObserver_SeedAngle,.measurement=measurement,.stop=HsoObserver_Stop};
static bool config_valid(const MotorControlConfig_t *c)
{
    return HsoHandoff_ConfigValid(&c->startup.hso_handoff,c->protection.loss_s);
}
const ObserverDescriptor_t Hso_Descriptor={OBS_HSO,&ops,CAP_ANGLE|CAP_SPEED,INPUT_PHASE,EXEC_MEASUREMENT,
                                          (1u<<ANGLE_BLEND)|(1u<<DIRECT_MATCH),true,config_valid};
