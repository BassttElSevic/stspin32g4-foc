#include "hfi_observer.h"
#ifdef CONTINUOUS_HFI
#include "hfi_carrier.h"
#include "rotating_hfi_config.h"
#include <math.h>

static const MotorControlConfig_t *config;
static uint32_t current_centre_delay;
static float max_electrical_speed;
volatile struct {
    uint32_t first_epoch,first_frame,windows,valid_windows,last_tick,last_sequence;
    float drive_v;
} active_hfi_witness;

static bool start(const MotorControlConfig_t *c,const HandoverProfile_t *profile)
{
    if(!profile->retain_excitation)return false;
    config=c;
    current_centre_delay=(uint32_t)(1.5f*c->current_period_s*c->tick_hz+0.5f);
    max_electrical_speed=RHFI_RUN_MAX_RPM*0.10471975512f*c->motor.pole_pairs;
    active_hfi_witness=(typeof(active_hfi_witness)){0};
    return true;
}

static bool prepare(const StartupFastInput_t *in,ObserverExcitation_t *out)
{
    HfiTracking_t *state=HfiTracking_Instance();
    if(!config || state->frame<4u || !HfiTracking_AcceptFrame(state,in->epoch))return false;
    const unsigned slot=state->frame&3u;
    *out=(ObserverExcitation_t){
        .fundamental_a=HfiTracking_Mean(state,in->current),
        .current_tick=in->tick-current_centre_delay,
        .voltage={.voltage_v=HfiCarrier_Vector(slot,state->drive),.reserve_v=state->drive},
        .minimum_id_a=RHFI_TRACK_BIAS_A,.maximum_iq_a=RHFI_RUN_MAX_IQ_A
    };
    return true;
}

static void applied(const StartupFastInput_t *in)
{
    HfiTracking_t *state=HfiTracking_Instance();
    if(!active_hfi_witness.first_frame){
        active_hfi_witness.first_epoch=in->epoch;
        active_hfi_witness.first_frame=state->frame;
    }
    const unsigned slot=state->frame++&3u;
    const float dt=config->current_period_s;
    HfiCarrierResult res=HfiCarrier_Sample(&state->probe,slot,in->current,&in->aperture,
                                          dt,config->motor.resistance_ohm,true);
    if(slot!=3u)return;
    HfiTracking_AdjustDrive(state,res.ripple_peak_a);
    bool valid=HfiCarrier_UpdateTrack(&state->track,res,4.0f*dt,RHFI_TRACK_BANDWIDTH_RAD_S);
    const uint32_t tick=in->tick-current_centre_delay;
    HfiTracking_Publish(state,tick,in->sequence,valid);
    ++active_hfi_witness.windows;
    active_hfi_witness.valid_windows+=valid;
    active_hfi_witness.last_tick=tick;active_hfi_witness.last_sequence=in->sequence;
    active_hfi_witness.drive_v=state->drive;
}

static ModuleResult_t read_estimate(RotorEstimate_t *out)
{
    HfiTrackSample_t pose;
    if(!HfiTracking_Read(HfiTracking_Instance(),&pose) || !pose.qualified)
        return out->valid ? Module_Result(MODULE_DEGRADED,ESTIMATE_INVALID,MC_OBSERVER_LOST)
                          : Module_Result(MODULE_WAITING,FAILURE_NONE,MC_OK);
    if(!isfinite(pose.angle_rad) || !isfinite(pose.speed_e_rad_s))
        return Module_Result(MODULE_FAILED,TRACKING_LOST,MC_OBSERVER_LOST);
    if(fabsf(pose.speed_e_rad_s)>max_electrical_speed)
        return (ModuleResult_t){MODULE_FAILED,SOFT_OVERSPEED,MC_SPEED_LIMIT,pose.sequence,pose.tick};
    out->electrical_angle_rad=pose.angle_rad;
    out->mechanical_speed_rad_s=pose.speed_e_rad_s/config->motor.pole_pairs;
    out->measurement_tick=pose.tick;
    out->sequence=pose.sequence;
    out->capabilities=CAP_ANGLE;
    out->valid=true;
    return Module_Result(MODULE_OK,FAILURE_NONE,MC_OK);
}
static void stop(void){config=NULL;}

static bool config_valid(const MotorControlConfig_t *c)
{
    return c->motor.maximum_current_a>hypotf(RHFI_TRACK_BIAS_A,RHFI_RUN_MAX_IQ_A);
}
static const ObserverExcitationOps_t excitation={.prepare=prepare,.on_applied=applied};
static const ObserverOps_t ops={.start=start,.read_estimate=read_estimate,.stop=stop,.excitation=&excitation};
/* Only electrical angle is qualified for closed-loop commands. The tracker
 * velocity is published for angle projection and bench telemetry. */
const ObserverDescriptor_t Hfi_Descriptor={OBS_HFI,&ops,CAP_ANGLE,INPUT_PHASE|INPUT_BUS,EXEC_FAST,
                                           1u<<DIRECT_MATCH,false,config_valid};
#endif
