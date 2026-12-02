#include "motor_registry.h"
#include "start_if.h"
#include "hso_module.h"
#ifdef ROTATING_HFI
#include "start_hfi.h"
#endif
#ifdef CONTINUOUS_HFI
#include "hfi_observer.h"
#endif
#include <math.h>
static const StartupDescriptor_t *const starters[]={&StartIf_Descriptor,
#ifdef ROTATING_HFI
    &StartHfi_Descriptor,
#endif
};
static const ObserverDescriptor_t *const observers[]={&Hso_Descriptor,
#ifdef CONTINUOUS_HFI
    &Hfi_Descriptor
#endif
};

bool MotorRegistry_FromWire(MotorAngleSource_t source,MotorSelectionConfig_t *s)
{
    if(!s)return false;
    *s=(MotorSelectionConfig_t){.observer=OBS_HSO,.run_modes=(1u<<MOTOR_CURRENT)|(1u<<MOTOR_SPEED),
                                .available_inputs=INPUT_PHASE|INPUT_BUS};
    switch(source){
    case ANGLE_HSO:s->startup=START_IF;s->profile=ANGLE_BLEND;return true;
#ifdef ROTATING_HFI
    case ANGLE_ROTATING_HFI:s->startup=START_HFI;s->profile=DIRECT_MATCH;return true;
#endif
#ifdef CONTINUOUS_HFI
    case ANGLE_HFI_CONTINUOUS:
        s->startup=START_HFI;s->observer=OBS_HFI;s->profile=DIRECT_MATCH;
        s->run_modes=1u<<MOTOR_CURRENT;return true;
#endif
    default:return false;
    }
}

MotorStatus_t MotorRegistry_Resolve(const MotorSelectionConfig_t *s,const MotorControlConfig_t *c,ResolvedMotorModules_t *out)
{
    if(!s||!c||!out)return MC_BAD_CONFIG;
    *out=(ResolvedMotorModules_t){0};
    const StartupDescriptor_t *a=NULL;
    const ObserverDescriptor_t *b=NULL;
    for(unsigned i=0;i<sizeof starters/sizeof *starters;i++)if(starters[i]->id==s->startup)a=starters[i];
    for(unsigned i=0;i<sizeof observers/sizeof *observers;i++)if(observers[i]->id==s->observer)b=observers[i];
    if(!a||!b||!s->run_modes||(s->run_modes&~7u)||(unsigned)s->profile>DIRECT_MATCH ||
       !(a->profiles&b->profiles&(1u<<s->profile)) ||
       !b->ops->start || !b->ops->stop || !(b->execution_mask&(EXEC_FAST|EXEC_MEASUREMENT)) ||
       ((b->execution_mask&EXEC_FAST) && !b->ops->fast && !b->ops->excitation) ||
       (b->ops->excitation && (!(b->execution_mask&EXEC_FAST) || !b->ops->excitation->prepare ||
                                !b->ops->excitation->on_applied)) ||
       ((b->execution_mask&EXEC_MEASUREMENT) && !b->ops->measurement) ||
       (!(b->execution_mask&EXEC_MEASUREMENT) && !b->ops->read_estimate) ||
       (a->requires_seed && (!b->supports_seed || !b->ops->seed)) ||
       (a->required_inputs&~s->available_inputs) ||
       (b->inputs&~(s->available_inputs|a->supplied_inputs)) || !(b->capabilities&CAP_ANGLE) ||
       ((s->run_modes&(1u<<MOTOR_SPEED)) && !(b->capabilities&CAP_SPEED)) ||
       ((s->run_modes&(1u<<MOTOR_POSITION)) && (!s->position_controller || !(b->capabilities&CAP_POSITION))))
        return MC_BAD_CONFIG;
    if(!c->motor.pole_pairs || !c->tick_hz || !(c->observer_period_s>0) || !(c->current_period_s>0) ||
       !(c->protection.loss_s>0) ||
       !(isfinite(c->startup.handoff_id_release_a_per_s) && c->startup.handoff_id_release_a_per_s>=0) ||
       (a->config_valid && !a->config_valid(c)) || (b->config_valid && !b->config_valid(c)) ||
       c->observer_stride<2 || (c->observer_stride&(c->observer_stride-1u)))return MC_BAD_CONFIG;
    out->startup=a;
    out->observer=b;
    out->profile=(HandoverProfile_t){.method=s->profile,.preserve_current_vector=true,
        /* The smooth blend drives the same FOC PI right through the transition.
         * A carrier starter relinquishes a private current loop and needs a voltage match. */
        .match_foc_voltage=s->profile==DIRECT_MATCH,.match_run_output=true,
        .retain_excitation=b->ops->excitation!=NULL};
    if(s->profile==ANGLE_BLEND){
        out->profile.qualification_s=c->startup.handoff_stable_s;
        out->profile.blend_s=c->startup.blend_s;
#if defined(ROTATING_HFI) && !defined(IF_HSO_BASELINE_MODEL_SPEED)
        out->profile.blend_model_speed=true;
#endif
    }
    return MC_OK;
}
