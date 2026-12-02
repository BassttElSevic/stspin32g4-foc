#pragma once
#include "motor_registry.h"
#include "motor_run.h"
#include "failure_policy.h"

typedef struct {
    MotorControlConfig_t config;
    CurrentSensing_t current_sensing;
    Foc_t foc;
    MotorRun_t run;
    MotorCommand_t command;
    MotorSupervisorState_t state;
    ResolvedMotorModules_t modules;
    FailurePolicy_t policy;
    FailureBudget_t budget[3];
    RotorEstimate_t estimate;
    /* Written by the measurement task, read by the preempting startup IRQ. */
    RotorEstimate_t fast_snapshot[2];
    unsigned snapshot_version;
    ControlReference_t reference;
    ModuleResult_t last_failure;
    uint32_t last_group_tick, effective_epoch, handover_sequence, handover_tick;
    float stable_s, blend_fraction;
    int direction;
    unsigned allowed_modes;
    bool have_group, ready_to_commit, output_limited;
} MotorControl_t;

MotorStatus_t MotorSupervisor_Init(MotorControl_t *m,const MotorControlConfig_t *config,FailurePolicy_t policy);
MotorStatus_t MotorSupervisor_Start(MotorControl_t *m,const MotorSelectionConfig_t *selection);
MotorStatus_t MotorSupervisor_SetCommand(MotorControl_t *m,const MotorCommand_t *command,float applied_iq);
MotorStatus_t MotorSupervisor_MediumStep(MotorControl_t *m,float measured_iq,float applied_iq,float dt,uint32_t now);
MotorStatus_t MotorSupervisor_ObserverStep(MotorControl_t *m,const MotorFeedback_t *sample,ObserverInput_t *aux);
MotorStatus_t MotorSupervisor_FastStep(MotorControl_t *m,const StartupFastInput_t *in,ActuationRequest_t *out);
void MotorSupervisor_OnApplied(MotorControl_t *m,const StartupFastInput_t *in,const ActuationRequest_t *req,AppliedActuation_t *out);
bool MotorSupervisor_AuxPending(const MotorControl_t *m);
bool MotorSupervisor_ReadAux(const MotorControl_t *m,ObserverInput_t *out);
MotorStatus_t MotorSupervisor_CommitHandover(MotorControl_t *m,const StartupHandover_t *applied);
void MotorSupervisor_MakePlan(const MotorControl_t *m,ControlPlan_t *plan);
MotorPhase_t MotorSupervisor_GetPhase(const MotorControl_t *m);
MotorStatus_t MotorSupervisor_SoftOverspeed(MotorControl_t *m,uint32_t now);
void MotorSupervisor_Stop(MotorControl_t *m);
