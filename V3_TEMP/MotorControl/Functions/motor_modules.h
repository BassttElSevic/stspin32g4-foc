#pragma once
#include "motor_types.h"
#include <stddef.h>

/* Control angles are electrical radians. Observer feedback to RUN is mechanical
 * rad/s. Tick and epoch are respectively the board clock and the UEV count. */
typedef enum { MODULE_OK, MODULE_WAITING, MODULE_DEGRADED, MODULE_FAILED } ModuleStatus_t;
typedef enum {
    FAILURE_NONE, INPUT_INVALID, INPUT_STALE, ESTIMATE_INVALID, TRACKING_LOST,
    SOFT_OVERSPEED, STARTUP_TIMEOUT, HANDOVER_REJECTED, RESOURCE_UNAVAILABLE, INTERNAL_FAILURE
} ModuleFailure_t;
typedef struct {
    ModuleStatus_t status;
    ModuleFailure_t failure;
    MotorStatus_t detail_code;
    uint32_t source_sequence, event_tick;
} ModuleResult_t;
static inline ModuleResult_t Module_Result(ModuleStatus_t s, ModuleFailure_t f, MotorStatus_t d)
{
    return (ModuleResult_t){.status=s, .failure=f, .detail_code=d};
}
enum { CAP_ANGLE=1u, CAP_SPEED=2u, CAP_POSITION=4u };
enum { INPUT_PHASE=1u, INPUT_AUX=2u, INPUT_ENCODER=4u, INPUT_BUS=8u };
enum { EXEC_MEASUREMENT=1u, EXEC_FAST=2u };
typedef enum { STOPPED, STARTING, HANDOVER, RUN, STOPPING } MotorSupervisorState_t;
typedef enum { ANGLE_BLEND, DIRECT_MATCH } HandoverMethod_t;
typedef struct {
    HandoverMethod_t method;
    float qualification_s, blend_s;
    bool preserve_current_vector, match_foc_voltage, match_run_output, blend_model_speed, retain_excitation;
} HandoverProfile_t;
typedef struct {
    float electrical_angle_rad, mechanical_speed_rad_s, mechanical_position_rad;
    uint32_t measurement_tick, sequence, capabilities;
    bool valid, alignment_ready, plateau_ready, hold_handover;
    ModuleResult_t result;
    float flux_wb; /* Optional electrical evidence from an estimator. */
} RotorEstimate_t;
typedef struct {
    TerminalInput_t terminal;
    uint32_t valid_mask, measurement_tick, source_sequence;
    float bus_voltage_v, encoder_position_rad, seed_angle_rad, baseline_rad_s, dt_s;
    int direction;
    bool align, update_zero, plateau, seed, forced, handover, allow_reverse;
    /* Startup provides the model speed and qualifies this provisional result. */
    bool startup_qualifies;
} ObserverInput_t;
typedef struct {
    const MotorControlConfig_t *config;
    const MotorCommand_t *command;
    const RotorEstimate_t *estimate;
    const HandoverProfile_t *handover;
} StartupInput_t;
typedef struct {
    ControlPlan_t plan;
    bool ready_for_handover, can_resume;
} StartupOutput_t;
typedef struct {
    PhaseCurrent_t current;
    uint32_t epoch, tick, latch_tick, sequence;
    float bus_v;
    PhaseVoltageAperture_t aperture;
} StartupFastInput_t;
typedef enum { CURRENT_REFERENCE, FINAL_DUTY } ActuationKind_t;
typedef struct {
    ActuationKind_t kind;
    DutyABC_t duty;
    unsigned carrier_slot;
} ActuationRequest_t;
typedef struct {
    StartupHandover_t frame;
    MotorOutput_t output;
} AppliedActuation_t;
/* Optional per-frame actuation by an observer, active only in common RUN.
 * Output feedback is the fundamental current at current_tick. The two
 * methods run in the same IRQ, with the sole PWM submit between them. */
typedef struct {
    PhaseCurrent_t fundamental_a;
    uint32_t current_tick;
    FocExcitation_t voltage;
    float minimum_id_a,maximum_iq_a;
} ObserverExcitation_t;
typedef struct {
    bool (*prepare)(const StartupFastInput_t *,ObserverExcitation_t *);
    void (*on_applied)(const StartupFastInput_t *);
} ObserverExcitationOps_t;
typedef struct {
    ModuleResult_t (*start)(const StartupInput_t *);
    ModuleResult_t (*medium)(const StartupInput_t *,float dt,float iq);
    void (*plan)(const StartupInput_t *,StartupOutput_t *);
    void (*prepare_measurement)(const StartupInput_t *,const MotorFeedback_t *,ObserverInput_t *);
    ModuleResult_t (*fast)(const StartupInput_t *,const StartupFastInput_t *,ActuationRequest_t *);
    void (*on_applied)(const StartupInput_t *,const StartupFastInput_t *,const ActuationRequest_t *,AppliedActuation_t *);
    bool (*read_aux)(ObserverInput_t *);
    bool (*aux_pending)(void);
    bool (*accept_estimate)(const StartupInput_t *,const ObserverInput_t *,const RotorEstimate_t *);
    void (*resume)(ModuleFailure_t);
    void (*stop)(uint32_t tick,bool handed_over);
} StartupOps_t;
typedef struct {
    bool (*start)(const MotorControlConfig_t *,const HandoverProfile_t *);
    void (*seed)(float electrical_angle_rad);
    ModuleResult_t (*measurement)(const ObserverInput_t *,RotorEstimate_t *);
    /* The fast producer owns its private state. PendSV reads only a completed
     * estimate when the algorithm runs exclusively in the current interrupt. */
    ModuleResult_t (*fast)(const StartupFastInput_t *);
    ModuleResult_t (*read_estimate)(RotorEstimate_t *);
    void (*stop)(void);
    const ObserverExcitationOps_t *excitation;
} ObserverOps_t;
typedef enum { START_IF, START_HFI, START_PULSE } StartupId_t;
typedef enum { OBS_HSO, OBS_SMO, OBS_ENCODER, OBS_HFI } ObserverId_t;
typedef struct {
    StartupId_t id;
    const StartupOps_t *ops;
    uint32_t required_inputs, supplied_inputs, profiles;
    bool resumable, requires_seed;
    bool (*config_valid)(const MotorControlConfig_t *);
} StartupDescriptor_t;
typedef struct {
    ObserverId_t id;
    const ObserverOps_t *ops;
    uint32_t capabilities, inputs, execution_mask, profiles;
    bool supports_seed;
    bool (*config_valid)(const MotorControlConfig_t *);
} ObserverDescriptor_t;
typedef float (*PositionStep_t)(void *context,float target_rad,float measured_rad,float dt_s);
typedef struct {
    StartupId_t startup;
    ObserverId_t observer;
    HandoverMethod_t profile;
    unsigned run_modes, available_inputs;
    PositionStep_t position_controller;
    void *position_context;
} MotorSelectionConfig_t;
typedef struct {
    const StartupDescriptor_t *startup;
    const ObserverDescriptor_t *observer;
    HandoverProfile_t profile;
} ResolvedMotorModules_t;
typedef MotorCommand_t RunCommand_t;
