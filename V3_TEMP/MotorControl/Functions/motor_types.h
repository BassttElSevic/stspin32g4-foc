#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H
#include "current_sensing.h"
#include "foc.h"
#include "hso_observer.h"
#include "hso_blend_window.h"
#include "if_field.h"
#include "motor_command.h"
#include "protection.h"
#include "speed_controller.h"

typedef enum { MC_OK,MC_BAD_CONFIG,MC_CURRENT_INVALID,MC_CURRENT_LIMIT,MC_SPEED_LIMIT,
 MC_ROTOR_INVALID,MC_POSITION_INVALID,MC_BUS_INVALID,MC_MATH_ERROR,MC_COMMAND_INVALID,
 MC_ALIGNMENT_TIMEOUT,MC_CURRENT_POLARITY,MC_OBSERVER_NOT_CONVERGED,MC_OBSERVER_LOST,
 MC_PHASE_VOLTAGE_INVALID,MC_PWM_DEADLINE,MC_TEST_TIMEOUT,
 MC_PWM_INVALID_DUTY,MC_PWM_UNAVAILABLE,MC_STOP_COAST } MotorStatus_t;
typedef enum { MC_STOPPED,MC_ALIGN,MC_REVUP,MC_BLEND,MC_RUN } MotorPhase_t;
/* Read under the control critical section with the other live telemetry. */
typedef struct { DQ_t reference_a; float electrical_speed_rad_s; } MotorMonitor_t;
#ifdef SWD_BENCH
typedef struct {
    MotorPhase_t phase;
    float flux_wb,speed_rad_s,baseline_rad_s,invalid_s;
    ObserverStatus_t verdict;
} MotorQualification_t;
#endif
typedef struct {
    uint8_t pole_pairs;
    float resistance_ohm,ld_h,lq_h,flux_linkage_wb,maximum_current_a,maximum_speed_rad_s;
} MotorConfig_t;
typedef struct {
    float alignment_current_a,align_ramp_s,align_min_s,align_stable_s,align_timeout_s,align_tolerance_a;
    float revup_id_a,revup_iq_a,revup_current_s,revup_speed_s,revup_ceiling_rad_s;
    float revup_timeout_s,if_extra_wait_s,handoff_stable_s,blend_s;
    HsoHandoffConfig_t hso_handoff;
    float handoff_id_release_a_per_s;
    int8_t direction;
} MotorStartupConfig_t;
typedef struct {
    MotorConfig_t motor;
    MotorStartupConfig_t startup;
    FocConfig_t foc;
    CurrentSamplingConfig_t sampling;
    SpeedControllerConfig_t speed_control;
    ProtectionConfig_t protection;
    HsoConfig_t hso;
    float current_period_s,current_bandwidth_hz,speed_ramp_rad_s2;
    uint32_t tick_hz;
    float observer_period_s;
    uint8_t observer_stride;
} MotorControlConfig_t;

typedef struct { float theta_e,omega_e; uint32_t tick,sequence; bool valid; } ElectricalReference_t;
typedef struct { ElectricalReference_t rotor; DQ_t reference_a; bool tracking; } ControlReference_t;
/* Last startup current and command at current_tick; voltage is the applied
 * fundamental in the stationary frame, with the startup carrier excluded. */
typedef struct {
    PhaseCurrent_t current_a;
    DQ_t reference_a;
    AlphaBeta_t fundamental_v;
    float startup_angle_rad;
    uint32_t current_tick, voltage_latch_tick, source_sequence, pwm_effective_epoch;
    float startup_speed_e_rad_s;
    bool angle_polarity_resolved, can_resume;
} StartupHandover_t;
typedef enum { REF_OBSERVER,REF_ALIGNMENT,REF_CURRENT_FREQUENCY } ReferenceSource_t;
typedef struct {
    MotorPhase_t phase;
    ControlReference_t reference; /* Observer or blended reference for this plan. */
    ReferenceSource_t reference_source;
    uint8_t stride;
    int8_t direction;
    bool sample_voltage,align_window,advance_if;
    bool startup_fast, auxiliary_sampling, observer_fast, active_excitation;
    uint32_t effective_epoch;
    float alignment_id_a,mechanical_speed_rad_s,speed_reference_rad_s;
    IfRamp_t imposed_field;
} ControlPlan_t;

typedef struct {
    uint32_t current_tick,sequence,epoch;
    PhaseCurrent_t current;
    TerminalInput_t terminal;
    float bus_voltage_v;
    bool voltage_valid,has_if;
    IfCommand_t field;
} MotorFeedback_t;
typedef struct {
    FocOutput_t foc;
    PhaseCurrent_t current_a;
    DQ_t applied_reference_a;
    float speed_reference_rad_s,mechanical_speed_rad_s,electrical_angle_rad;
    bool electrical_angle_valid,valid;
} MotorOutput_t;
#endif
