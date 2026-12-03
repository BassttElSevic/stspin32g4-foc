#include "system_config.h"
#include "motor_config.h"
#include "sampling_config.h"
#include "control_config.h"
#include "startup_config.h"
#include "board_config.h"
#include "dq_pi_tuner.h"
#include "electrical_conversion.h"
#include "filter_design.h"
#include <math.h>
#include <string.h>
#if !defined(MOTOR_3508) && !defined(COMMISSION_ADC) && !defined(CURRENT_SWEEP)
/* Incremental bridge/winding slope measured with a 0.12 A perturbation;
 * all entries exclude motor Rs. The end knots taper to winding gains. */
#ifdef BOARD_24V
/* MN501-S fixed-field impedance, 60 kHz PWM, 20 kHz control, 22.8 V.
 * Real diagonal of U/I from independent D and Q sweeps, minus winding Rs. */
static const CurrentTrimKnot current_trim_60k[FOC_TRIM_KNOTS]={
    {0,0,0},{0.20f,0,0},{0.30f,1.56f,0.99f},{0.35f,1.56f,0.99f},
    {0.40f,1.56f,0.99f},{0.50f,0,0},{1.50f,0,0}
};
/* Fixed-field measurement at 50 kHz and 22.8 V. Only the 0.35 A operating
 * point is characterized. Return to winding gains outside its neighborhood. */
static const CurrentTrimKnot current_trim_50k[FOC_TRIM_KNOTS]={
    {0,0,0},{0.20f,0,0},{0.30f,1.43f,0.96f},{0.35f,1.43f,0.96f},
    {0.40f,1.43f,0.96f},{0.50f,0,0},{1.50f,0,0}
};
static const CurrentTrimKnot current_trim[FOC_TRIM_KNOTS]={
    {0,0,0},{0.35f,0.853f,0.540f},{0.50f,0.579f,0.625f},{0.65f,0.445f,0.659f},
    {0.80f,0.327f,0.575f},{1.00f,0.213f,0.370f},{1.50f,0,0}
};
#else
static const CurrentTrimKnot current_trim[FOC_TRIM_KNOTS]={
    {0,0,0},{0.35f,0.483f,0.423f},{0.50f,0.323f,0.508f},{0.65f,0.193f,0.353f},
    {0.80f,0.118f,0.203f},{1.00f,0.063f,0.123f},{1.50f,0,0}
};
#endif
#endif

static bool configure_sampling(CurrentSamplingConfig_t *sampling)
{
    const float shunt[3]=SAMPLING_SHUNT_OHM_VALUES,gain[3]=SAMPLING_GAIN_VALUES;
    const int8_t polarity[3]=SAMPLING_POLARITY_VALUES;
#ifdef CURRENT_SWEEP_UV_PAIR
    sampling->channel_count=2;
#else
    sampling->channel_count=3;
#endif
    sampling->location=SAMPLING_LOCATION;
    sampling->adc_resolution_bits=12; sampling->adc_reference_v=SAMPLING_ADC_REFERENCE_V;
    sampling->adc_rail_margin_counts=16;
    sampling->max_common_offset_a=SAMPLING_MAX_COMMON_OFFSET_A;
    sampling->phase_trip_a=MOTOR_PHASE_CURRENT_TRIP_A;
    for (unsigned i=0;i<sampling->channel_count;i++) {
        if (!(shunt[i]>0 && gain[i]>0) || !isfinite(shunt[i]) || !isfinite(gain[i])) return false;
#ifndef COMMISSION_ADC
        /* Bias network and configured PGA determine usable bipolar headroom. */
        float capacity=Electrical_CurrentCapacity(SAMPLING_ZERO_V,SAMPLING_ADC_REFERENCE_V,
            sampling->adc_rail_margin_counts,shunt[i],gain[i]);
        if (!isfinite(capacity) || !(MOTOR_PHASE_CURRENT_TRIP_A<capacity)) return false;
#endif
        sampling->shunt_ohm[i]=shunt[i]; sampling->amplifier_gain[i]=gain[i];
        sampling->polarity[i]=polarity[i]; sampling->phase_for_channel[i]=(PhaseId_t)i;
    }
    return true;
}

bool ProjectConfig_Make(const BoardTiming_t *t,MotorControlConfig_t *c)
{
    if (!t || !c || !t->tick_hz || !(t->sample_period_s>0)) return false;
    memset(c,0,sizeof(*c));
    if (!configure_sampling(&c->sampling)) return false;
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP) || defined(SIX_STEP_JOG)
    /* The bench profiles initialize their own tasks without the motion supervisor or HSO. */
    return true;
#else
#ifdef MOTOR_3508
    if (!(MOTOR_POLE_PAIRS>0 && MOTOR_POLE_PAIRS<=255u) ||
        !(isfinite(MOTOR_NOMINAL_PHASE_R_OHM) && MOTOR_NOMINAL_PHASE_R_OHM>0) ||
        !(isfinite(MOTOR_NOMINAL_LD_H) && MOTOR_NOMINAL_LD_H>0) ||
        !(isfinite(MOTOR_NOMINAL_LQ_H) && MOTOR_NOMINAL_LQ_H>0) ||
        !(isfinite(MOTOR_PHASE_FLUX_WB) && MOTOR_PHASE_FLUX_WB>0) ||
        !(isfinite(MOTOR_MAX_SPEED_RPM) && MOTOR_MAX_SPEED_RPM>0) ||
        !(isfinite(OBSERVER_FLUX_TOLERANCE) && OBSERVER_FLUX_TOLERANCE>0 && OBSERVER_FLUX_TOLERANCE<1) ||
        !(isfinite(OBSERVER_DELTA_RPM) && OBSERVER_DELTA_RPM>0) ||
        !(isfinite(OBSERVER_DELTA_RATIO) && OBSERVER_DELTA_RATIO>=0)) return false;
#endif
    if (!(MOTOR_CURRENT_LIMIT_A>0 && MOTOR_PHASE_CURRENT_TRIP_A>MOTOR_CURRENT_LIMIT_A) ||
        !(CONTROL_BRAKE_MAX_A>=0 && CONTROL_BRAKE_MAX_A<MOTOR_PHASE_CURRENT_TRIP_A) ||
        !(SYSTEM_BUS_MIN_V>0 && SYSTEM_BUS_MAX_V>SYSTEM_BUS_MIN_V) ||
        !(SYSTEM_BUS_MIN_V<CONTROL_BRAKE_TAPER_V && CONTROL_BRAKE_TAPER_V<CONTROL_BRAKE_CUTOFF_V &&
          CONTROL_BRAKE_CUTOFF_V<SYSTEM_BUS_MAX_V) ||
        !(CONTROL_VOLTAGE_LIMIT_V>0) || !isfinite(CONTROL_VOLTAGE_LIMIT_V) ||
        SYSTEM_CAN_NODE_ID<1u || SYSTEM_CAN_NODE_ID>1024u ||
        !MotorCommand_SupportsAngle((MotorAngleSource_t)STARTUP_DEFAULT_ANGLE_SOURCE)) return false;
    c->foc.math.sincos=Board_SinCos;
    c->foc.math.phase=Board_Phase;
    c->current_period_s=t->sample_period_s;
    c->observer_stride=t->driven_observer.stride;
    c->observer_period_s=t->driven_observer.period_s;
    c->tick_hz=t->tick_hz;
    c->speed_ramp_rad_s2=0.10471975512f*CONTROL_HSO_SPEED_RAMP_RPM_S;
    c->current_bandwidth_hz=DQPI_ChooseBandwidth(CONTROL_CURRENT_BANDWIDTH_HZ,t->sample_period_s);
    c->foc.id_pi=(PIConfig_t){CONTROL_CURRENT_KP,CONTROL_CURRENT_KI,t->sample_period_s,
        -CONTROL_VOLTAGE_LIMIT_V,CONTROL_VOLTAGE_LIMIT_V};
    c->foc.iq_pi=c->foc.id_pi;
    if (CONTROL_CURRENT_PI_AUTO_RL) {
        const float bandwidth=c->current_bandwidth_hz;
#ifndef MOTOR_3508
        float carrier=1.0f/t->pwm_period_s;
        if(carrier>=29900.0f && carrier<=30100.0f){
            c->foc.current_trim=current_trim;
#ifdef BOARD_24V
            c->foc.trim_bus_min_v=23.4f;c->foc.trim_bus_max_v=23.6f;
#else
            c->foc.trim_bus_min_v=13.5f;c->foc.trim_bus_max_v=14.8f;
#endif
        }
#ifdef BOARD_24V
        if(carrier>=59900.0f && carrier<=60100.0f &&
           fabsf(1.0f/t->sample_period_s-20000.0f)<50.0f){
            c->foc.current_trim=current_trim_60k;
            c->foc.trim_bus_min_v=22.7f;c->foc.trim_bus_max_v=23.0f;
        }
        if(carrier>=49900.0f && carrier<=50100.0f){
            c->foc.current_trim=current_trim_50k;
            c->foc.trim_bus_min_v=22.7f;c->foc.trim_bus_max_v=23.0f;
        }
#endif
        c->foc.trim_bandwidth_rad_s=6.28318530718f*bandwidth;
#endif
        if (!DQPI_Tune(MOTOR_NOMINAL_PHASE_R_OHM,MOTOR_NOMINAL_LD_H,MOTOR_NOMINAL_LQ_H,
                       bandwidth,t->sample_period_s,CONTROL_VOLTAGE_LIMIT_V,
                       &c->foc.id_pi,&c->foc.iq_pi)) return false;
    }
    c->foc.modulation_limit=t->modulation_limit;
    c->foc.voltage_limit_v=CONTROL_VOLTAGE_LIMIT_V;
    c->motor=(MotorConfig_t){.pole_pairs=MOTOR_POLE_PAIRS,
        .resistance_ohm=MOTOR_NOMINAL_PHASE_R_OHM,.ld_h=MOTOR_NOMINAL_LD_H,.lq_h=MOTOR_NOMINAL_LQ_H,
        .flux_linkage_wb=MOTOR_PHASE_FLUX_WB,.maximum_current_a=MOTOR_CURRENT_LIMIT_A,
        .maximum_speed_rad_s=MOTOR_SPEED_LIMIT_RAD_S};
    const SlidingSpeedConfig smc={
        .switching_a=CONTROL_SMC_SWITCH_A,.boundary_rad_s=CONTROL_SMC_BOUNDARY_RAD_S,
        .lead_s=CONTROL_SMC_LEAD_S,.acceleration_filter_s=CONTROL_SMC_ACCEL_FILTER_S,
        .load_rate_a_s=CONTROL_SMC_LOAD_RATE_A_S,.load_limit_a=CONTROL_SMC_LOAD_LIMIT_A};
    const float speed_pi_limit=fmaxf(MOTOR_CURRENT_LIMIT_A,CONTROL_BRAKE_MAX_A);
    const PIConfig_t speed_pi={CONTROL_SPEED_KP,CONTROL_SPEED_KI,SYSTEM_MEDIUM_PERIOD_S,
        -speed_pi_limit,speed_pi_limit};
    c->speed_control=(SpeedControllerConfig_t){
#ifdef IF_HSO_RAMP_FF_TRIAL
        .ramp_feedforward=true,
#endif
        .type=SPEED_CONTROLLER_TYPE, .pid={.pi=speed_pi,.kd_s=CONTROL_SPEED_KD_S,.derivative_filter_tau_s=CONTROL_SPEED_D_FILTER_S}, .smc=smc,
        .ladrc_bandwidth_hz=CONTROL_BENCH_LADRC_BANDWIDTH_HZ,
        .eso_bandwidth_hz=CONTROL_BENCH_ESO_BANDWIDTH_HZ,
        .input_gain_rad_s2_per_a=CONTROL_BENCH_ESO_B0_RAD_S2_PER_A};
    c->protection=(ProtectionConfig_t){
        .phase_trip_a=MOTOR_PHASE_CURRENT_TRIP_A,.bus_min_v=SYSTEM_BUS_MIN_V,.bus_max_v=SYSTEM_BUS_MAX_V,
        .brake_max_a=CONTROL_BRAKE_MAX_A,.brake_taper_v=CONTROL_BRAKE_TAPER_V,.brake_cutoff_v=CONTROL_BRAKE_CUTOFF_V,
        .flux_relative_tolerance=OBSERVER_FLUX_TOLERANCE,
        .run_speed_window={OBSERVER_DELTA_RPM*0.10471975512f,OBSERVER_DELTA_RATIO},
        .loss_s=STARTUP_LOSS_TIMEOUT_S};
    c->hso=(HsoConfig_t){.dt_s=c->observer_period_s,.tick_hz=c->tick_hz,
        .resistance_ohm=MOTOR_NOMINAL_PHASE_R_OHM,.inductance_h=MOTOR_NOMINAL_LD_H,.phase_flux_wb=MOTOR_PHASE_FLUX_WB,
        .maximum_electrical_speed_rad_s=1.25f*MOTOR_POLE_PAIRS*MOTOR_SPEED_LIMIT_RAD_S,
        .maximum_current_a=1.4f*MOTOR_PHASE_CURRENT_TRIP_A,.maximum_voltage_v=SYSTEM_BUS_MAX_V,
        .terminal_tau_s=t->terminal_filter_tau_s,.speed_lp_hz=CONTROL_HSO_SPEED_LP_HZ};
    if(!(STARTUP_IF_ACCEL_RPM_S>0))return false;
    const float ramp=STARTUP_IF_HANDOFF_RPM/STARTUP_IF_ACCEL_RPM_S;
    c->startup=(MotorStartupConfig_t){
        .alignment_current_a=STARTUP_ALIGN_CURRENT_A,.align_ramp_s=STARTUP_ALIGN_RAMP_S,
        .align_min_s=STARTUP_ALIGN_MIN_S,.align_stable_s=STARTUP_ALIGN_STABLE_S,
        .align_timeout_s=STARTUP_ALIGN_TIMEOUT_S,.align_tolerance_a=STARTUP_ALIGN_TOLERANCE_A,
        .revup_id_a=STARTUP_IF_ID_A,.revup_iq_a=STARTUP_IF_IQ_A,.revup_speed_s=ramp,
        .revup_current_s=fminf(STARTUP_REVUP_CURRENT_RAMP_S,ramp),
        .revup_ceiling_rad_s=0.10471975512f*STARTUP_IF_HANDOFF_RPM,.revup_timeout_s=STARTUP_IF_TIMEOUT_S,
        .if_extra_wait_s=STARTUP_IF_EXTRA_WAIT_S,.handoff_stable_s=STARTUP_IF_STABLE_S,
        .blend_s=STARTUP_IF_BLEND_S,.handoff_id_release_a_per_s=STARTUP_IF_ID_RELEASE_A_PER_S,
        .hso_handoff={
            .speed_window={STARTUP_IF_HSO_SPEED_DELTA_RPM*0.10471975512f,STARTUP_IF_HSO_SPEED_DELTA_RATIO},
            .blend_margin_rad_s=STARTUP_IF_HSO_BLEND_MARGIN_RPM*0.10471975512f,
            .blend_hold_s=STARTUP_IF_HSO_BLEND_HOLD_MS*0.001f},
        .direction=STARTUP_DIRECTION};
    return true;
#endif
}

PlatformStatus_t ProjectConfig_Configure(BoardTiming_t *timing,MotorControlConfig_t *motor,TimingStatus_t *status)
{
    if (!status) return PLATFORM_BAD_CONFIG;
    *status=TIMING_NOT_SOLVED;
    if (!timing || !motor) return PLATFORM_BAD_CONFIG;
    uint32_t timer_hz,adc_hz;
    if (!Board_ReadTimingClocks(&timer_hz,&adc_hz)) {
        *status=TIMING_INVALID_CLOCK;
        return PLATFORM_BAD_CONFIG;
    }
    *status=Board_SolveTiming(timer_hz,adc_hz,BOARD_PWM_FREQUENCY_HZ,CONTROL_MODULATION_LIMIT,timing);
    if (*status!=TIMING_SOLVED) return PLATFORM_BAD_CONFIG;
    const PlatformStatus_t board=Board_Configure(timing);
    if (board!=PLATFORM_OK) return board;
    return ProjectConfig_Make(timing,motor)?PLATFORM_OK:PLATFORM_BAD_CONFIG;
}


TimingStatus_t Board_SolveTiming(uint32_t timer,uint32_t adc,uint32_t pwm,float cap,BoardTiming_t *out)
{
    return Board_SolveTimingWithStride(timer,adc,pwm,cap,CONTROL_HSO_FRAME_STRIDE,out);
}
PlatformStatus_t Board_CalculateTiming(uint32_t timer,uint32_t adc,uint32_t pwm,float cap,BoardTiming_t *out)
{
    return Board_SolveTiming(timer,adc,pwm,cap,out)==TIMING_SOLVED?PLATFORM_OK:PLATFORM_BAD_CONFIG;
}
