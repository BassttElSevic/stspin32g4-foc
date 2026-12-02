#ifndef TIMING_SOLVER_H
#define TIMING_SOLVER_H
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TIMING_NOT_SOLVED,
    TIMING_SOLVED,
    TIMING_INVALID_CLOCK,
    TIMING_FREQUENCY_RANGE,
    TIMING_INVALID_CONSTRAINTS,
    TIMING_COUNTER_RANGE,
    TIMING_DEADTIME_RANGE,
    TIMING_CURRENT_WINDOW,
    TIMING_VOLTAGE_GRID,
    TIMING_CONTROL_BUDGET,
    TIMING_OBSERVER_STRIDE
} TimingStatus_t;

typedef struct {
    float period_s;
    /* Max sample age at dispatch, Iq fallback age, and hard angle age limit. */
    uint32_t input_deadline_ticks,soft_age_ticks,hard_age_ticks;
    uint8_t stride,group_mask,latest_group_lag_frames;
} ObservationTiming_t;

enum { ADC_VOLTAGE_SWEEP_SLOTS=32, ADC_VOLTAGE_MAX_SCANS=16, BOARD_CONTROL_DIVIDER_MAX=8 };
typedef struct {
 uint32_t tick_hz,pwm_timer_hz,pwm_arr,pwm_psc,pwm_rcr,pwm_period_ticks,control_divider,control_ticks;
 uint32_t tim3_arr,tim3_cc4;
 uint32_t current_hold_offsets[3],current_reference_ticks,current_ready_ticks; /* Average aperture centers. */
 /* Normal grid centroid and its nominal age at the next epoch's current reference. */
 uint32_t terminal_reference_ticks,paired_voltage_age_ticks,carrier_voltage_reference_ticks;
 uint32_t quiet_ticks,commit_deadline_ticks,fast_budget_ticks,fast_margin_ticks,ticks_per_ms;
 ObservationTiming_t single_observer,driven_observer;
 uint32_t phase_ccr,phase_trigger_ticks,bus_trigger_ticks,max_phase_ccr;
 uint32_t adc_sequence_ticks,current_reference_offset,commit_guard_ticks,deadtime_dtg;
 float pwm_period_s,sample_period_s,modulation_limit,deadtime_s,seconds_per_tick;
 float voltage_delay_s,recent_voltage_weight,vbus_volts_per_count,vbus_filter_tau_s;
 uint32_t terminal_samples_per_pwm,terminal_first_ticks,terminal_stride_ticks,terminal_scan_ticks,terminal_rank_ticks,terminal_hold_ticks;
 uint32_t terminal_sweep_start_ticks;
 float terminal_volts_per_count,terminal_filter_tau_s;
 bool phase_falling,carrier_frame_enabled;
 bool current_on_tim3; /* Rolling voltage grid: one injected CC4 match per FOC frame. */
 uint8_t terminal_phase_count;
 uint8_t terminal_scans_per_control; /* Actual length of each DMA half-bank. */
 uint8_t current_oversampling; /* Number of conversions averaged by each injected rank. */
} BoardTiming_t;

typedef enum { TIMING_VOLTAGE_ROLLING=0, TIMING_VOLTAGE_QUADRANTS=4 } TimingVoltageGrid_t;
typedef struct { float top_ohm,bottom_ohm,capacitance_f; } VoltageDivider_t;

/* Clock rates are in Hz. The supported board routes CPU, TIM1 and TIM3
 * at the same rate, PSC=0, with center-aligned TIM1. Rank indexes start at 0. */
typedef struct {
    uint32_t timer_hz,adc_hz,pwm_hz,pwm_min_hz,pwm_max_hz,control_hz,control_max_hz;
    float modulation_cap,adc_reference_v;
    float control_budget_us,commit_guard_us,settle_us;
    uint32_t deadtime_ns,rise_ns,noise_ns;
    float current_cycles,terminal_cycles,bus_cycles;
    double adc_conversion_cycles,adc_trigger_cycles,current_prefix_cycles;
    uint8_t current_oversampling; /* 1, 2 or 4 conversions per injected rank. */
    uint8_t current_ranks,current_rank[3],current_reference_rank_sum;
    TimingVoltageGrid_t voltage_grid;
    bool crest_update;
    uint32_t rolling_scans; /* 0 = automatic count; otherwise scans per control frame. */
    uint32_t hso_stride; /* 0 retains the existing rate-dependent divider policy. */
    VoltageDivider_t terminal,bus;
} TimingInput_t;

/* Pure calculation. Outputs are usable only on TIMING_SOLVED.
 * Tick offsets are relative to the PWM preload UEV,
 * except current_hold_offsets and current_reference_offset (ADC trigger). */
TimingStatus_t Timing_Solve(const TimingInput_t *in,BoardTiming_t *out);

static inline uint32_t Timing_VoltageCenterTicks(const BoardTiming_t *t,uint32_t trigger,unsigned scans)
{
    return trigger+((scans-1u)*t->terminal_stride_ticks)/2u+t->terminal_hold_ticks+t->terminal_rank_ticks/3u;
}
#endif
