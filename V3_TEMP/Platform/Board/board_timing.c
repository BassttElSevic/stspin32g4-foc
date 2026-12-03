#include "board.h"

TimingStatus_t Board_SolveTimingWithStride(uint32_t hz,uint32_t adc,uint32_t freq,float cap,unsigned observer_stride,BoardTiming_t *out)
{
 TimingInput_t constraints={
  .timer_hz=hz,.adc_hz=adc,.pwm_hz=freq,
  .pwm_min_hz=BOARD_PWM_MIN_HZ,.pwm_max_hz=BOARD_PWM_MAX_HZ,
  .control_hz=BOARD_CONTROL_TARGET_HZ,.control_max_hz=BOARD_CONTROL_MAX_HZ,
  .modulation_cap=cap,.adc_reference_v=BOARD_ADC_REFERENCE_V,
  .control_budget_us=BOARD_CONTROL_BUDGET_US,.commit_guard_us=BOARD_COMMIT_GUARD_US,
  .settle_us=BOARD_SAMPLING_SETTLE_US,.deadtime_ns=BOARD_DEADTIME_NS,
  .rise_ns=BOARD_CURRENT_TRISE_NS,.noise_ns=BOARD_CURRENT_TNOISE_NS,
  .current_cycles=BOARD_CURRENT_ADC_CYCLES,.terminal_cycles=BOARD_TERMINAL_ADC_CYCLES,
  .bus_cycles=BOARD_VBUS_ADC_CYCLES,.adc_conversion_cycles=12.5,.adc_trigger_cycles=3.5,
  .current_oversampling=BOARD_CURRENT_OVERSAMPLING,
  .current_ranks=2u,.current_rank={0u,1u,0u},.current_reference_rank_sum=1u,
  .voltage_grid=BOARD_TERMINAL_VOLTAGE_GRID,.crest_update=BOARD_CREST_UPDATE,
  .rolling_scans=BOARD_TERMINAL_ROLLING_SCANS,
  .hso_stride=observer_stride,
  .terminal={BOARD_TERMINAL_TOP_OHM,BOARD_TERMINAL_BOTTOM_OHM,BOARD_TERMINAL_FILTER_F},
  .bus={BOARD_VBUS_TOP_OHM,BOARD_VBUS_BOTTOM_OHM,BOARD_VBUS_FILTER_F}
 };
#if defined(ADC_OFF_PAD_TEST)
 constraints.current_ranks=4u;
 constraints.current_rank[0]=1u;
 constraints.current_rank[1]=3u;
 constraints.current_reference_rank_sum=4u;
#elif defined(ADC_V_PAD_OBSERVE)
 constraints.current_ranks=4u;
 constraints.current_rank[1]=2u;
 constraints.current_reference_rank_sum=2u;
#elif defined(ADC_V_FIRST_TEST) && !defined(ADC_OFF_U_PAIR_TEST)
 constraints.current_rank[0]=1u;
 constraints.current_rank[1]=0u;
#endif
#if defined(ADC_V_REPEAT_TEST) && !defined(ADC_OFF_PAD_TEST) && !defined(ADC_V_PAD_OBSERVE)
 constraints.current_ranks=3u;
#endif
#ifdef SWEEP_CENTERED_CURRENT
 /* The regulator uses rank 2 V/W and interpolates U between ranks 1 and 3.
  * All three effective measurements are referenced to rank 2. */
 constraints.current_ranks=3u;
 constraints.current_rank[0]=1u;
 constraints.current_rank[1]=1u;
 constraints.current_rank[2]=1u;
 constraints.current_reference_rank_sum=3u;
#elif BOARD_RECONSTRUCT_V || BOARD_SELECT_CURRENT_PAIR || defined(CURRENT_SWEEP_UV_PAIR)
 /* The synchronous pair is always rank 1. Budget the complete ADC2 group. */
 constraints.current_reference_rank_sum=0u;
#endif
#ifdef SHUNT_PROBE_PHASE
 constraints.current_prefix_cycles=SHUNT_PROBE_PREFIX_CYCLES;
#endif
 return Timing_Solve(&constraints,out);
}
