#include "timing_solver.h"
#include "electrical_conversion.h"
#include <math.h>
#include <string.h>

/* Round a nonnegative, representable timer count up to the next tick. */
static uint32_t up(double x)
{
 const uint32_t whole=(uint32_t)x;
 return whole+((double)whole<x);
}
static uint32_t dt_ticks(uint32_t c) {
 if(c<128u) return c;
 if(c<192u) return (64u+(c&63u))*2u;
 if(c<224u) return (32u+(c&31u))*8u;
 return (32u+(c&31u))*16u;
}
static uint32_t gcd(uint32_t a,uint32_t b)
{
 while(b){
  const uint32_t remainder=a%b;
  a=b;
  b=remainder;
 }
 return a;
}

/* Place the equally spaced regular grid clear of the injected conversion. */
static uint32_t terminal_first_slot(uint32_t stride,uint32_t scan,uint32_t injected,
                                    uint32_t phase,uint32_t adc_guard,uint32_t arm_guard,uint32_t epoch_guard)
{
 if(stride<=scan+injected+2u*adc_guard || stride<=scan+adc_guard+arm_guard) return 0;
 if(stride<=scan+epoch_guard+arm_guard)return 0;
 uint32_t latest=stride-scan-epoch_guard-1u;
 uint32_t residue=phase%stride,after=injected+adc_guard;
 /* Center the four terminal samples in the PWM quadrants when the ADC
  * can complete both the regular and injected sequences with margin. */
 uint32_t center=stride/2u;
 uint32_t from_voltage=(residue+stride-center)%stride;
 if(center>=arm_guard && center<=latest && from_voltage>=scan+adc_guard &&
    stride-from_voltage>=after)return center;
 if(latest>=residue+after){
  const uint32_t first=residue+after>arm_guard?residue+after:arm_guard;
  if(first<=latest) return first;
 }
 if(residue<=scan+adc_guard) return 0;
 uint32_t wrapped=residue-scan-adc_guard;
 if(wrapped>latest)wrapped=latest;
 return wrapped>=arm_guard && wrapped+stride>=residue+after?wrapped:0u;
}

static ObservationTiming_t observation_timing(const BoardTiming_t *t,unsigned stride)
{
 const unsigned hard_age=stride>2u?stride+2u:4u;
 return (ObservationTiming_t){
  .period_s=t->sample_period_s*stride,
  .input_deadline_ticks=(stride>1u?stride:2u)*t->control_ticks,
  .soft_age_ticks=(stride+1u)*t->control_ticks,
  .hard_age_ticks=hard_age*t->control_ticks,
  .stride=(uint8_t)stride,.group_mask=(uint8_t)(stride-1u),
  .latest_group_lag_frames=(uint8_t)(hard_age-(stride-1u))};
}

TimingStatus_t Timing_Solve(const TimingInput_t *in,BoardTiming_t *out)
{
 if(!in || !out)return TIMING_INVALID_CONSTRAINTS;
 memset(out,0,sizeof(*out));
 BoardTiming_t *t=out;
 const uint32_t hz=in->timer_hz,adc=in->adc_hz,freq=in->pwm_hz;
 const uint32_t control_limit_hz=in->control_hz;
 const uint32_t grid=in->voltage_grid;
 const bool independent_bus=grid==TIMING_VOLTAGE_ROLLING;
 const bool frame_match=in->crest_update;
 const float cap=in->modulation_cap;
 const uint32_t oversampling=in->current_oversampling;

 if(!hz || !adc)return TIMING_INVALID_CLOCK;
 if(!freq || freq<in->pwm_min_hz || freq>in->pwm_max_hz ||
    !control_limit_hz || control_limit_hz>in->control_max_hz)return TIMING_FREQUENCY_RANGE;
 if(in->hso_stride && in->hso_stride!=1u && in->hso_stride!=2u &&
    in->hso_stride!=4u && in->hso_stride!=8u)return TIMING_OBSERVER_STRIDE;
 if(!isfinite(cap) || cap<=0 || cap>1 ||
    !isfinite(in->settle_us) || in->settle_us<0 ||
    !isfinite(in->control_budget_us) || in->control_budget_us<=0 ||
    !isfinite(in->commit_guard_us) || in->commit_guard_us<=0 ||
    !isfinite(in->current_cycles) || in->current_cycles<2.5f ||
    !isfinite(in->terminal_cycles) || in->terminal_cycles<2.5f ||
    !isfinite(in->bus_cycles) || in->bus_cycles<2.5f ||
    !(in->adc_conversion_cycles>0.0 && in->adc_trigger_cycles>=0.0 && in->current_prefix_cycles>=0.0) ||
    (oversampling!=1u && oversampling!=2u && oversampling!=4u) ||
    !in->current_ranks || in->current_rank[0]>=in->current_ranks || in->current_rank[1]>=in->current_ranks ||
    in->current_rank[2]>=in->current_ranks || in->current_reference_rank_sum>3u*(in->current_ranks-1u) ||
    !Electrical_DividerValid(in->terminal.top_ohm,in->terminal.bottom_ohm,in->terminal.capacitance_f) ||
    !Electrical_DividerValid(in->bus.top_ohm,in->bus.bottom_ohm,in->bus.capacitance_f) ||
    !isfinite(in->adc_reference_v) || in->adc_reference_v<=0)return TIMING_INVALID_CONSTRAINTS;
 uint32_t n=freq/control_limit_hz+(freq%control_limit_hz!=0u);
 if(n<2u)n=2u;
 if(n>BOARD_CONTROL_DIVIDER_MAX)return TIMING_COUNTER_RANGE;
 if(!independent_bus && (grid!=TIMING_VOLTAGE_QUADRANTS || frame_match || in->rolling_scans))
  return TIMING_VOLTAGE_GRID;
 const uint32_t auto_scans=frame_match?2u*n+1u:n+1u;
 const uint32_t scans=grid?n*grid:(in->rolling_scans?in->rolling_scans:auto_scans);
 if(scans>ADC_VOLTAGE_MAX_SCANS)return TIMING_VOLTAGE_GRID;
 /* Each rolling step advances n/scans of a carrier modulo one turn.
  * Count the distinct apertures, including repetitions across carriers. */
 const uint32_t distinct_phases=grid?grid:scans/gcd(scans,n);
 if(distinct_phases<4u)return TIMING_VOLTAGE_GRID;
 t->terminal_phase_count=(uint8_t)distinct_phases;
 t->tick_hz=t->pwm_timer_hz=hz;
 const uint32_t period_quantum=grid?grid:2u*scans;
 uint32_t ticks_per_slot=(uint32_t)(hz/((uint64_t)freq*period_quantum));
 /* Round the carrier period up when rounding down would exceed the
  * configured current-loop ceiling. PWM and ADC share an integer clock. */
 if((uint64_t)ticks_per_slot*period_quantum*n*control_limit_hz<hz ||
    (uint64_t)ticks_per_slot*period_quantum*in->pwm_max_hz<hz)++ticks_per_slot;
 t->terminal_samples_per_pwm=grid;
 t->current_on_tim3=frame_match;
 t->terminal_scans_per_control=(uint8_t)scans;
 t->pwm_arr=(period_quantum*ticks_per_slot)/2u;
 if(t->pwm_arr>65535u || t->pwm_arr<8u) return TIMING_COUNTER_RANGE;
 const uint32_t period=2u*t->pwm_arr;
 t->pwm_period_ticks=period;
 t->pwm_rcr=2u*n-1u;
 double ticks_us=hz/1e6,ratio=(double)hz/adc;
 const double dead_ticks=in->deadtime_ns*(double)hz/1e9;
 if(dead_ticks>dt_ticks(255u))return TIMING_DEADTIME_RANGE;
 uint32_t dead=up(dead_ticks),code=0;
 while(code<255u && dt_ticks(code)<dead) ++code;
 t->deadtime_dtg=code; t->deadtime_s=dt_ticks(code)/(float)hz;
 const uint32_t edge_ns=in->rise_ns>in->noise_ns?in->rise_ns:in->noise_ns;
 const double settle_ticks=in->settle_us*ticks_us;
 const double edge_ticks=dt_ticks(code)+edge_ns*(double)hz/1e9;
 const double settling=settle_ticks>edge_ticks?settle_ticks:edge_ticks;
 if(settling>=period)return TIMING_CURRENT_WINDOW;
 uint32_t quiet=up(settling);
 /* The longest injected sequence determines JEOS. Each rank averages its
  * consecutive apertures before the ADC advances to the next channel. */
 const double conversion=in->adc_conversion_cycles,trigger=in->adc_trigger_cycles;
 const double conversion_cycles=in->current_cycles+conversion;
 const double rank_cycles=oversampling*conversion_cycles;
 const double first_hold=trigger+in->current_cycles+0.5*(oversampling-1u)*conversion_cycles;
 const double prefix_cycles=oversampling*in->current_prefix_cycles;
 const double injected=(trigger+prefix_cycles+in->current_ranks*rank_cycles)*ratio;
 const double longest_regular_cycles=in->bus_cycles>in->terminal_cycles?in->bus_cycles:in->terminal_cycles;
 const double regular=(trigger+(in->terminal_cycles+conversion)+longest_regular_cycles+conversion)*ratio;
 if(injected>=period)return TIMING_CURRENT_WINDOW;
 if(regular>=period)return TIMING_VOLTAGE_GRID;
 const uint32_t prefix_min=(uint32_t)(prefix_cycles*ratio);
 if(quiet<=prefix_min)return TIMING_CURRENT_WINDOW;
 quiet-=prefix_min;
 t->quiet_ticks=quiet;
 const uint32_t prefix_ticks=up(prefix_cycles*ratio);
 t->current_oversampling=(uint8_t)oversampling;
 for(unsigned phase=0;phase<3u;++phase)
  t->current_hold_offsets[phase]=up((first_hold+in->current_rank[phase]*rank_cycles)*ratio)+prefix_ticks;
 t->current_reference_offset=up((first_hold+in->current_reference_rank_sum*rank_cycles/3.0)*ratio)+prefix_ticks;
 t->adc_sequence_ticks=up(injected);
 t->terminal_scan_ticks=up(regular);
 uint32_t bus_conversion=up((trigger+in->bus_cycles+conversion)*ratio);
 const uint32_t control=n*period;
 if(control>65535u)return TIMING_COUNTER_RANGE;
 const double budget_ticks=in->control_budget_us*ticks_us,guard_ticks=in->commit_guard_us*ticks_us;
 if(budget_ticks>=control || guard_ticks>=control)return TIMING_CONTROL_BUDGET;
 uint32_t budget=up(budget_ticks);
 t->fast_budget_ticks=budget;
 t->commit_guard_ticks=up(guard_ticks);
 /* Retain the established quiet window for the injected current pair. */
 uint32_t bus_offset=t->adc_sequence_ticks+t->commit_guard_ticks;
 uint32_t first_end=bus_offset+bus_conversion;
 /* TIM3 CC1 samples VM alongside terminal W on ADC1. Its regular group
  * needs an ADC slot but does not require the three low-side shunts to be
  * conducting. Keep the commissioned combined window as first choice. */
 uint32_t end=(independent_bus?t->adc_sequence_ticks:
               (first_end>t->terminal_scan_ticks?first_end:t->terminal_scan_ticks))+up(ratio);
 /* A TIM3 match follows the TIM1 epoch. The driver checks that this delay
  * is within half the commit guard. It can only move the injected window later. */
 const uint32_t sync_lag=t->current_on_tim3?(t->commit_guard_ticks+1u)/2u:0u;
 end+=sync_lag;
 if(end>=period)return TIMING_CURRENT_WINDOW;
 /* Place the single diagnostic sweep in the last carrier of the control frame.
  * Only that service uses these slots. The regular HSO grid spans all carriers. */
 uint32_t sweep_tail=t->terminal_scan_ticks+t->commit_guard_ticks;
 if(sweep_tail>=period/2u)return TIMING_VOLTAGE_GRID;
 t->terminal_sweep_start_ticks=(n-1u)*period-sweep_tail;
 uint32_t latest_sweep=t->terminal_sweep_start_ticks+(period*(ADC_VOLTAGE_SWEEP_SLOTS-1u))/ADC_VOLTAGE_SWEEP_SLOTS;
 uint32_t sweep_end=latest_sweep+t->terminal_scan_ticks+t->commit_guard_ticks;
 if((uint64_t)n*period*control_limit_hz<hz)return TIMING_FREQUENCY_RANGE;
 /* Time from the previous counter valley to this frame's preload latch. */
 const uint32_t origin=in->crest_update?t->pwm_arr:0u;
 if(origin+end>=period)return TIMING_CURRENT_WINDOW;
 /* OC4REF must span at least two ADC clocks at the carrier crest.
  * The two edges are twice the distance from ARR apart. */
 const uint32_t crest_gap=up(ratio);
 if(!frame_match && crest_gap>=t->pwm_arr)return TIMING_CURRENT_WINDOW;
 const uint32_t middle=origin?0u:t->pwm_arr-crest_gap;
 const uint32_t requested=(uint32_t)(cap*t->pwm_arr);
 if(control<=sweep_end)return TIMING_VOLTAGE_GRID;
 if(control<=budget+t->adc_sequence_ticks+t->commit_guard_ticks+middle+sync_lag)
  return TIMING_CONTROL_BUDGET;
 uint32_t stride=n*period/scans;
 /* Allow DMA to finish after the final conversion, and leave
  * time after the epoch to read the completed bank before the first scan. */
 uint32_t adc_guard=(t->commit_guard_ticks+1u)/2u,arm_guard=3u*t->commit_guard_ticks;
 if(adc_guard<4u*up(ratio))adc_guard=4u*up(ratio);
 bool grid_fits=stride>t->terminal_scan_ticks+adc_guard+arm_guard &&
                stride>t->terminal_scan_ticks+t->adc_sequence_ticks+2u*adc_guard &&
                t->terminal_scan_ticks+adc_guard>=t->commit_guard_ticks;
 if(!grid_fits)return TIMING_VOLTAGE_GRID;
 uint32_t deadline=control-budget-t->adc_sequence_ticks-t->commit_guard_ticks-sync_lag;
 int32_t optimum=(int32_t)(t->pwm_arr-origin)+((int32_t)quiet-(int32_t)end)/2;
 uint32_t sample=requested+quiet>origin?requested+quiet-origin:0u;
 if(sample<middle) sample=middle;
 if(optimum<(int32_t)middle) optimum=(int32_t)middle;
 if(sample>(uint32_t)optimum) sample=(uint32_t)optimum;
 uint32_t earliest=quiet>origin?quiet-origin+1u:1u,latest=period-origin-end-1u;
 if(independent_bus){
  if(earliest<=arm_guard)earliest=arm_guard+1u;
 }
 if(earliest>latest)return TIMING_CURRENT_WINDOW;
 if(latest>deadline)latest=deadline;
 if(earliest>latest)return TIMING_CONTROL_BUDGET;
 if(sample>latest)sample=latest;
 if(sample<earliest)sample=earliest;
 const uint32_t after_crest=t->pwm_arr+crest_gap;
 if(!frame_match && sample>middle && sample<after_crest)
  sample=(sample<t->pwm_arr || after_crest>latest)?middle:after_crest;
 if(sample<earliest || sample>latest || origin+sample+end>=period ||
    sample+end>=t->terminal_sweep_start_ticks)return TIMING_CURRENT_WINDOW;
 uint32_t first=terminal_first_slot(stride,t->terminal_scan_ticks,
                                    t->adc_sequence_ticks,sample,adc_guard,arm_guard,t->commit_guard_ticks);
 if(!first){
  /* Preserve the original current point where possible. Otherwise find
   * the closest current point with enough clearance to both voltage scans. */
  uint32_t best_distance=UINT32_MAX,best_sample=0u;
  for(uint32_t p=earliest;p<=latest;++p){
   if(!frame_match && p>middle && p<after_crest)continue;
   uint32_t distance=p>sample?p-sample:sample-p;
   if(distance>=best_distance) continue;
   uint32_t f=terminal_first_slot(stride,t->terminal_scan_ticks,
                                 t->adc_sequence_ticks,p,adc_guard,arm_guard,t->commit_guard_ticks);
   if(f){first=f;best_distance=distance;best_sample=p;}
  }
  if(best_sample) sample=best_sample;
 }
 /* On TIM1 the ADC waits for the selected edge, including the later
  * falling edge. The opposite OC4REF transition does not set the deadline. */
 if(independent_bus && !frame_match && sample<=arm_guard)return TIMING_CURRENT_WINDOW;
 if(!first)return TIMING_VOLTAGE_GRID;
 uint32_t allowed=origin+sample-quiet;
 if(allowed>period-origin-sample-end) allowed=period-origin-sample-end;
 if(allowed>requested) allowed=requested;
 if(!allowed)return TIMING_CURRENT_WINDOW;
 t->max_phase_ccr=allowed; t->phase_trigger_ticks=sample;
 t->terminal_stride_ticks=stride;
 t->terminal_first_ticks=first;
 t->control_divider=n; t->control_ticks=control;
 const uint32_t carrier_phase=origin+t->phase_trigger_ticks;
 t->phase_falling=carrier_phase>=t->pwm_arr;
 t->phase_ccr=t->phase_falling?period-carrier_phase:carrier_phase;
 if(!t->phase_ccr || t->phase_ccr>=t->pwm_arr) return TIMING_CURRENT_WINDOW;
 t->bus_trigger_ticks=t->phase_trigger_ticks+bus_offset;
 t->terminal_rank_ticks=up((in->terminal_cycles+conversion)*ratio);
 t->terminal_hold_ticks=up((trigger+in->terminal_cycles)*ratio);
 /* For a divided control frame, TIM3 CC4 releases the control law
  * after the first carrier's four paired terminal and bus scans. */
 if(grid && t->control_divider>=2u && t->terminal_stride_ticks){
  uint32_t last=t->terminal_first_ticks+(grid-1u)*t->terminal_stride_ticks;
  uint32_t bus=last+t->terminal_scan_ticks+t->commit_guard_ticks;
  uint32_t voltage_mean=Timing_VoltageCenterTicks(t,t->terminal_first_ticks,grid);
  /* Capture all four apertures inside carrier one. The notification can
   * cross its boundary; the following carrier writes different DMA words. */
  if(bus>=t->bus_trigger_ticks && last+t->terminal_scan_ticks<period &&
     bus+t->commit_guard_ticks<t->terminal_first_ticks+period &&
     voltage_mean<=t->phase_trigger_ticks+t->current_reference_offset){
   t->bus_trigger_ticks=bus;
   t->carrier_frame_enabled=true;
   t->carrier_voltage_reference_ticks=voltage_mean;
  }
 }
 t->terminal_volts_per_count=Electrical_DividerVoltsPerCount(in->adc_reference_v,in->terminal.top_ohm,in->terminal.bottom_ohm);
 t->terminal_filter_tau_s=Electrical_DividerTau(in->terminal.top_ohm,in->terminal.bottom_ohm,in->terminal.capacitance_f);
 t->vbus_volts_per_count=Electrical_DividerVoltsPerCount(in->adc_reference_v,in->bus.top_ohm,in->bus.bottom_ohm);
 t->vbus_filter_tau_s=Electrical_DividerTau(in->bus.top_ohm,in->bus.bottom_ohm,in->bus.capacitance_f);
 t->seconds_per_tick=1.0f/hz;
 t->ticks_per_ms=hz/1000u;
 t->pwm_period_s=period/(float)hz;
 t->sample_period_s=t->control_ticks/(float)hz;
 t->modulation_limit=t->max_phase_ccr/(float)t->pwm_arr;
 t->current_reference_ticks=t->phase_trigger_ticks+t->current_reference_offset;
 t->current_ready_ticks=t->phase_trigger_ticks+t->adc_sequence_ticks;
 t->commit_deadline_ticks=control-t->commit_guard_ticks;
 t->tim3_arr=t->commit_deadline_ticks-1u;
 t->tim3_cc4=frame_match?t->phase_trigger_ticks:t->bus_trigger_ticks;
 const uint32_t fast_release=t->carrier_frame_enabled?t->bus_trigger_ticks:t->current_ready_ticks+sync_lag;
 if(t->commit_deadline_ticks<fast_release+budget)return TIMING_CONTROL_BUDGET;
 t->fast_margin_ticks=t->commit_deadline_ticks-fast_release-budget;
 t->recent_voltage_weight=t->current_reference_ticks/(float)control;
 t->voltage_delay_s=(control-t->current_reference_ticks)/(float)hz;
 t->terminal_reference_ticks=Timing_VoltageCenterTicks(t,t->terminal_first_ticks,scans);
 t->paired_voltage_age_ticks=control+t->current_reference_ticks-t->terminal_reference_ticks;
 if(t->paired_voltage_age_ticks>=control)return TIMING_VOLTAGE_GRID;

 unsigned hso_stride=in->hso_stride;
 if(!hso_stride) hso_stride=t->sample_period_s<1.0f/24000.0f?8u:
        (t->sample_period_s<1.0f/16050.0f?4u:
        (t->sample_period_s<1.0f/12550.0f?2u:1u));
 t->single_observer=observation_timing(t,1u);
 t->driven_observer=observation_timing(t,hso_stride);
 return TIMING_SOLVED;
}
