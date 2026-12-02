#include "carrier_clock.h"
#include "tim.h"
static volatile bool timing_fault,committed,expect_control,epoch_valid,sampling_enabled;
static volatile uint32_t epoch,adc_epoch,sample_epoch,cycle;
#ifdef CARRIER_FAILURE_TRACE
static volatile struct {uint32_t reason,master_ticks,slave_ticks,lag_ticks,control_epoch;} update_failure;
#endif
#ifdef CARRIER_FAILURE_TRACE
void CarrierClock_RecordFailure(const CarrierEpoch_t *e)
{
 if(update_failure.reason)return;
 update_failure.master_ticks=e->master_ticks;update_failure.slave_ticks=e->slave_ticks;
 update_failure.lag_ticks=e->lag_ticks;update_failure.control_epoch=e->sequence;
 update_failure.reason=e->reason;
}
#endif
void CarrierClock_Reset(void)
{ cycle=0;epoch_valid=false;sampling_enabled=false;timing_fault=false; }
void CarrierClock_StopExpectingCommit(void) { committed=false;expect_control=false; }
void CarrierClock_RecordCommit(void) { committed=true;expect_control=true; }
bool CarrierClock_Committed(void) { return committed; }
bool CarrierClock_Valid(void) { return epoch_valid; }
uint32_t CarrierClock_Origin(void) { return epoch; }
uint32_t CarrierClock_Sequence(void) { return cycle; }
bool CarrierClock_HasFault(void) { return timing_fault; }
void CarrierClock_LatchFault(void) { timing_fault=true; }
void CarrierClock_EnableSampling(bool enabled){
 uint32_t k=Board_EnterCritical();
 sampling_enabled=enabled;epoch_valid=false;expect_control=false;committed=false;
 MODIFY_REG(TIM1->CR2,TIM_CR2_MMS|TIM_CR2_MMS2,
            (enabled?TIM_TRGO_UPDATE:TIM_TRGO_RESET)|TIM_TRGO2_RESET);
 Board_ExitCritical(k);
}

PlatformStatus_t CarrierClock_Begin(CarrierEpoch_t *event){
 if(!sampling_enabled)return PLATFORM_BUSY;
 const BoardTiming_t *t=Board_Timing();
 uint32_t now=Board_NowTicks(),cnt=TIM1->CNT;
 if(BOARD_CREST_UPDATE)cnt=t->pwm_arr-cnt;
 /* TIM1 update has started TIM3. Arm OC4 before accounting for the completed
  * DMA bank; TIM1 update has higher priority than injected JEOS. */
 uint32_t adc_lag=0,slave=0;
 bool missed_arm;
 if(t->current_on_tim3){
  /* Master read follows slave read, so the measured difference bounds
   * the origin delay from above. Unsigned subtraction also rejects a lead. */
  slave=TIM3->CNT;
  const uint32_t master=TIM1->CNT;
  adc_lag=(BOARD_CREST_UPDATE?t->pwm_arr-master:master)-slave;
  missed_arm=!(TIM3->CR1&TIM_CR1_CEN) || adc_lag>(t->commit_guard_ticks+1u)/2u ||
      slave+t->commit_guard_ticks>=t->phase_trigger_ticks;
 }else{
  /* OC4REF is a level. Connecting it after its rising edge is valid
   * when the ADC is configured to trigger on the later falling edge.
   * CNT is the elapsed epoch time while the counter is still rising. */
  missed_arm=TIM1->CNT+t->commit_guard_ticks>=t->phase_trigger_ticks;
 }
 const bool wrong_direction=((TIM1->CR1&TIM_CR1_DIR)!=0)!=BOARD_CREST_UPDATE;
 const bool missing_pwm=expect_control && !committed;
 if(wrong_direction || missed_arm || missing_pwm){
  timing_fault=true;
#ifdef CARRIER_FAILURE_TRACE
  event->master_ticks=cnt;event->slave_ticks=slave;
  event->lag_ticks=adc_lag;event->sequence=cycle;
  event->reason=(wrong_direction?1u:0u)|(missed_arm?2u:0u)|(missing_pwm?4u:0u);
#endif
  return PLATFORM_DEADLINE_MISSED;
 }
 epoch=now-cnt;adc_epoch=epoch+adc_lag;
 /* Core DWT and TIM1 run on the same 170 MHz clock. Two successive bus
  * reads can shift the inferred origin by a few ticks. Retain the exact
  * hardware sample cadence while that estimate agrees within 8 ticks.
  * Actual PWM deadlines always use the measured epoch. */
 const uint32_t predicted=sample_epoch+t->control_ticks;
 const int32_t residual=(int32_t)(adc_epoch-predicted);
 sample_epoch=epoch_valid && !t->current_on_tim3 && residual>=-8 && residual<=8 ?
              predicted:adc_epoch;
 epoch_valid=true;++cycle;
 committed=false;
 event->sample_tick=sample_epoch;event->sequence=cycle;
 return PLATFORM_OK;
}
bool CarrierClock_ArmCurrent(bool pair_ready)
{
 const BoardTiming_t *t=Board_Timing();
#if BOARD_SELECT_CURRENT_PAIR
 if(!pair_ready || Board_NowTicks()-adc_epoch+t->commit_guard_ticks>=t->phase_trigger_ticks){
  timing_fault=true;return false;
 }
#else
 (void)pair_ready;
#endif
 if(!t->current_on_tim3)MODIFY_REG(TIM1->CR2,TIM_CR2_MMS2,TIM_TRGO2_OC4REF);
 return true;
}
bool CarrierClock_SampleTiming(uint32_t id,uint32_t *reference,uint32_t *next_latch){
 const BoardTiming_t *t=Board_Timing();
 uint32_t elapsed=Board_NowTicks()-adc_epoch;
 if(!reference || !next_latch || !epoch_valid || elapsed<t->phase_trigger_ticks ||
    elapsed>=t->pwm_period_ticks+t->phase_trigger_ticks)return false;
 *reference=sample_epoch+t->current_reference_ticks;
 *next_latch=epoch+t->control_ticks;
 return cycle==id;
}
