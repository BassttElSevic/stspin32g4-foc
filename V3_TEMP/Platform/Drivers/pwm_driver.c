#include "pwm_driver.h"
#include "board_config.h"
#include "carrier_clock.h"
#include "tim.h"
#include <math.h>
#define CHANNELS (TIM_CCER_CC1E|TIM_CCER_CC1NE|TIM_CCER_CC2E|TIM_CCER_CC2NE|TIM_CCER_CC3E|TIM_CCER_CC3NE)
#define GATE_MODE_MASK 0x0fff0000u
#define GATE_MODE_OFF 0x05550000u
#define GATE_MODE_PWM 0x0aaa0000u
enum { OFF,LOW_PENDING,
#ifdef MOTOR_ENABLE_HSO
 FLY_LOW_PENDING,
#endif
 PRECHARGE,OUTPUT_SETTLING,
#ifdef MOTOR_ENABLE_HSO
 FLY_CHARGING,FLY_PWM_PENDING,
#endif
 RUNNING };
static volatile unsigned phase;
static volatile bool started;
static uint32_t phase_ms,phase_cycle;
#ifdef SIX_STEP_JOG
enum { SIX_STEP_IDLE, SIX_STEP_BLANKING, SIX_STEP_CHARGING, SIX_STEP_LATCH, SIX_STEP_ACTIVE };
static volatile unsigned six_step_state;
static uint32_t six_step_epoch,six_step_ticks,six_step_masks,six_step_low_mask;
static uint8_t six_step_source;
static void six_step_set_gate_modes(uint32_t modes)
{
 GPIOE->BSRR=0x3f000000u;
 GPIOE->MODER=(GPIOE->MODER&~GATE_MODE_MASK)|modes;
 __DSB();
}
#endif
#ifdef MOTOR_ENABLE_HSO
static volatile uint32_t flying_end_cycle,flying_pins;
#endif
static void equal(uint32_t c){TIM1->CCR1=c;TIM1->CCR2=c;TIM1->CCR3=c;}
void Pwm_Disable(void){
 uint32_t k=Board_EnterCritical();
 TIM1->BDTR&=~TIM_BDTR_MOE;TIM1->DIER&=~TIM_DIER_BIE;
 GPIOE->BSRR=0x3f000000u;GPIOE->MODER=(GPIOE->MODER&~GATE_MODE_MASK)|GATE_MODE_OFF;
#ifdef SIX_STEP_JOG
 six_step_state=SIX_STEP_IDLE;
#endif
 phase=OFF;CarrierClock_StopExpectingCommit();
 __DSB();Board_ExitCritical(k);
}
bool Pwm_IsHardwareFaultActive(void){
 return Board_IsEmergencyLatched() || (GPIOE->IDR&0xc000u)!=0xc000u ||
   (TIM1->SR&(TIM_SR_BIF|TIM_SR_B2IF|TIM_SR_SBIF)) ||
   (phase>=PRECHARGE && !(TIM1->BDTR&TIM_BDTR_MOE));
}
static bool enable_gate_pins(uint32_t modes)
{
 TIM1->DIER|=TIM_DIER_BIE;
 GPIOE->MODER=(GPIOE->MODER&~GATE_MODE_MASK)|modes;
 TIM1->BDTR|=TIM_BDTR_MOE;__DSB();
 uint32_t wait=Board_NowTicks();
 while (!(TIM1->BDTR&TIM_BDTR_MOE) && Board_NowTicks()-wait<Board_Timing()->tick_hz/1000000u) {}
 return (TIM1->BDTR&TIM_BDTR_MOE) && !Pwm_IsHardwareFaultActive();
}
bool Pwm_IsBootstrapActive(void){return phase==PRECHARGE;}
bool Pwm_OutputsReady(void)
{ return phase==RUNNING && !Pwm_IsHardwareFaultActive(); }
bool Pwm_BridgeIsOff(void){
 return !(TIM1->BDTR&TIM_BDTR_MOE) && (GPIOE->MODER&GATE_MODE_MASK)==GATE_MODE_OFF;
}
bool Pwm_HasTimingFault(void){return CarrierClock_HasFault();}
__attribute__((optimize("Os"),noinline)) PlatformStatus_t Pwm_StartTimebase(void){
 if(started && !CarrierClock_HasFault())return PLATFORM_BUSY;
 Pwm_Disable();uint32_t k=Board_EnterCritical();
 TIM1->DIER&=~TIM_DIER_UIE;TIM1->CR1&=~TIM_CR1_CEN;
 MODIFY_REG(TIM1->CR2,TIM_CR2_MMS|TIM_CR2_MMS2,TIM_TRGO_RESET|TIM_TRGO2_RESET);
 MODIFY_REG(TIM1->CR1,TIM_CR1_CMS|TIM_CR1_DIR,TIM_COUNTERMODE_CENTERALIGNED1);
 /* Preload one fewer half-carrier for the first update at the crest.
  * Subsequent updates always use the configured odd repeat count. */
 const uint32_t repeat=Board_Timing()->pwm_rcr;
 if(BOARD_CREST_UPDATE)TIM1->RCR=repeat-1u;
 equal(0);TIM1->CNT=0;TIM1->EGR=TIM_EGR_UG;__HAL_TIM_CLEAR_FLAG(&htim1,TIM_FLAG_UPDATE);
 if(BOARD_CREST_UPDATE)TIM1->RCR=repeat;
 CarrierClock_Reset();started=true;
 TIM1->CCER|=CHANNELS;TIM1->DIER|=TIM_DIER_UIE;TIM1->CR1|=TIM_CR1_CEN;
 Board_ExitCritical(k);return PLATFORM_OK;
}
bool Pwm_AdvanceBridge(uint32_t id){
 (void)id;
#ifdef SIX_STEP_JOG
 if (six_step_state!=SIX_STEP_IDLE && Pwm_IsHardwareFaultActive()) {
  Pwm_Disable();
  Board_EmergencyDisable();
  return false;
 }
 if (six_step_state==SIX_STEP_BLANKING && id==six_step_epoch) {
  /* At least one complete bridge-off carrier has elapsed with zero CCRs.
   * Clamp only the next source phase so its bootstrap can recharge. */
  const BoardTiming_t *t=Board_Timing();
  const uint32_t charge_ticks=(t->tick_hz/1000000u)*BOARD_FLY_BOOTSTRAP_US;
  six_step_set_gate_modes(six_step_low_mask);
  six_step_epoch=id+(charge_ticks+t->control_ticks-1u)/t->control_ticks+1u;
  six_step_state=SIX_STEP_CHARGING;
 } else if (six_step_state==SIX_STEP_CHARGING && id+1u==six_step_epoch) {
  switch (six_step_source) {
   case 0u: TIM1->CCR1=six_step_ticks; break;
   case 1u: TIM1->CCR2=six_step_ticks; break;
   default: TIM1->CCR3=six_step_ticks; break;
  }
  six_step_state=SIX_STEP_LATCH;
 } else if (six_step_state==SIX_STEP_LATCH && id==six_step_epoch) {
  /* The timer loaded the new CCR at this update. Both the PWM source
   * pair and the fixed sink low side are still protected by TIM1 Break. */
  six_step_set_gate_modes(six_step_masks);
  six_step_state=SIX_STEP_ACTIVE;
 }
#endif
#ifdef MOTOR_ENABLE_HSO
 if(phase==FLY_LOW_PENDING){
  if(!Pwm_IsHardwareFaultActive() && enable_gate_pins(flying_pins))phase=FLY_CHARGING;
  else {Pwm_Disable();Board_EmergencyDisable();return false;}
 }else if(phase==FLY_PWM_PENDING){
  if(id!=flying_end_cycle || Pwm_IsHardwareFaultActive()){
   Pwm_Disable();Board_EmergencyDisable();return false;
  }
  /* TIM1 has just latched the matched CCRs. A Break still owns MOE. */
  GPIOE->MODER=(GPIOE->MODER&~GATE_MODE_MASK)|GATE_MODE_PWM;
  phase=RUNNING;
 }else if(phase==FLY_CHARGING && id==flying_end_cycle){
  CarrierClock_LatchFault();Pwm_Disable();Board_EmergencyDisable();return false;
 }
#endif
 return true;
}
#if BOARD_SELECT_CURRENT_PAIR
#ifdef ROTATING_HFI
/* Bench comparison of the two shunt pairs in the common quiet aperture. */
volatile uint32_t rotating_hfi_pair;
bool Pwm_PreferVW(void)
{
 if(phase!=RUNNING)return false;
 const uint32_t u=TIM1->CCR1,v=TIM1->CCR2;
 const uint32_t pair=rotating_hfi_pair;
 if(pair==1u || pair==2u){
  const uint32_t limit=Board_Timing()->max_phase_ccr;
  if(u<=limit && v<=limit && TIM1->CCR3<=limit)return pair==2u;
 }
 return v<u;
}
#else
bool Pwm_PreferVW(void){return phase==RUNNING && TIM1->CCR2<TIM1->CCR1;}
#endif
#endif
uint32_t Pwm_ControlEpoch(void){return CarrierClock_Sequence();}
bool Pwm_SampleTiming(uint32_t *ref,uint32_t *latch){return CarrierClock_SampleTiming(CarrierClock_Sequence(),ref,latch);}
void Pwm_SetSamplingEnabled(bool enabled){CarrierClock_EnableSampling(enabled);}
PlatformStatus_t Pwm_Prepare(void){
 uint32_t k=Board_EnterCritical(),now=Board_NowMs();
 PlatformStatus_t result=PLATFORM_BUSY;
 if(!started || Pwm_IsHardwareFaultActive())result=PLATFORM_IO_ERROR;
 else switch(phase){
 case OFF:
  equal(0);
  phase_cycle=CarrierClock_Sequence();phase=LOW_PENDING;break;
 case LOW_PENDING:
  if(CarrierClock_Sequence()!=phase_cycle){
   if(!enable_gate_pins(GATE_MODE_PWM))result=PLATFORM_IO_ERROR;
   phase_ms=now;phase=PRECHARGE;
  }break;
 case PRECHARGE:
  if(now-phase_ms>=BOARD_BOOTSTRAP_MS){
#ifdef SIX_STEP_JOG
   /* Release all three windings while the application prepares a sector. */
   six_step_set_gate_modes(GATE_MODE_OFF);
#else
   /* Hold the zero vector through the final output-settling interval. */
#endif
   equal(0u);phase_cycle=CarrierClock_Sequence();phase_ms=now;phase=OUTPUT_SETTLING;
  }break;
 case OUTPUT_SETTLING:
  if(CarrierClock_Sequence()!=phase_cycle && now-phase_ms>=BOARD_OUTPUT_SETTLE_MS){phase=RUNNING;result=PLATFORM_OK;}break;
 case RUNNING:result=PLATFORM_OK;break;
 default:result=PLATFORM_BAD_CONFIG;break;
 }
 if(result==PLATFORM_IO_ERROR)Pwm_Disable();
 Board_ExitCritical(k);return result;
}
#ifdef SIX_STEP_JOG
PlatformStatus_t Pwm_SixStepSelect(uint8_t source,uint8_t sink,uint16_t duty_permille)
{
 if (source>=3u || sink>=3u || source==sink ||
     duty_permille<PWM_SIX_STEP_MIN_DUTY || duty_permille>PWM_SIX_STEP_MAX_DUTY)
  return PLATFORM_BAD_CONFIG;

 const BoardTiming_t *t=Board_Timing();
 /* Center-aligned PWM generates two timer ticks per CCR count. TIM1 delays
  * the high-side turn-on edge by one deadtime when both outputs are enabled. */
 const uint32_t deadtime_ticks=(uint32_t)(t->deadtime_s*(float)t->pwm_timer_hz+0.5f);
 const uint32_t ccr=(t->pwm_arr*duty_permille+500u)/1000u+deadtime_ticks/2u;
 if (t->pwm_psc!=0u || ccr==0u || ccr>t->max_phase_ccr)
  return PLATFORM_BAD_CONFIG;

 const unsigned source_low=16u+4u*source; /* PE8/10/12 are CH1N/2N/3N. */
 const unsigned sink_low=16u+4u*sink;
 const uint32_t key=Board_EnterCritical();
 PlatformStatus_t status=PLATFORM_OK;
 if (Pwm_IsHardwareFaultActive() || !CarrierClock_Valid()) {
  status=PLATFORM_IO_ERROR;
 } else if (phase!=RUNNING || (six_step_state!=SIX_STEP_IDLE && six_step_state!=SIX_STEP_ACTIVE)) {
  status=PLATFORM_BUSY;
 } else {
  six_step_set_gate_modes(GATE_MODE_OFF);
  equal(0u);
  six_step_source=source;
  six_step_ticks=ccr;
  /* A 01 field means GPIO low and a 10 field means alternate function. */
  six_step_low_mask=(GATE_MODE_OFF&~(3u<<source_low))|(2u<<source_low);
  six_step_masks=(six_step_low_mask&~((3u<<(source_low+2u))|(3u<<sink_low)))|
                  (2u<<(source_low+2u))|(2u<<sink_low);
  six_step_epoch=CarrierClock_Sequence()+2u;
  __DSB();
  six_step_state=SIX_STEP_BLANKING;
 }
 Board_ExitCritical(key);
 return status;
}
bool Pwm_SixStepIsActive(void)
{ return six_step_state==SIX_STEP_ACTIVE && !Pwm_IsHardwareFaultActive(); }
#endif
static bool preload_window(const BoardTiming_t *t)
{
 return !CarrierClock_Committed() && CarrierClock_Valid() &&
        !(TIM1->SR&TIM_SR_UIF) &&
        Board_NowTicks()-CarrierClock_Origin()<t->commit_deadline_ticks;
}
#ifdef MOTOR_ENABLE_HSO
PlatformStatus_t Pwm_FlyingCharge(uint8_t low,uint32_t periods)
{
 if(low>=3u || periods<3u || periods>32u)return PLATFORM_BAD_CONFIG;
 uint32_t key=Board_EnterCritical();
 PlatformStatus_t result;
 if(!started || phase!=OFF || (TIM1->BDTR&TIM_BDTR_MOE) || Pwm_IsHardwareFaultActive())
  result=PLATFORM_IO_ERROR;
 else if(!preload_window(Board_Timing()))result=PLATFORM_DEADLINE_MISSED;
 else{
  const unsigned shift=16u+4u*low; /* PE8, PE10, PE12 are TIM1 CH1N..CH3N. */
  equal(0);
  flying_pins=(GATE_MODE_OFF&~(3u<<shift))|(2u<<shift);
  flying_end_cycle=CarrierClock_Sequence()+1u+periods; phase=FLY_LOW_PENDING;
  __DSB();result=PLATFORM_OK;
 }
 Board_ExitCritical(key);return result;
}
bool Pwm_FlyingCommitDue(void)
{ return phase==FLY_CHARGING && CarrierClock_Sequence()+1u==flying_end_cycle; }
#endif
static volatile uint32_t bench_pwm_deadline[3];
static uint32_t last_write_tick;
uint32_t Pwm_LastWriteTick(void){return last_write_tick;}
PlatformStatus_t Pwm_Commit(const PwmCommand_t *c){
 const BoardTiming_t *t=Board_Timing();
 if(!c || !isfinite(c->a) || !isfinite(c->b) || !isfinite(c->c) ||
    c->a<0 || c->a>1 || c->b<0 || c->b>1 || c->c<0 || c->c>1)return PLATFORM_BAD_CONFIG;
 uint32_t a=(uint32_t)(c->a*t->pwm_arr+0.5f),b=(uint32_t)(c->b*t->pwm_arr+0.5f),d=(uint32_t)(c->c*t->pwm_arr+0.5f);
 uint32_t largest=a>b?a:b;if(d>largest)largest=d;
 uint32_t smallest=a<b?a:b;if(d<smallest)smallest=d;
 /* Independent rounding can add one timer tick at the voltage-vector boundary. */
 if(largest-smallest>t->max_phase_ccr){
  if(largest-smallest>t->max_phase_ccr+1u)return PLATFORM_BAD_CONFIG;
  largest=smallest+t->max_phase_ccr;
  if(a>largest)a=largest;
  if(b>largest)b=largest;
  if(d>largest)d=largest;
 }
 if(largest>t->max_phase_ccr){
  uint32_t shift=largest-t->max_phase_ccr;
  if(a<shift || b<shift || d<shift)return PLATFORM_BAD_CONFIG;
  a-=shift;b-=shift;d-=shift;
 }
 uint32_t k=Board_EnterCritical();PlatformStatus_t r=PLATFORM_OK;
 bool allowed=phase==RUNNING;
#ifdef MOTOR_ENABLE_HSO
 bool flying=Pwm_FlyingCommitDue();
 allowed|=flying;
#endif
 if(!allowed || Pwm_IsHardwareFaultActive())r=PLATFORM_IO_ERROR;
 else if(!preload_window(t)){
  bench_pwm_deadline[0]=Board_NowTicks()-CarrierClock_Origin();
  bench_pwm_deadline[1]=TIM1->SR;
  bench_pwm_deadline[2]=((uint32_t)CarrierClock_Valid()<<1)|(uint32_t)CarrierClock_Committed();
  r=PLATFORM_DEADLINE_MISSED;
 }
 else{
  TIM1->CCR1=a;TIM1->CCR2=b;TIM1->CCR3=d;
#ifdef MOTOR_ENABLE_HSO
  if(flying)phase=FLY_PWM_PENDING;
#endif
  __DSB();
  last_write_tick=Board_NowTicks();
  if(last_write_tick-CarrierClock_Origin()>=t->commit_deadline_ticks || (TIM1->SR&TIM_SR_UIF)){
   Board_EmergencyDisable();Board_ExitCritical(k);return PLATFORM_DEADLINE_MISSED;
  }
  CarrierClock_RecordCommit();
 }
 Board_ExitCritical(k);return r;
}
void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *h){if(h->Instance==TIM1)Board_EmergencyDisable();}
void HAL_TIMEx_Break2Callback(TIM_HandleTypeDef *h){if(h->Instance==TIM1)Board_EmergencyDisable();}

bool Pwm_MainOutputEnabled(void){return (TIM1->BDTR&TIM_BDTR_MOE)!=0;}
#ifdef M3508_ADC_AUDIT
void Pwm_AuditReadCompares(uint16_t ccr[3])
{
    ccr[0]=(uint16_t)TIM1->CCR1;
    ccr[1]=(uint16_t)TIM1->CCR2;
    ccr[2]=(uint16_t)TIM1->CCR3;
}
#endif
