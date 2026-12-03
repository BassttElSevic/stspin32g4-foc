#include "adc_driver.h"
#include "carrier_clock.h"
#include "adc.h"
#include "opamp.h"
#include "tim.h"
#include <stddef.h>
#ifdef M3508_WINDING
#include "winding_adc_timing.h"
#endif
static AdcFrameHandler_t handler;
static void *context;
static volatile bool active;
static volatile uint32_t last_frame;
static uint32_t sequence,last_control_epoch;
static bool have_control_epoch;
static volatile uint16_t vbus_sample;
#ifdef SWEEP_CENTERED_CURRENT
static uint32_t centered_jsqr1,centered_jsqr2;
bool Adc_CenteredSequenceReady(void)
{
 return !((ADC1->ISR|ADC2->ISR)&(ADC_ISR_JEOS|ADC_ISR_JQOVF));
}
#elif BOARD_SELECT_CURRENT_PAIR
static uint32_t current_jsqr[2];
static volatile bool current_pair_vw;

bool Adc_SelectCurrentPair(bool prefer_v)
{
 /* A pending JEOS still belongs to the preceding rank order. */
 if(ADC2->ISR&(ADC_ISR_JEOS|ADC_ISR_JQOVF))return false;
 if(prefer_v==current_pair_vw)return true;
 /* ES0431: change ranks only. Keep the trigger and sequence length fixed. */
 ADC2->JSQR=current_jsqr[prefer_v];
 if((ADC2->ISR&ADC_ISR_JQOVF) || ADC2->JSQR!=current_jsqr[prefer_v])return false;
 current_pair_vw=prefer_v;
 return true;
}
#endif
enum { TERMINAL_MAX_SCANS=ADC_VOLTAGE_MAX_SCANS };

/* Identical triggers and bank boundaries. ADC1 ranks W, VM; ADC2 ranks U, V. */
typedef union {
 uint16_t rank[4*TERMINAL_MAX_SCANS];
 uint32_t pair[2*TERMINAL_MAX_SCANS];
} RankStream;
static volatile RankStream terminal_dma,w_bus_dma;
static AdcFrame_t pending_current;
static volatile uint32_t carrier_rejected[14];
static bool current_pending;
#if defined(REVERSAL_BENCH) && BOARD_CREST_UPDATE
static uint32_t previous_irq_exit;
static volatile uint32_t epoch_copy_exit;
static volatile struct {uint32_t epoch,irq_delay,service;int32_t previous_exit,copy_exit;} failed_irq;
#endif
static volatile uint32_t schedule_failure[7];
static uint32_t terminal_compares[TERMINAL_MAX_SCANS];
#ifdef M3508_WINDING
/* After the moving compare DMA arms the fixed protection aperture. The
 * second compare restores the first trigger of the following epoch. */
static volatile uint32_t winding_compares[WINDING_ADC_SCANS];
static uint32_t winding_triggers[ADC_VOLTAGE_SWEEP_SLOTS], winding_first, winding_anchor;
static bool winding_grid_valid;
#endif
typedef AdcVoltageGroup_t TerminalGroup_t;
typedef AdcVoltageBank_t VoltageBank_t;
static TerminalGroup_t terminal_last,terminal_pending;
static VoltageBank_t saved_bank[2];
/* Recent raw sums; reject expired groups when a preempted observer falls behind. */
enum { MEAN_HISTORY=16 };
typedef struct {
 uint32_t epoch,tick,uv,wb;
 uint16_t scans;
 bool clipped;
} MeanRanks;
static volatile MeanRanks mean_ranks[MEAN_HISTORY];
static inline uint32_t invalid_pair(uint32_t uv,uint32_t wb)
{
 return ((uv|wb)&0xf000f000u) |
     (((uv+0x00050005u)|(wb+0x00090005u))&0x10001000u) | ((wb>>16u)<=8u);
}
static bool terminal_armed,sweep_active;
static volatile bool sweep_requested;
static uint8_t sweep_slot,terminal_bank;
static volatile uint32_t bench_voltage_counts[9];
static volatile uint32_t bench_voltage_partial_next;
static volatile uint32_t bench_voltage_invalid_snapshot[9];

void Adc_SetPhaseVoltageSweep(bool enabled){
#ifdef M3508_WINDING
 sweep_requested=enabled && winding_grid_valid;
#else
 sweep_requested=enabled;
#endif
}

static uint16_t terminal_scan_count(const BoardTiming_t *t, bool sweep)
{
#ifdef M3508_WINDING
 if(sweep)return WINDING_ADC_SCANS;
#endif
 return !sweep && t->terminal_stride_ticks?
     t->terminal_scans_per_control:1u;
}

/* Start with bank zero. Call only before the first compare in this epoch. */
static void terminal_start_stream(uint32_t first, uint16_t scans, bool sweep)
{
 CLEAR_BIT(TIM3->DIER,TIM_DIER_CC1DE);
 CLEAR_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
 CLEAR_BIT(DMA1_Channel1->CCR,DMA_CCR_EN);
 CLEAR_BIT(DMA1_Channel2->CCR,DMA_CCR_EN);
#ifdef M3508_WINDING
 if(sweep){
  winding_compares[0]=winding_anchor;
  winding_compares[1]=winding_triggers[1u];
  DMA1_Channel3->CMAR=(uint32_t)(uintptr_t)winding_compares;
 }else DMA1_Channel3->CMAR=(uint32_t)(uintptr_t)terminal_compares;
 __DMB();
#endif
 DMA1->IFCR=DMA_IFCR_CGIF1|DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
 DMA1_Channel1->CMAR=(uint32_t)(uintptr_t)w_bus_dma.rank;
 DMA1_Channel1->CNDTR=4u*scans;
 DMA1_Channel2->CMAR=(uint32_t)(uintptr_t)terminal_dma.rank;
 DMA1_Channel2->CNDTR=4u*scans;
 SET_BIT(DMA1_Channel1->CCR,DMA_CCR_EN);
 TIM3->CCR1=first;
 SET_BIT(DMA1_Channel2->CCR,DMA_CCR_EN);
 if(scans>1u){
  DMA1_Channel3->CNDTR=scans;
  SET_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
  SET_BIT(TIM3->DIER,TIM_DIER_CC1DE);
 }
 sweep_active=sweep;
 sweep_slot=0;
 terminal_bank=0;
}

__attribute__((optimize("O2"),noinline)) void Adc_PhaseVoltageOnEpoch(uint32_t epoch,uint32_t id)
{
 if(!active)return;
 const BoardTiming_t *t=Board_Timing();
 const uint32_t at=TIM3->CNT;
 const uint32_t flags=DMA1->ISR,remain=DMA1_Channel2->CNDTR;
 const uint32_t read_tick=TIM3->CNT;
 if(at>bench_voltage_counts[4])bench_voltage_counts[4]=at;
 const uint32_t compare_remain=DMA1_Channel3->CNDTR;
 const uint32_t adc_flags=ADC2->ISR,tim_flags=TIM3->SR;
 if(terminal_armed){
  const uint32_t other_remain=DMA1_Channel1->CNDTR;
  const uint32_t other_flags=ADC1->ISR;
  const uint32_t bank_flag=terminal_pending.bank?(DMA_ISR_TCIF1|DMA_ISR_TCIF2):
                                                 (DMA_ISR_HTIF1|DMA_ISR_HTIF2);
  const uint32_t bank_end=(terminal_pending.bank?4u:2u)*terminal_pending.scans;
  const bool first_compare_ran=terminal_pending.slot==ADC_VOLTAGE_FIXED_SLOT && terminal_pending.scans>1u &&
      compare_remain+1u==terminal_pending.scans &&
      read_tick<t->terminal_first_ticks+t->terminal_stride_ticks;
  const bool partial_next=first_compare_ran && (remain!=bank_end || other_remain!=bank_end);
  const bool completed_bank=(remain==bank_end || (first_compare_ran && bank_end-remain<=2u)) &&
       (other_remain==bank_end || (first_compare_ran && bank_end-other_remain<=2u));
  const uint32_t markers=DMA_ISR_HTIF1|DMA_ISR_TCIF1|DMA_ISR_HTIF2|DMA_ISR_TCIF2;
  terminal_last=terminal_pending;
  terminal_last.valid=terminal_pending.valid && (flags&markers)==bank_flag && completed_bank &&
      !(flags&(DMA_ISR_TEIF1|DMA_ISR_TEIF2)) && !((adc_flags|other_flags)&ADC_ISR_OVR) &&
      (tim_flags&TIM_SR_UIF) &&
      (terminal_pending.scans==1u || ((flags&DMA_ISR_TCIF3) && !(flags&DMA_ISR_TEIF3) &&
                                      (compare_remain==terminal_pending.scans || first_compare_ran)));
  VoltageBank_t *saved=&saved_bank[terminal_last.sequence&1u];
  saved->group.valid=false;
  uint32_t uv_sum=0,wb_sum=0,clipped=0;
  unsigned mean_scans=terminal_last.scans;
  if(terminal_last.valid){
   const unsigned first_pair=terminal_pending.scans*terminal_pending.bank;
   for(unsigned j=0;j<terminal_pending.scans;++j){
    const uint32_t uv=terminal_dma.pair[first_pair+j],wb=w_bus_dma.pair[first_pair+j];
    saved->uv_pair[j]=uv;saved->wb_pair[j]=wb;
    uv_sum+=uv;wb_sum+=wb;clipped|=invalid_pair(uv,wb);
   }
   __DMB();saved->group=terminal_last;
   /* The winding profile keeps the normal bank's final VM aperture in
    * the last pair even when its first compare rotates across the carrier. */
   vbus_sample=saved->wb[2u*terminal_pending.scans-1u];
#ifdef M3508_WINDING
   if(terminal_last.slot!=ADC_VOLTAGE_FIXED_SLOT){
    uv_sum=saved->uv_pair[WINDING_ADC_MOVING_OFFSET/2u];
    wb_sum=saved->wb_pair[WINDING_ADC_MOVING_OFFSET/2u];
    clipped=invalid_pair(uv_sum,wb_sum);
    mean_scans=1u; /* group.tick describes only the moving conversion. */
   }
#endif
  }else vbus_sample=UINT16_MAX;
  volatile MeanRanks *mean=&mean_ranks[terminal_last.sequence%MEAN_HISTORY];
  mean->tick=terminal_last.tick;mean->uv=uv_sum;mean->wb=wb_sum;
  mean->scans=terminal_last.valid?mean_scans:0u;mean->clipped=clipped!=0u;
  __DMB();mean->epoch=terminal_last.sequence;
  if(other_flags&ADC_ISR_OVR)__HAL_ADC_CLEAR_FLAG(&hadc1,ADC_FLAG_OVR);
  if(terminal_last.valid && partial_next)++bench_voltage_partial_next;
  ++bench_voltage_counts[0];
  if(!terminal_last.valid){
   ++bench_voltage_counts[1];
   if(TIM3->CNT>=t->terminal_first_ticks)++bench_voltage_counts[5];
   if((flags&markers)!=bank_flag || !completed_bank)++bench_voltage_counts[6];
   if(adc_flags&ADC_ISR_OVR)++bench_voltage_counts[7];
   if(!(tim_flags&TIM_SR_UIF))++bench_voltage_counts[8];
  }
  if(TIM1->BDTR&TIM_BDTR_MOE){
   ++bench_voltage_counts[2];
   if(!terminal_last.valid){
    ++bench_voltage_counts[3];
    bench_voltage_invalid_snapshot[0]=at;
    bench_voltage_invalid_snapshot[1]=read_tick;
    bench_voltage_invalid_snapshot[2]=remain;
    bench_voltage_invalid_snapshot[3]=compare_remain;
    bench_voltage_invalid_snapshot[4]=flags;
    bench_voltage_invalid_snapshot[5]=adc_flags;
    bench_voltage_invalid_snapshot[6]=tim_flags;
    bench_voltage_invalid_snapshot[7]=t->terminal_first_ticks;
    bench_voltage_invalid_snapshot[8]=bank_end;
   }
  }
  __DMB();
 }
 DMA1->IFCR=DMA_IFCR_CGIF1|DMA_IFCR_CGIF2|DMA_IFCR_CGIF3;
 TIM3->SR=0;
 if(adc_flags&ADC_ISR_OVR)__HAL_ADC_CLEAR_FLAG(&hadc2,ADC_FLAG_OVR);

 const bool requested=sweep_requested;
 const bool needs_resync=terminal_armed && !terminal_last.valid;
#ifdef M3508_WINDING
 const uint32_t old_first=sweep_active?winding_first:t->terminal_first_ticks;
 const uint32_t new_first=requested?winding_first:t->terminal_first_ticks;
 const uint32_t initial_compare=requested?winding_triggers[0]:t->terminal_first_ticks;
#else
 const uint32_t old_first=sweep_active?t->terminal_sweep_start_ticks:t->terminal_first_ticks;
 const uint32_t new_first=requested?t->terminal_sweep_start_ticks:t->terminal_first_ticks;
 const uint32_t initial_compare=new_first;
#endif
 /* Reconfigure only between bursts. In ordinary FOC both DMA channels run
  * continuously and the ISR does not program the next voltage compare. */
 const bool reconfigured=(requested!=sweep_active || needs_resync) &&
    (TIM3->CR1&TIM_CR1_CEN) &&
    TIM3->CNT+t->commit_guard_ticks<(old_first<new_first?old_first:new_first);
 if(reconfigured)terminal_start_stream(initial_compare,terminal_scan_count(t,requested),requested);
 uint32_t reference=t->terminal_reference_ticks;
 uint8_t slot=ADC_VOLTAGE_FIXED_SLOT;
 bool prepared=true;
 const uint16_t scans=terminal_scan_count(t,sweep_active);
 if(sweep_active){
#ifdef M3508_WINDING
  if(!reconfigured){
   const uint8_t next_slot=(uint8_t)((sweep_slot+1u)%ADC_VOLTAGE_SWEEP_SLOTS);
   /* CCR1 already holds this slot from the previous fixed compare.
    * Editing the next DMA target after the first match could splice epochs. */
   prepared=(TIM3->CR1&TIM_CR1_CEN) && TIM3->CNT+t->commit_guard_ticks<winding_first &&
            TIM3->CCR1==winding_triggers[next_slot] && DMA1_Channel3->CNDTR==WINDING_ADC_SCANS;
   if(prepared){
    winding_compares[1]=winding_triggers[(next_slot+1u)%ADC_VOLTAGE_SWEEP_SLOTS];
    __DMB();
    sweep_slot=next_slot;
   }else vbus_sample=UINT16_MAX; /* No certified schedule for this control frame. */
  }
  slot=sweep_slot;
  reference=Timing_VoltageCenterTicks(t,winding_triggers[slot],1u);
#else
  uint32_t trigger=TIM3->CCR1;
  const uint8_t next_slot=(uint8_t)((sweep_slot+1u)%ADC_VOLTAGE_SWEEP_SLOTS);
  const uint32_t next=t->terminal_sweep_start_ticks+(t->pwm_period_ticks*next_slot)/ADC_VOLTAGE_SWEEP_SLOTS;
  if(!reconfigured && TIM3->CNT+t->commit_guard_ticks<(trigger<next?trigger:next)){
   TIM3->CCR1=next;
   trigger=next;
   sweep_slot=next_slot;
  }
  slot=sweep_slot;
  reference=Timing_VoltageCenterTicks(t,trigger,scans);
#endif
 }
 terminal_pending=(TerminalGroup_t){
  .sequence=id,.tick=epoch+reference,
  .scans=scans,.slot=slot,.bank=terminal_bank,.valid=prepared
 };
 terminal_bank^=1u;
 terminal_armed=true;
#if defined(REVERSAL_BENCH) && BOARD_CREST_UPDATE
 epoch_copy_exit=Board_NowTicks();
#endif
}

static uint16_t phase_code(unsigned base,unsigned scan,unsigned phase)
{
 const unsigned k=base+2u*scan;
 return phase==2u?w_bus_dma.rank[k]:terminal_dma.rank[k+phase];
}

PlatformStatus_t Adc_CapturePhaseBank(uint32_t epoch,AdcVoltageBank_t *out)
{
 if(!out)return PLATFORM_BAD_CONFIG;
 const volatile VoltageBank_t *source=&saved_bank[epoch&1u];
 *out=*source;
 __DMB();
 if(!active || !out->group.valid || out->group.sequence!=epoch ||
    !source->group.valid || source->group.sequence!=epoch)return PLATFORM_NO_DATA;
 if(Board_NowTicks()-out->group.tick>2u*Board_Timing()->control_ticks)return PLATFORM_TIMEOUT;
 return PLATFORM_OK;
}
__attribute__((optimize("Os"),noinline)) PlatformStatus_t Adc_DecodePhaseBank(const AdcVoltageBank_t *bank,PhaseVoltageSample_t *out)
{
 if(!bank || !out)return PLATFORM_BAD_CONFIG;
 const TerminalGroup_t group=bank->group;
 *out=(PhaseVoltageSample_t){.sequence=group.sequence,.reference_tick=group.tick,.slot=group.slot};
 if(!group.valid || !group.scans || group.scans>TERMINAL_MAX_SCANS)return PLATFORM_NO_DATA;
 const BoardTiming_t *t=Board_Timing();
 unsigned measured_scans=group.scans;
#ifdef M3508_WINDING
 if(group.slot!=ADC_VOLTAGE_FIXED_SLOT){
  if(group.scans!=WINDING_ADC_SCANS)return PLATFORM_INVALID_DATA;
  measured_scans=1u; /* The first pair carries the timestamped moving sample. */
 }
#endif

 /* The G431 is little-endian. Each 32-bit load contains both ADC ranks.
  * Bit 12 detects a 12-bit rail after adding 5 (phase) or 9 (bus). */
 _Static_assert(TERMINAL_MAX_SCANS*4095u<=65535u,"ADC sums must fit each halfword");
 uint32_t uv_sum=0,wb_sum=0,invalid=0;
 for(unsigned k=0;k<measured_scans;++k){
  const uint32_t uv=bank->uv_pair[k],wb=bank->wb_pair[k];
  invalid|=invalid_pair(uv,wb);
  uv_sum+=uv;wb_sum+=wb;
 }
 if(invalid)return PLATFORM_INVALID_DATA;
 const uint32_t sum[3]={(uint16_t)uv_sum,uv_sum>>16u,(uint16_t)wb_sum};
 const uint32_t vbus_sum=wb_sum>>16u;

 const bool eight=measured_scans==8u;
 const float reciprocal=eight?0.125f:1.0f/measured_scans;
 out->bus_mean_v=vbus_sum*(t->vbus_volts_per_count*reciprocal);
 float ratio=t->terminal_volts_per_count*reciprocal;
 for(unsigned phase=0;phase<3u;++phase){
  out->raw[phase]=eight?(uint16_t)((sum[phase]+4u)>>3u):
      (uint16_t)((sum[phase]+measured_scans/2u)/measured_scans);
  out->volts[phase]=sum[phase]*ratio;
 }
 out->valid=true;
 return PLATFORM_OK;
}
PlatformStatus_t Adc_ReadPhaseInterval(uint32_t epoch,AdcPhaseInterval *out)
{
 if(!out || !active)return PLATFORM_NO_DATA;
 const volatile MeanRanks *p=&mean_ranks[epoch%MEAN_HISTORY];
 if(p->epoch!=epoch)return PLATFORM_NO_DATA;
 __DMB();const MeanRanks m=*p;__DMB();
 if(p->epoch!=epoch || !m.scans || m.scans>TERMINAL_MAX_SCANS)return PLATFORM_NO_DATA;
 if(m.clipped)return PLATFORM_INVALID_DATA;
 if(Board_NowTicks()-m.tick>=(MEAN_HISTORY-1u)*Board_Timing()->control_ticks)return PLATFORM_TIMEOUT;
 *out=(AdcPhaseInterval){.phase_sum={(uint16_t)m.uv,m.uv>>16,(uint16_t)m.wb},
                         .bus_sum=m.wb>>16,.tick=m.tick,.scans=m.scans};
 return PLATFORM_OK;
}
__attribute__((optimize("Os"),noinline)) PlatformStatus_t Adc_ReadPhaseGroup(uint32_t last_epoch,unsigned count,AdcPhaseMean *out)
{
 if(!out || !count || count>ADC_MEAN_MAX_GROUP)return PLATFORM_BAD_CONFIG;
 if(!active)return PLATFORM_NO_DATA;
 uint32_t u=0,v=0,w=0,bus=0,lowest=UINT32_MAX,highest=0,scans=0;
 bool missing=false;
 const uint32_t oldest=last_epoch-(count-1u);
 for(unsigned i=0;i<count;++i){
  const uint32_t epoch=oldest+i;
  const volatile MeanRanks *source=&mean_ranks[epoch%MEAN_HISTORY];
  if(source->epoch!=epoch){missing=true;continue;}
  __DMB();const MeanRanks m=*source;__DMB();
  if(source->epoch!=epoch || !m.scans || m.scans>TERMINAL_MAX_SCANS){missing=true;continue;}
  if(m.clipped)return PLATFORM_INVALID_DATA;
  if(scans && m.scans!=scans){missing=true;continue;}
  scans=m.scans;out->tick[i]=m.tick;
  const uint32_t supply=m.wb>>16;
  u+=(uint16_t)m.uv;v+=m.uv>>16;w+=(uint16_t)m.wb;bus+=supply;
  if(supply<lowest)lowest=supply;
  if(supply>highest)highest=supply;
 }
 if(missing)return PLATFORM_NO_DATA;
 const BoardTiming_t *t=Board_Timing();
 if(Board_NowTicks()-out->tick[0]>=(MEAN_HISTORY-1u)*t->control_ticks)return PLATFORM_TIMEOUT;
 const float per_scan=1.0f/scans,per_group=per_scan/count;
 const float phase_scale=t->terminal_volts_per_count*per_group;
 out->volts[0]=u*phase_scale;out->volts[1]=v*phase_scale;out->volts[2]=w*phase_scale;
 out->bus=bus*(t->vbus_volts_per_count*per_group);
 out->min_bus=lowest*(t->vbus_volts_per_count*per_scan);
 out->max_bus=highest*(t->vbus_volts_per_count*per_scan);
 return PLATFORM_OK;
}
PlatformStatus_t Adc_ReadPhaseVoltageAt(uint32_t epoch,PhaseVoltageSample_t *out)
{
 if(!out)return PLATFORM_BAD_CONFIG;
 AdcVoltageBank_t bank;
 PlatformStatus_t status=Adc_CapturePhaseBank(epoch,&bank);
 if(status==PLATFORM_OK)return Adc_DecodePhaseBank(&bank,out);
 *out=(PhaseVoltageSample_t){.sequence=bank.group.sequence,.reference_tick=bank.group.tick};
 return status;
}
PlatformStatus_t Adc_ReadPhaseVoltage(PhaseVoltageSample_t *out)
{
 return Adc_ReadPhaseVoltageAt(terminal_last.sequence,out);
}
PlatformStatus_t Adc_Subscribe(AdcFrameHandler_t h,void *c){
 if(active || !h)return PLATFORM_BAD_CONFIG;
 handler=h;context=c;return PLATFORM_OK;
}
__attribute__((optimize("Os"),noinline)) PlatformStatus_t Adc_CalibrateHardware(void){
 if(active || (TIM1->BDTR&TIM_BDTR_MOE))return PLATFORM_BAD_CONFIG;
 CarrierClock_EnableSampling(false);
 OPAMP_HandleTypeDef *amps[]={&hopamp1,&hopamp2,&hopamp3};
 for(unsigned i=0;i<3u;i++){
  OPAMP_TypeDef *opamp=amps[i]->Instance;
  /* STM32G4 offset trimming requires the internal ADC output disconnected. */
  uint32_t route=opamp->CSR&OPAMP_CSR_OPAMPINTEN;
  CLEAR_BIT(opamp->CSR,OPAMP_CSR_OPAMPINTEN);
  HAL_StatusTypeDef status=HAL_OPAMP_SelfCalibrate(amps[i]);
  MODIFY_REG(opamp->CSR,OPAMP_CSR_OPAMPINTEN,route);
  if(status!=HAL_OK)return PLATFORM_IO_ERROR;
 }
 return HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED)==HAL_OK &&
        HAL_ADCEx_Calibration_Start(&hadc2,ADC_SINGLE_ENDED)==HAL_OK?PLATFORM_OK:PLATFORM_IO_ERROR;
}
__attribute__((optimize("Os"),noinline)) PlatformStatus_t Adc_Start(void){
 if(active || !handler || (TIM1->BDTR&TIM_BDTR_MOE))return PLATFORM_BAD_CONFIG;
 CarrierClock_EnableSampling(false);
 if(HAL_OPAMP_Start(&hopamp1)!=HAL_OK || HAL_OPAMP_Start(&hopamp2)!=HAL_OK ||
    HAL_OPAMP_Start(&hopamp3)!=HAL_OK){Adc_Stop();return PLATFORM_IO_ERROR;}
 /* CubeG4 HAL enables immediately; allow 20 us before the first conversion
  * (ST LL specifies a 6 us wakeup maximum for the unloaded internal output). */
 uint32_t enabled_at=Board_NowTicks();
 while(Board_NowTicks()-enabled_at<SystemCoreClock/50000u){}
 __HAL_ADC_CLEAR_FLAG(&hadc1,ADC_FLAG_EOC|ADC_FLAG_EOS|ADC_FLAG_OVR|ADC_FLAG_JEOS|ADC_FLAG_JEOC|ADC_FLAG_JQOVF);
 __HAL_ADC_CLEAR_FLAG(&hadc2,ADC_FLAG_JEOS|ADC_FLAG_JEOC|ADC_FLAG_JQOVF);
 /* Seed Vbus in software while TIM3 is disarmed and the bridge is off.
  * Discard the first conversion after calibration (ES0431). */
 const uint32_t regular_sequence=ADC1->SQR1;
 CLEAR_BIT(ADC1->CFGR,ADC_CFGR_EXTEN);
 ADC1->SQR1=1u<<ADC_SQR1_SQ1_Pos;
 for(unsigned i=0;i<2u;++i){
  if(HAL_ADC_Start(&hadc1)!=HAL_OK || HAL_ADC_PollForConversion(&hadc1,1u)!=HAL_OK){
   Adc_Stop();return PLATFORM_IO_ERROR;
  }
  vbus_sample=(uint16_t)HAL_ADC_GetValue(&hadc1);
 }
 ADC1->SQR1=regular_sequence;
 SET_BIT(ADC1->CFGR,ADC_EXTERNALTRIGCONVEDGE_RISINGFALLING);
 const BoardTiming_t *t=Board_Timing();
#ifdef M3508_WINDING
 winding_grid_valid=WindingAdc_GridValid(t);
 if(winding_grid_valid){
  winding_anchor=WindingAdc_AnchorTrigger(t);
  winding_first=winding_anchor;
  for(unsigned slot=0;slot<ADC_VOLTAGE_SWEEP_SLOTS;++slot){
   winding_triggers[slot]=WindingAdc_MovingTrigger(t,slot);
   if(winding_triggers[slot]<winding_first)winding_first=winding_triggers[slot];
  }
 }
#endif
 uint16_t scans=terminal_scan_count(t,false);
 for(uint32_t i=1;i<scans;++i)terminal_compares[i-1u]=t->terminal_first_ticks+i*t->terminal_stride_ticks;
 /* The last match schedules the first compare of the next epoch. A value
  * above ARR would generate a compare DMA request at overflow. */
 terminal_compares[scans-1u]=t->terminal_first_ticks;
 CLEAR_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
 DMA1_Channel3->CMAR=(uint32_t)(uintptr_t)terminal_compares;
 DMA1_Channel3->CPAR=(uint32_t)(uintptr_t)&TIM3->CCR1;
#ifdef SWEEP_CENTERED_CURRENT
 const uint32_t trigger=ADC1->JSQR&(ADC_JSQR_JEXTSEL|ADC_JSQR_JEXTEN);
 centered_jsqr1=trigger|BOARD_CENTERED_ADC1_RANKS;
 centered_jsqr2=trigger|BOARD_CENTERED_ADC2_RANKS;
 if (!(ADC1->CFGR&ADC_CFGR_JQDIS) || !(ADC2->CFGR&ADC_CFGR_JQDIS) ||
     ADC1->JSQR!=centered_jsqr1 || ADC2->JSQR!=centered_jsqr2) {
  Adc_Stop();
  return PLATFORM_IO_ERROR;
 }
#elif BOARD_SELECT_CURRENT_PAIR
 /* Capture the solved trigger with conversions stopped. JQM=0 keeps the
  * last context for successive PWM epochs that select the same pair. */
 const uint32_t common=ADC2->JSQR&~(ADC_JSQR_JSQ1|ADC_JSQR_JSQ2);
 current_jsqr[0]=common|(18u<<ADC_JSQR_JSQ1_Pos)|(16u<<ADC_JSQR_JSQ2_Pos);
 current_jsqr[1]=common|(16u<<ADC_JSQR_JSQ1_Pos)|(18u<<ADC_JSQR_JSQ2_Pos);
 CLEAR_BIT(ADC2->CFGR,ADC_CFGR_JQDIS|ADC_CFGR_JQM);
 if(ADC2->CFGR&(ADC_CFGR_JQDIS|ADC_CFGR_JQM)){Adc_Stop();return PLATFORM_IO_ERROR;}
 ADC2->JSQR=current_jsqr[0];
 current_pair_vw=false;
#endif
 if(HAL_ADC_Start_DMA(&hadc1,(uint32_t *)(uintptr_t)w_bus_dma.rank,4u*scans)!=HAL_OK || HAL_ADCEx_InjectedStart(&hadc1)!=HAL_OK ||
    HAL_ADC_Start_DMA(&hadc2,(uint32_t *)(uintptr_t)terminal_dma.rank,4u*scans)!=HAL_OK ||
    HAL_ADCEx_InjectedStart_IT(&hadc2)!=HAL_OK){Adc_Stop();return PLATFORM_IO_ERROR;}
 __HAL_ADC_DISABLE_IT(&hadc1,ADC_IT_JEOC|ADC_IT_JEOS|ADC_IT_OVR);
 __HAL_ADC_DISABLE_IT(&hadc2,ADC_IT_JEOC|ADC_IT_OVR);
 __HAL_ADC_ENABLE_IT(&hadc2,ADC_IT_JEOS);
 /* The next TIM1 epoch consumes a completed group. DMA never paces FOC. */
 __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle,DMA_IT_TC|DMA_IT_HT|DMA_IT_TE);
 __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle,DMA_IT_TC|DMA_IT_HT|DMA_IT_TE);
 terminal_last=(TerminalGroup_t){0};terminal_pending=(TerminalGroup_t){0};
 current_pending=false;
 terminal_armed=false;sweep_requested=false;
 TIM3->CNT=0;TIM3->SR=0;
 terminal_start_stream(t->terminal_first_ticks,scans,false);
 MODIFY_REG(TIM3->SMCR,TIM_SMCR_SMS,TIM_SLAVEMODE_TRIGGER);
 sequence=0;have_control_epoch=false;
 last_frame=Board_NowTicks();active=true;
 if(HAL_TIM_Base_Start_IT(&htim2)!=HAL_OK){Adc_Stop();return PLATFORM_IO_ERROR;}
 CarrierClock_EnableSampling(true);
 return PLATFORM_OK;
}
__attribute__((optimize("Os"),noinline)) void Adc_Stop(void){
 CarrierClock_EnableSampling(false);
 active=false;terminal_armed=false;sweep_requested=false;current_pending=false;
 CLEAR_BIT(TIM3->DIER,TIM_DIER_CC4IE);
 CLEAR_BIT(TIM3->SMCR,TIM_SMCR_SMS);CLEAR_BIT(TIM3->CR1,TIM_CR1_CEN);TIM3->CNT=0;
 CLEAR_BIT(TIM3->DIER,TIM_DIER_CC1DE);
 CLEAR_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
 HAL_TIM_Base_Stop_IT(&htim2);
 HAL_ADCEx_InjectedStop_IT(&hadc2);
 if(hadc2.DMA_Handle && (ADC2->CFGR&ADC_CFGR_DMAEN))HAL_ADC_Stop_DMA(&hadc2);
 HAL_ADCEx_InjectedStop_IT(&hadc1);
 if(hadc1.DMA_Handle && (ADC1->CFGR&ADC_CFGR_DMAEN))HAL_ADC_Stop_DMA(&hadc1);else HAL_ADC_Stop(&hadc1);
 HAL_OPAMP_Stop(&hopamp1);HAL_OPAMP_Stop(&hopamp2);HAL_OPAMP_Stop(&hopamp3);
}
void Adc_OnInterrupt(void){
 const uint32_t irq_tick=Board_NowTicks();
 if(!(ADC2->ISR&ADC_ISR_JEOS))return;
 /* Disable after the selected edge; its OCREF is already at its idle level. */
 MODIFY_REG(TIM1->CR2,TIM_CR2_MMS2,TIM_TRGO2_RESET);
 uint32_t s1=ADC1->ISR,s2=ADC2->ISR;
 __HAL_ADC_CLEAR_FLAG(&hadc1,ADC_FLAG_JEOS|ADC_FLAG_JEOC|ADC_FLAG_JQOVF);
 __HAL_ADC_CLEAR_FLAG(&hadc2,ADC_FLAG_JEOS|ADC_FLAG_JEOC|ADC_FLAG_JQOVF);
 if(!active)return;
 /* An IRQ delayed past another carrier edge must not start a second
  * regular conversion in this control epoch. */
 uint32_t id=CarrierClock_Sequence();
 if(have_control_epoch && id==last_control_epoch)return;
 last_control_epoch=id;have_control_epoch=true;
 /* The injected callback consumes these fields only. Carrier-completion events
  * construct their voltage metadata separately. */
 AdcFrame_t f;
 f.carrier_complete=false;f.valid_rank_mask=0;f.raw[0]=0;f.reference_tick=0;
 f.frame_seq=++sequence;f.control_epoch=id;f.irq_tick=irq_tick;
 /* ADC2 is the longer sequence. Require a fresh ADC1 JEOS every frame. */
#if defined(CURRENT_SWEEP_UV_PAIR)
 f.raw[1]=(uint16_t)ADC1->JDR1;f.raw[2]=(uint16_t)ADC2->JDR1;
#elif defined(SWEEP_CENTERED_CURRENT)
 f.current_pair_vw=true;
 f.raw[1]=(uint16_t)ADC2->JDR1;
 f.raw[2]=(uint16_t)ADC2->JDR2;
 f.late_u_counts=(uint16_t)ADC2->JDR3;
 f.early_w_counts=(uint16_t)ADC1->JDR1;
#elif BOARD_SELECT_CURRENT_PAIR
 f.current_pair_vw=current_pair_vw;
 const uint16_t first=(uint16_t)ADC2->JDR1,second=(uint16_t)ADC2->JDR2;
 f.raw[1]=f.current_pair_vw?second:first;
 f.raw[2]=f.current_pair_vw?first:second;
#elif defined(SHUNT_PROBE_PHASE)
 f.raw[1]=(uint16_t)ADC2->JDR3;f.raw[2]=(uint16_t)ADC2->JDR4;
 f.early_selected=(uint16_t)ADC2->JDR1;f.early_w=(uint16_t)ADC1->JDR1;
 /* No next preload has been written yet. These are the duties producing this sample. */
 f.active_ccr[0]=(uint16_t)TIM1->CCR1;f.active_ccr[1]=(uint16_t)TIM1->CCR2;f.active_ccr[2]=(uint16_t)TIM1->CCR3;
#elif defined(ADC_V_PAD_OBSERVE)
 f.raw[1]=(uint16_t)ADC2->JDR1;f.raw[2]=(uint16_t)ADC2->JDR3;
 f.v_pad_before=(uint16_t)ADC2->JDR2;
 f.v_pad_after=(uint16_t)ADC2->JDR4;
#elif defined(ADC_OFF_PAD_TEST)
 f.raw[1]=(uint16_t)ADC2->JDR2;f.raw[2]=(uint16_t)ADC2->JDR4;
#elif defined(ADC_V_FIRST_TEST) && !defined(ADC_OFF_U_PAIR_TEST)
 f.raw[1]=(uint16_t)ADC2->JDR2;f.raw[2]=(uint16_t)ADC2->JDR1;
#else
 f.raw[1]=(uint16_t)ADC2->JDR1;f.raw[2]=(uint16_t)ADC2->JDR2;
#endif
#if defined(CURRENT_SWEEP_UV_PAIR)
 f.raw[3]=0; /* No raw W sample in this two-shunt profile. */
#elif defined(SWEEP_CENTERED_CURRENT)
 f.raw[3]=(uint16_t)ADC1->JDR2;
#elif defined(SHUNT_PROBE_PHASE)
 f.raw[3]=(uint16_t)ADC1->JDR3;
#else
 f.raw[3]=(uint16_t)ADC1->JDR1;
#endif
 bool complete=(s1&ADC_ISR_JEOS) && !((s1|s2)&ADC_ISR_JQOVF);
#ifdef SWEEP_CENTERED_CURRENT
 complete=complete && ADC1->JSQR==centered_jsqr1 && ADC2->JSQR==centered_jsqr2;
#elif BOARD_SELECT_CURRENT_PAIR
 complete=complete && ADC2->JSQR==current_jsqr[f.current_pair_vw];
#endif
 if(complete)f.valid_rank_mask=ADC_PHASE_RANK_MASK;
 f.sampling_window_valid=complete && CarrierClock_SampleTiming(id,&f.reference_tick,&f.next_latch_tick);
 uint16_t bus=vbus_sample;
 if(bus<=4095u){
  f.raw[0]=bus;f.valid_rank_mask|=ADC_VBUS_RANK_MASK;
 }
 f.bus_voltage_v=f.raw[0]*Board_Timing()->vbus_volts_per_count;
 f.bus_valid=(f.valid_rank_mask&ADC_VBUS_RANK_MASK) && f.raw[0]>8u && f.raw[0]<4087u;
 if(!f.sampling_window_valid){
  carrier_rejected[10]=s1;carrier_rejected[11]=s2;
  carrier_rejected[12]=TIM3->CNT;carrier_rejected[13]=id;
 }
#if defined(REVERSAL_BENCH) && BOARD_CREST_UPDATE
 const uint32_t copy_exit=epoch_copy_exit;
#endif
 last_frame=Board_NowTicks();handler(&f,context);
#if defined(REVERSAL_BENCH) && BOARD_CREST_UPDATE
 const uint32_t exit_tick=Board_NowTicks();
 if(!failed_irq.epoch && f.sampling_window_valid && CarrierClock_HasFault()){
  const BoardTiming_t *t=Board_Timing();
  const uint32_t expected=f.reference_tick-t->current_reference_offset+t->adc_sequence_ticks;
  failed_irq.irq_delay=irq_tick-expected;failed_irq.service=exit_tick-irq_tick;
  failed_irq.previous_exit=(int32_t)(previous_irq_exit-expected);
  failed_irq.copy_exit=(int32_t)(copy_exit-expected);failed_irq.epoch=id;
 }
 previous_irq_exit=exit_tick;
#endif
}
/* Called at current JEOS for pure HSO after the immediate protection checks. */
PlatformStatus_t Adc_ScheduleCarrierFrame(const AdcFrame_t *frame)
{
 const BoardTiming_t *t=Board_Timing();
 if(!frame || !active || !t->carrier_frame_enabled || sweep_active ||
    !terminal_armed || terminal_pending.sequence!=frame->control_epoch ||
    current_pending || TIM3->CNT>=t->terminal_first_ticks+(terminal_pending.scans-1u)*t->terminal_stride_ticks){
    schedule_failure[0]=TIM3->CNT;schedule_failure[1]=frame?frame->control_epoch:0;
    schedule_failure[2]=terminal_pending.sequence;schedule_failure[3]=terminal_pending.scans;
    schedule_failure[4]=current_pending;schedule_failure[5]=terminal_armed;schedule_failure[6]=sweep_active;
    return PLATFORM_DEADLINE_MISSED;
 }
 pending_current=*frame;
 current_pending=true;
 /* The epoch handler cleared CC4IF. Preserve a match that arrived during
  * the raw-current checks; its pending interrupt still owns this frame. */
 SET_BIT(TIM3->DIER,TIM_DIER_CC4IE);
 return PLATFORM_OK;
}

/* Both streams must have delivered every rank up to the latest TIM3 match.
 * If the interrupt caught the next scan in progress, wait at most one scan
 * plus the DMA guard. The immutable first four slots remain the HSO input. */
static bool carrier_dma_ready(const BoardTiming_t *t,unsigned base,unsigned count)
{
 const uint32_t start=Board_NowTicks();
 const uint32_t first=t->terminal_first_ticks,stride=t->terminal_stride_ticks;
 do{
  const uint32_t now=TIM3->CNT;
  if(now<first)return false;
  const unsigned issued=(now-first)/stride+1u;
  if(issued<t->terminal_samples_per_pwm || issued>=count)return false;
  const unsigned remaining=4u*count-base-2u*issued;
  if(DMA1_Channel3->CNDTR==count-issued && DMA1_Channel1->CNDTR==remaining &&
     DMA1_Channel2->CNDTR==remaining){
   const uint32_t after=TIM3->CNT;
   if(after>=now && after<first+issued*stride)return true;
  }
 }while(Board_NowTicks()-start<t->terminal_scan_ticks+t->commit_guard_ticks);
 return false;
}

/* TIM3 CC4 fires after the first carrier's four paired conversions. */
__attribute__((optimize("Os"),noinline)) void Adc_OnCarrierReady(void)
{
 if(!(TIM3->DIER&TIM_DIER_CC4IE) || !(TIM3->SR&TIM_SR_CC4IF))return;
 CLEAR_BIT(TIM3->DIER,TIM_DIER_CC4IE);
 TIM3->SR=~TIM_SR_CC4IF;
 if(!active || !current_pending)return;
 current_pending=false;
 AdcFrame_t f=pending_current;
 const BoardTiming_t *t=Board_Timing();
 const unsigned scans=t->terminal_samples_per_pwm;
 const unsigned base=2u*terminal_pending.scans*terminal_pending.bank;
 const unsigned remaining=4u*terminal_pending.scans-base-2u*scans;
 const uint32_t epoch=f.reference_tick-t->phase_trigger_ticks-t->current_reference_offset;
 uint32_t bus=0,sum[3]={0};
 const uint32_t dma1=DMA1_Channel1->CNDTR,dma2=DMA1_Channel2->CNDTR;
 const uint32_t dma_flags=DMA1->ISR,adc_flags=ADC1->ISR|ADC2->ISR;
 const uint32_t timer=TIM3->CNT;
 uint32_t clipped=0;
 bool valid=terminal_pending.sequence==f.control_epoch && !sweep_active && timer>=TIM3->CCR4 &&
     carrier_dma_ready(t,base,terminal_pending.scans) &&
     !(DMA1->ISR&(DMA_ISR_TEIF1|DMA_ISR_TEIF2|DMA_ISR_TEIF3)) &&
     !((ADC1->ISR|ADC2->ISR)&ADC_ISR_OVR);
 if(valid){
  for(unsigned k=0;k<scans;++k){
   const uint16_t vm=w_bus_dma.rank[base+2u*k+1u];
   if(vm<=8u || vm>=4087u){valid=false;clipped=0x10000u|vm;}
   bus+=vm;
   for(unsigned phase=0;phase<3u;++phase){
    const uint16_t code=phase_code(base,k,phase);
    if(code>=4091u){valid=false;clipped=((2u+phase)<<16)|code;}
    sum[phase]+=code;
   }
  }
 }
 if(valid){
  for(unsigned phase=0;phase<3u;++phase)
   f.carrier_volts[phase]=sum[phase]*(t->terminal_volts_per_count/scans);
  f.raw[0]=(uint16_t)((bus+scans/2u)/scans);
  f.bus_voltage_v=bus*(t->vbus_volts_per_count/scans);
  f.bus_valid=true;
 }else{
  f.sampling_window_valid=false;
  carrier_rejected[0]=1u;carrier_rejected[1]=timer;carrier_rejected[2]=dma1;
  carrier_rejected[3]=dma2;carrier_rejected[4]=remaining;carrier_rejected[5]=dma_flags;
  carrier_rejected[6]=adc_flags;carrier_rejected[7]=f.control_epoch;
  carrier_rejected[8]=terminal_pending.sequence;carrier_rejected[9]=clipped;
 }
 f.carrier_voltage_tick=epoch+t->carrier_voltage_reference_ticks;
 f.carrier_complete=true;
 f.carrier_ready_tick=Board_NowTicks();
 handler(&f,context);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *a){
 if(a->Instance==ADC1 || a->Instance==ADC2){Board_EmergencyDisable();if(active && handler){AdcFrame_t f={0};handler(&f,context);}}
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h){
 if(h->Instance==TIM2 && active && Board_NowTicks()-last_frame>SystemCoreClock/1000u)
  Board_EmergencyDisable();
}
