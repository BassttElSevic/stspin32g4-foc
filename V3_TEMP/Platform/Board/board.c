#include "board.h"
#include "board_config.h"
#include "main.h"
#include "stm32g4xx_ll_cordic.h"
#include "adc.h"
#include "tim.h"
#include "spi.h"
#include "opamp.h"
#include <math.h>
#ifdef BOARD_CCM_FOC
#include <string.h>
extern uint8_t __foc_ccm_start[], __foc_ccm_end[], __foc_ccm_load[];
#endif
static volatile bool emergency;
static BoardTiming_t timing;
const BoardTiming_t *Board_Timing(void){return &timing;}
uint32_t Board_NowTicks(void){return DWT->CYCCNT;}
uint32_t Board_NowMs(void){return HAL_GetTick();}
/* Outer sections only. The register writes and DWT timestamps straddle the
 * same mask throughout nested accesses to the shared CORDIC. */
static uint32_t irq_entered, control_entered;
volatile uint32_t board_max_irq_mask_ticks, board_max_control_mask_ticks;
uint32_t Board_EnterCritical(void)
{
    uint32_t key=__get_PRIMASK();
    __disable_irq();
    if(!key)irq_entered=DWT->CYCCNT;
    return key;
}
void Board_ExitCritical(uint32_t key)
{
    if(!key){
        uint32_t elapsed=DWT->CYCCNT-irq_entered;
        if(elapsed>board_max_irq_mask_ticks)board_max_irq_mask_ticks=elapsed;
    }
    __set_PRIMASK(key);
}
uint32_t Board_EnterControlCritical(void)
{
    uint32_t key=__get_BASEPRI();
    __set_BASEPRI_MAX(1u<<(8u-__NVIC_PRIO_BITS));__DSB();__ISB();
    if(!key)control_entered=DWT->CYCCNT;
    return key;
}
void Board_ExitControlCritical(uint32_t key)
{
    if(!key){
        uint32_t elapsed=DWT->CYCCNT-control_entered;
        if(elapsed>board_max_control_mask_ticks)board_max_control_mask_ticks=elapsed;
    }
    __set_BASEPRI(key);
}
/* Base-priority masking shares CORDIC with the HSO in the ADC interrupt;
 * timer update and hardware Break stay available. The two reads consume both results. */
bool Board_SinCos(void *context,float angle,float *sine,float *cosine)
{
 (void)context;
 if(!sine || !cosine || !isfinite(angle))return false;
 const float pi=3.14159265359f, turn=6.28318530718f;
 if(angle>pi)angle-=turn;
 else if(angle < -pi)angle+=turn;
 if(fabsf(angle)>pi)angle=remainderf(angle,turn);
 const float scaled=angle*(2147483648.0f/pi);
 const int32_t q=scaled>=2147483648.0f?INT32_MAX:
                 scaled<=-2147483648.0f?INT32_MIN:(int32_t)scaled;
 const uint32_t key=Board_EnterControlCritical();
 CORDIC->CSR=LL_CORDIC_FUNCTION_COSINE|LL_CORDIC_PRECISION_6CYCLES|
             LL_CORDIC_NBWRITE_2|LL_CORDIC_NBREAD_2;
 CORDIC->WDATA=(uint32_t)q;
 CORDIC->WDATA=INT32_MAX;
 const int32_t c=(int32_t)CORDIC->RDATA;
 const int32_t s=(int32_t)CORDIC->RDATA;
 Board_ExitControlCritical(key);
 *sine=s*(1.0f/2147483648.0f);*cosine=c*(1.0f/2147483648.0f);
 return true;
}
float Board_Phase(void *context,float y,float x)
{
 (void)context;
 if(!isfinite(x) || !isfinite(y))return NAN;
 const float maximum=fmaxf(fabsf(x),fabsf(y));
 if(maximum==0.0f)return 0.0f;
 /* Common scale preserves atan2 and leaves headroom for CORDIC modulus. */
 const int32_t qx=(int32_t)((x/maximum)*1073741824.0f);
 const int32_t qy=(int32_t)((y/maximum)*1073741824.0f);
 const uint32_t key=Board_EnterControlCritical();
 CORDIC->CSR=LL_CORDIC_FUNCTION_PHASE|LL_CORDIC_PRECISION_6CYCLES|LL_CORDIC_NBWRITE_2;
 CORDIC->WDATA=(uint32_t)qx;
 CORDIC->WDATA=(uint32_t)qy;
 const int32_t phase=(int32_t)CORDIC->RDATA;
 Board_ExitControlCritical(key);
 return phase*(3.14159265359f/2147483648.0f);
}
void Board_SetLed(bool on){HAL_GPIO_WritePin(LED1_GPIO_Port,LED1_Pin,on?GPIO_PIN_RESET:GPIO_PIN_SET);}
bool Board_KeyPressed(void){return HAL_GPIO_ReadPin(USER_KEY_GPIO_Port,USER_KEY_Pin)==GPIO_PIN_RESET;}
void Board_EmergencyDisable(void){
 __HAL_RCC_GPIOE_CLK_ENABLE();__HAL_RCC_TIM1_CLK_ENABLE();
 TIM1->BDTR&=~TIM_BDTR_MOE; TIM1->DIER&=~TIM_DIER_BIE;
 GPIOE->BSRR=0x3f000000u; GPIOE->MODER=(GPIOE->MODER&~0x0fff0000u)|0x05550000u;
 emergency=true;__DSB();
}
bool Board_IsEmergencyLatched(void){return emergency;}
PlatformStatus_t Board_ClearEmergency(void){
 uint32_t k=Board_EnterCritical();
 bool ok=!(TIM1->BDTR&TIM_BDTR_MOE) && (GPIOE->IDR&0xc000u)==0xc000u;
 if(ok){__HAL_TIM_CLEAR_FLAG(&htim1,TIM_FLAG_BREAK|TIM_FLAG_BREAK2);emergency=false;}
 Board_ExitCritical(k);return ok?PLATFORM_OK:PLATFORM_IO_ERROR;
}
static int sample_code(float cycles){
 const float choices[]={2.5f,6.5f,12.5f,24.5f,47.5f,92.5f,247.5f,640.5f};
 for(int i=0;i<8;i++)if(cycles==choices[i])return i;
 return -1;
}
static PlatformStatus_t configure_opamps(void){
 const float gains[]={2,4,8,16,32,64};
 const uint32_t codes[]={OPAMP_PGA_GAIN_2_OR_MINUS_1,OPAMP_PGA_GAIN_4_OR_MINUS_3,
  OPAMP_PGA_GAIN_8_OR_MINUS_7,OPAMP_PGA_GAIN_16_OR_MINUS_15,
  OPAMP_PGA_GAIN_32_OR_MINUS_31,OPAMP_PGA_GAIN_64_OR_MINUS_63};
 unsigned i=0;while(i<6u && gains[i]!=BOARD_CURRENT_PGA_GAIN)++i;
 if(i==6u)return PLATFORM_BAD_CONFIG;
 OPAMP_HandleTypeDef *amps[]={&hopamp1,&hopamp2,&hopamp3};
 for(unsigned j=0;j<3u;++j){
  OPAMP_HandleTypeDef *h=amps[j];
  if((h->Instance->CSR&OPAMP_CSR_OPAMPxEN) || h->Init.Mode!=OPAMP_PGA_MODE ||
     h->Init.NonInvertingInput!=OPAMP_NONINVERTINGINPUT_IO0 ||
     h->Init.PgaConnect!=OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS ||
     h->Init.InternalOutput!=ENABLE || h->Init.PowerMode!=OPAMP_POWERMODE_HIGHSPEED ||
     h->Init.TimerControlledMuxmode!=OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE)return PLATFORM_BAD_CONFIG;
  h->Init.PgaGain=codes[i];
#ifdef CURRENT_SWEEP_UV_PAIR
  if(j==2u){
   /* OPAMP3 reaches ADC1_IN12 through PB1. The R010 schematic leaves
    * PB1 disconnected; OPAINTOEN=1 would disconnect this output pad. */
   const GPIO_InitTypeDef pin={.Pin=GPIO_PIN_1,.Mode=GPIO_MODE_ANALOG,.Pull=GPIO_NOPULL};
   HAL_GPIO_Init(GPIOB,&pin);
   h->Init.InternalOutput=DISABLE;
  }
#endif
  if(HAL_OPAMP_Init(h)!=HAL_OK)return PLATFORM_IO_ERROR;
 }
 return PLATFORM_OK;
}
bool Board_ReadTimingClocks(uint32_t *timer_hz,uint32_t *adc_hz)
{
 const uint32_t adc=HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC12);
 if(adc!=BOARD_ADC_HZ || SystemCoreClock!=BOARD_TIMER_HZ ||
    HAL_RCC_GetPCLK2Freq()!=SystemCoreClock || HAL_RCC_GetPCLK1Freq()!=SystemCoreClock)return false;
 *timer_hz=SystemCoreClock;
 *adc_hz=adc;
 return true;
}
PlatformStatus_t Board_Configure(const BoardTiming_t *settings){
 if(!settings || (TIM1->CR1&TIM_CR1_CEN) || (TIM1->BDTR&TIM_BDTR_MOE) || ((ADC1->CR|ADC2->CR)&ADC_CR_ADEN))return PLATFORM_BAD_CONFIG;
#ifdef BOARD_CCM_FOC
 /* The linked instruction alias shares physical SRAM with the stack reserve. */
 memcpy(__foc_ccm_start,__foc_ccm_load,(uintptr_t)__foc_ccm_end-(uintptr_t)__foc_ccm_start);
 __DSB();__ISB();
#endif
 float sine,cosine;
 if(!__HAL_RCC_CORDIC_IS_CLK_ENABLED() ||
    !Board_SinCos(NULL,0.0f,&sine,&cosine) || fabsf(sine)>1.0e-5f || cosine<0.99999f ||
    !Board_SinCos(NULL,1.57079632679f,&sine,&cosine) || sine<0.99999f || fabsf(cosine)>1.0e-5f)
  return PLATFORM_BAD_CONFIG;
 if(!(fabsf(Board_Phase(NULL,0.25f,-0.25f)-2.35619449019f)<1.0e-5f &&
      fabsf(Board_Phase(NULL,-0.125f,0.125f)+0.78539816339f)<1.0e-5f))return PLATFORM_BAD_CONFIG;
 if(TIM1->PSC!=settings->pwm_psc ||
    (TIM1->CR1&TIM_CR1_CMS)!=TIM_COUNTERMODE_CENTERALIGNED1 ||
    (ADC1->JSQR&ADC_JSQR_JL)!=0u || ((ADC1->JSQR>>ADC_JSQR_JSQ1_Pos)&31u)!=13u ||
    (ADC2->JSQR&ADC_JSQR_JL)!=1u || ((ADC2->JSQR>>ADC_JSQR_JSQ1_Pos)&31u)!=18u ||
    ((ADC2->JSQR>>ADC_JSQR_JSQ2_Pos)&31u)!=16u ||
    (ADC2->JSQR&ADC_JSQR_JEXTSEL)!=(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) ||
    (ADC2->SQR1&(ADC_SQR1_L|ADC_SQR1_SQ1|ADC_SQR1_SQ2|ADC_SQR1_SQ3))!=
      (1u|(8u<<ADC_SQR1_SQ1_Pos)|(7u<<ADC_SQR1_SQ2_Pos)) ||
    (ADC2->CFGR&(ADC_CFGR_EXTSEL|ADC_CFGR_EXTEN|ADC_CFGR_DMACFG))!=
      ((ADC_EXTERNALTRIG_T3_TRGO&ADC_CFGR_EXTSEL)|ADC_EXTERNALTRIGCONVEDGE_RISINGFALLING|ADC_CFGR_DMACFG) ||
    !hadc2.DMA_Handle || hadc2.DMA_Handle->Instance!=DMA1_Channel2 ||
    hadc2.DMA_Handle->Init.Request!=DMA_REQUEST_ADC2 || hadc2.DMA_Handle->Init.Mode!=DMA_CIRCULAR ||
    (TIM3->CR1&(TIM_CR1_CEN|TIM_CR1_ARPE)) || TIM3->PSC ||
    (TIM3->SMCR&(TIM_SMCR_SMS|TIM_SMCR_TS))!=(TIM_SLAVEMODE_TRIGGER|TIM_TS_ITR0) ||
    (TIM3->CR2&TIM_CR2_MMS)!=TIM_TRGO_OC1REF ||
    !htim3.hdma[TIM_DMA_ID_CC1] || htim3.hdma[TIM_DMA_ID_CC1]->Instance!=DMA1_Channel3 ||
    htim3.hdma[TIM_DMA_ID_CC1]->Init.Request!=DMA_REQUEST_TIM3_CH1 ||
    htim3.hdma[TIM_DMA_ID_CC1]->Init.Direction!=DMA_MEMORY_TO_PERIPH ||
    htim3.hdma[TIM_DMA_ID_CC1]->Init.Mode!=DMA_CIRCULAR ||
    htim3.hdma[TIM_DMA_ID_CC1]->Init.PeriphDataAlignment!=DMA_PDATAALIGN_WORD ||
    htim3.hdma[TIM_DMA_ID_CC1]->Init.MemDataAlignment!=DMA_MDATAALIGN_WORD ||
    (ADC12_COMMON->CCR&(ADC_CCR_DUAL|ADC_CCR_CKMODE|ADC_CCR_PRESC)) ||
    (ADC1->JSQR&ADC_JSQR_JEXTSEL)!=(ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL) ||
    (ADC1->SQR1&(ADC_SQR1_L|ADC_SQR1_SQ1|ADC_SQR1_SQ2))!=
      (1u|(6u<<ADC_SQR1_SQ1_Pos)|(1u<<ADC_SQR1_SQ2_Pos)) ||
    (ADC1->CFGR&(ADC_CFGR_EXTSEL|ADC_CFGR_EXTEN|ADC_CFGR_DMACFG))!=
      ((ADC_EXTERNALTRIG_T3_TRGO&ADC_CFGR_EXTSEL)|ADC_EXTERNALTRIGCONVEDGE_RISINGFALLING|ADC_CFGR_DMACFG) ||
    !hadc1.DMA_Handle || hadc1.DMA_Handle->Instance!=DMA1_Channel1 ||
    hadc1.DMA_Handle->Init.Request!=DMA_REQUEST_ADC1 || hadc1.DMA_Handle->Init.Mode!=DMA_CIRCULAR ||
    (TIM3->CCMR2&(TIM_CCMR2_CC4S|TIM_CCMR2_OC4M))!=(TIM_OCMODE_PWM2<<8) ||
    (TIM3->DIER&TIM_DIER_CC4IE) ||
    hadc1.Init.ClockPrescaler!=ADC_CLOCK_ASYNC_DIV1 ||
    hadc1.Init.Resolution!=ADC_RESOLUTION_12B ||
    hadc2.Init.ClockPrescaler!=ADC_CLOCK_ASYNC_DIV1 || hadc2.Init.Resolution!=ADC_RESOLUTION_12B ||
    !(TIM1->BDTR&TIM_BDTR_BKE) || (TIM1->BDTR&(TIM_BDTR_BKP|TIM_BDTR_AOE|TIM_BDTR_LOCK)) ||
    !(TIM1->AF1&TIM1_AF1_BKINE) ||
    (TIM1->CCMR1&(TIM_CCMR1_OC1M|TIM_CCMR1_OC2M))!=(TIM_OCMODE_PWM1|(TIM_OCMODE_PWM1<<8)) ||
    (TIM1->CCMR2&(TIM_CCMR2_OC3M|TIM_CCMR2_OC4M))!=(TIM_OCMODE_PWM1|(TIM_OCMODE_PWM2<<8)) ||
    (TIM1->CR2&(TIM_CR2_MMS|TIM_CR2_MMS2))!=(TIM_TRGO_UPDATE|TIM_TRGO2_OC4REF) ||
    (TIM1->CCER&(TIM_CCER_CC1P|TIM_CCER_CC1NP|TIM_CCER_CC2P|TIM_CCER_CC2NP|TIM_CCER_CC3P|TIM_CCER_CC3NP)) ||
    (TIM1->CCMR1&(TIM_CCMR1_OC1PE|TIM_CCMR1_OC2PE))!=(TIM_CCMR1_OC1PE|TIM_CCMR1_OC2PE) ||
    !(TIM1->CCMR2&TIM_CCMR2_OC3PE))return PLATFORM_BAD_CONFIG;
 uint32_t injected_oversampling;
 switch(settings->current_oversampling){
 case 1u: injected_oversampling=0u;break;
 case 2u: injected_oversampling=ADC_CFGR2_JOVSE|ADC_OVERSAMPLING_RATIO_2|ADC_RIGHTBITSHIFT_1;break;
 case 4u: injected_oversampling=ADC_CFGR2_JOVSE|ADC_OVERSAMPLING_RATIO_4|ADC_RIGHTBITSHIFT_2;break;
 default: return PLATFORM_BAD_CONFIG;
 }
 if((ADC1->CFGR|ADC2->CFGR)&(ADC_CFGR_ALIGN|ADC_CFGR_JAUTO))return PLATFORM_BAD_CONFIG;
 int a=sample_code(BOARD_CURRENT_ADC_CYCLES),b=sample_code(BOARD_VBUS_ADC_CYCLES);
 int v=sample_code(BOARD_TERMINAL_ADC_CYCLES);
 if(a<0 || b<0 || v<0 || !(BOARD_GATE_VCC_V==8u || BOARD_GATE_VCC_V==10u || BOARD_GATE_VCC_V==12u || BOARD_GATE_VCC_V==15u) ||
    !(BOARD_GATE_VDS_DEGLITCH_US==2u || BOARD_GATE_VDS_DEGLITCH_US==3u || BOARD_GATE_VDS_DEGLITCH_US==4u || BOARD_GATE_VDS_DEGLITCH_US==6u))
    return PLATFORM_BAD_CONFIG;
 PlatformStatus_t amps=configure_opamps();if(amps!=PLATFORM_OK)return amps;
 timing=*settings;
 CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
 /* TIM1 UG also appears on TRGO in reset mode. Arm TIM3 only after ADC2 DMA is ready. */
 CLEAR_BIT(TIM3->SMCR,TIM_SMCR_SMS);CLEAR_BIT(TIM3->CR1,TIM_CR1_CEN);TIM3->CNT=0;
 MODIFY_REG(TIM1->CR2,TIM_CR2_MMS|TIM_CR2_MMS2,TIM_TRGO_RESET|TIM_TRGO2_RESET);
 MODIFY_REG(TIM1->CR1,TIM_CR1_CKD,TIM_CLOCKDIVISION_DIV1);
 TIM1->ARR=timing.pwm_arr;TIM1->RCR=timing.pwm_rcr;
 TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=0;
 TIM1->CCR4=timing.phase_ccr;
 MODIFY_REG(TIM1->BDTR,TIM_BDTR_DTG,timing.deadtime_dtg);
 htim1.Init.Period=timing.pwm_arr;htim1.Init.RepetitionCounter=TIM1->RCR;htim1.Init.ClockDivision=TIM_CLOCKDIVISION_DIV1;
 TIM1->EGR=TIM_EGR_UG;TIM1->SR=0;TIM1->CNT=0;
 uint32_t trigger=ADC_EXTERNALTRIGINJEC_T1_TRGO2&ADC_JSQR_JEXTSEL;
 uint32_t edge=timing.phase_falling?ADC_EXTERNALTRIGINJECCONV_EDGE_FALLING:ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
 if(timing.current_on_tim3){
  trigger=ADC_EXTERNALTRIGINJEC_T3_CC4&ADC_JSQR_JEXTSEL;
  edge=ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
 }
 const uint32_t injected_source=ADC_JSQR_JEXTSEL|ADC_JSQR_JEXTEN;
#ifdef SWEEP_CENTERED_CURRENT
 /* Static contexts with the injected queues disabled. Program both before
  * either converter is enabled, including the trigger in the same write. */
 SET_BIT(ADC1->CFGR,ADC_CFGR_JQDIS);
 SET_BIT(ADC2->CFGR,ADC_CFGR_JQDIS);
 ADC1->JSQR=trigger|edge|BOARD_CENTERED_ADC1_RANKS;
 ADC2->JSQR=trigger|edge|BOARD_CENTERED_ADC2_RANKS;
 if (!(ADC1->CFGR&ADC_CFGR_JQDIS) || !(ADC2->CFGR&ADC_CFGR_JQDIS) ||
     ADC1->JSQR!=(trigger|edge|BOARD_CENTERED_ADC1_RANKS) ||
     ADC2->JSQR!=(trigger|edge|BOARD_CENTERED_ADC2_RANKS)) return PLATFORM_IO_ERROR;
#else
 MODIFY_REG(ADC1->JSQR,injected_source,trigger|edge);
 MODIFY_REG(ADC2->JSQR,injected_source,trigger|edge);
#endif
#ifdef CURRENT_SWEEP_UV_PAIR
 /* Sample U (OPAMP3/ADC1_IN12) and V (OPAMP2/ADC2_IN16) on the same
  * trigger. ADC2's second rank keeps its JEOS IRQ later than ADC1. */
 const uint32_t sweep_rank_mask=ADC_JSQR_JL|ADC_JSQR_JSQ1|ADC_JSQR_JSQ2;
 const uint32_t sweep_adc1_ranks=12u<<ADC_JSQR_JSQ1_Pos;
 const uint32_t sweep_adc2_ranks=1u|(16u<<ADC_JSQR_JSQ1_Pos)|(16u<<ADC_JSQR_JSQ2_Pos);
 MODIFY_REG(ADC1->JSQR,sweep_rank_mask,sweep_adc1_ranks);
 MODIFY_REG(ADC2->JSQR,sweep_rank_mask,sweep_adc2_ranks);
 if((ADC1->JSQR&sweep_rank_mask)!=sweep_adc1_ranks ||
    (ADC2->JSQR&sweep_rank_mask)!=sweep_adc2_ranks)return PLATFORM_IO_ERROR;
#endif
#ifdef SHUNT_PROBE_PHASE
 /* PC1/ADC1_IN7 and PC0/ADC2_IN6 provide the equal-duration padding ranks.
  * Regular sampling uses those physical inputs on the opposite converters. */
 const uint32_t ranks=ADC_JSQR_JL|ADC_JSQR_JSQ1|ADC_JSQR_JSQ2|ADC_JSQR_JSQ3|ADC_JSQR_JSQ4;
 const uint32_t early=SHUNT_PROBE_PHASE==1?18u:16u;
 const uint32_t one=2u|(13u<<ADC_JSQR_JSQ1_Pos)|(7u<<ADC_JSQR_JSQ2_Pos)|(13u<<ADC_JSQR_JSQ3_Pos);
 const uint32_t two=3u|(early<<ADC_JSQR_JSQ1_Pos)|(6u<<ADC_JSQR_JSQ2_Pos)|
      (18u<<ADC_JSQR_JSQ3_Pos)|(16u<<ADC_JSQR_JSQ4_Pos);
 const uint32_t pad=(uint32_t)sample_code(SHUNT_PROBE_PAD_CYCLES);
 MODIFY_REG(ADC1->SMPR1,ADC_SMPR1_SMP7,pad<<ADC_SMPR1_SMP7_Pos);
 MODIFY_REG(ADC2->SMPR1,ADC_SMPR1_SMP6,pad<<ADC_SMPR1_SMP6_Pos);
 MODIFY_REG(ADC1->JSQR,ranks,one);MODIFY_REG(ADC2->JSQR,ranks,two);
 if((ADC1->JSQR&ranks)!=one || (ADC2->JSQR&ranks)!=two ||
    (ADC1->SMPR1&ADC_SMPR1_SMP7)!=(pad<<ADC_SMPR1_SMP7_Pos) ||
    (ADC2->SMPR1&ADC_SMPR1_SMP6)!=(pad<<ADC_SMPR1_SMP6_Pos))return PLATFORM_BAD_CONFIG;
#endif
#ifdef ADC_V_PAD_OBSERVE
 /* U, PA7 direct, V through OPAMP2, PA7 direct. The direct channels are
    diagnostic only. W remains on ADC1/OPAMP1. */
 const uint32_t v_pad_mask=ADC_JSQR_JL|ADC_JSQR_JSQ1|ADC_JSQR_JSQ2|ADC_JSQR_JSQ3|ADC_JSQR_JSQ4;
 const uint32_t v_pad_ranks=3u|(18u<<ADC_JSQR_JSQ1_Pos)|(4u<<ADC_JSQR_JSQ2_Pos)|
      (16u<<ADC_JSQR_JSQ3_Pos)|(4u<<ADC_JSQR_JSQ4_Pos);
 MODIFY_REG(ADC2->JSQR,v_pad_mask,v_pad_ranks);
 MODIFY_REG(ADC2->SMPR1,ADC_SMPR1_SMP4,(uint32_t)a<<ADC_SMPR1_SMP4_Pos);
 if((ADC2->JSQR&v_pad_mask)!=v_pad_ranks)return PLATFORM_BAD_CONFIG;
#endif
 /* TIM1 UEV starts TIM3 for one control frame. CC4 marks the end of four paired scans.
  * Each CC1 toggle starts both ADC regular scans and DMA supplies the next match. */
 CLEAR_BIT(TIM3->CCER,TIM_CCER_CC1E);
 MODIFY_REG(TIM3->CCMR1,TIM_CCMR1_OC1M|TIM_CCMR1_OC1PE|TIM_CCMR1_OC1FE,TIM_OCMODE_TOGGLE);
 CLEAR_BIT(TIM3->CCMR2,TIM_CCMR2_OC4PE);
 CLEAR_BIT(TIM3->CR2,TIM_CR2_CCDS);
 SET_BIT(TIM3->CR1,TIM_CR1_OPM);
 TIM3->CCR1=timing.terminal_first_ticks;
 TIM3->CCR4=timing.tim3_cc4;
 TIM3->ARR=timing.tim3_arr;
 TIM3->CCER|=TIM_CCER_CC1E|TIM_CCER_CC4E;
 CLEAR_BIT(TIM3->DIER,TIM_DIER_CC1DE);
 MODIFY_REG(ADC2->SMPR1,ADC_SMPR1_SMP8|ADC_SMPR1_SMP7,
    ((uint32_t)v<<ADC_SMPR1_SMP8_Pos)|((uint32_t)v<<ADC_SMPR1_SMP7_Pos));
 CLEAR_BIT(ADC2->CFGR,ADC_CFGR_JDISCEN|ADC_CFGR_CONT|ADC_CFGR_DMAEN);
 CLEAR_BIT(ADC1->CFGR,ADC_CFGR_JDISCEN|ADC_CFGR_CONT|ADC_CFGR_DMAEN);
 MODIFY_REG(ADC1->SMPR1,ADC_SMPR1_SMP6,(uint32_t)v<<ADC_SMPR1_SMP6_Pos);
 MODIFY_REG(ADC1->SMPR1,ADC_SMPR1_SMP1,(uint32_t)b<<ADC_SMPR1_SMP1_Pos);
#ifdef CURRENT_SWEEP_UV_PAIR
 MODIFY_REG(ADC1->SMPR2,ADC_SMPR2_SMP12,(uint32_t)a<<ADC_SMPR2_SMP12_Pos);
#else
 MODIFY_REG(ADC1->SMPR2,ADC_SMPR2_SMP13,(uint32_t)a<<ADC_SMPR2_SMP13_Pos);
#endif
 MODIFY_REG(ADC2->SMPR2,ADC_SMPR2_SMP16|ADC_SMPR2_SMP18,
   ((uint32_t)a<<ADC_SMPR2_SMP16_Pos)|((uint32_t)a<<ADC_SMPR2_SMP18_Pos));
#ifdef SWEEP_CENTERED_CURRENT
 if ((ADC1->SMPR2&ADC_SMPR2_SMP13)!=((uint32_t)a<<ADC_SMPR2_SMP13_Pos) ||
     (ADC2->SMPR2&(ADC_SMPR2_SMP16|ADC_SMPR2_SMP18))!=
       (((uint32_t)a<<ADC_SMPR2_SMP16_Pos)|((uint32_t)a<<ADC_SMPR2_SMP18_Pos)))
  return PLATFORM_IO_ERROR;
#endif
 /* CubeMX owns the channel layout. Apply the solved injection settings
  * before enabling the ADCs and keep the regular DMA data on its original scale. */
 const uint32_t oversampling_mask=ADC_CFGR2_JOVSE|ADC_CFGR2_ROVSE|ADC_CFGR2_OVSR|ADC_CFGR2_OVSS;
 MODIFY_REG(ADC1->CFGR2,oversampling_mask,injected_oversampling);
 MODIFY_REG(ADC2->CFGR2,oversampling_mask,injected_oversampling);
 HAL_NVIC_SetPriority(TIM1_BRK_TIM15_IRQn,0,0);HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn,0,0);
 HAL_NVIC_SetPriority(TIM2_IRQn,0,0);HAL_NVIC_SetPriority(ADC1_2_IRQn,1,0);HAL_NVIC_SetPriority(SysTick_IRQn,2,0);
 /* Status bytes may wait behind PendSV. The I2C error and hardware Break retain priority. */
 HAL_NVIC_SetPriority(I2C3_EV_IRQn,4u,0u);
 if((ADC1->CFGR2&oversampling_mask)!=injected_oversampling ||
    (ADC2->CFGR2&oversampling_mask)!=injected_oversampling ||
    (ADC1->JSQR&injected_source)!=(trigger|edge) || (ADC2->JSQR&injected_source)!=(trigger|edge) ||
    (timing.current_on_tim3 && (TIM3->CCR4!=timing.phase_trigger_ticks || timing.carrier_frame_enabled)) ||
    TIM1->ARR!=timing.pwm_arr || TIM1->PSC!=timing.pwm_psc || TIM1->RCR!=timing.pwm_rcr ||
    TIM1->CCR4!=timing.phase_ccr || TIM3->ARR!=timing.tim3_arr ||
    TIM3->CCR1!=timing.terminal_first_ticks || TIM3->CCR4!=timing.tim3_cc4 ||
    (TIM1->BDTR&TIM_BDTR_DTG)!=timing.deadtime_dtg)return PLATFORM_IO_ERROR;
 return PLATFORM_OK;
}
