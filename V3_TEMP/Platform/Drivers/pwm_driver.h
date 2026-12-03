#ifndef PWM_DRIVER_H
#define PWM_DRIVER_H
#include "board.h"
typedef struct {float a,b,c;} PwmCommand_t;
PlatformStatus_t Pwm_StartTimebase(void);
/* Compatibility entry: arm on the next carrier update after both ADCs are ready.
 * Call with the power bridge off. Disabling immediately suppresses phase TRGO. */
void Pwm_SetSamplingEnabled(bool enabled);
PlatformStatus_t Pwm_Prepare(void);
#ifdef SIX_STEP_JOG
enum { PWM_SIX_STEP_MIN_DUTY = 30, PWM_SIX_STEP_MAX_DUTY = 45 };
/* Queue one six-step sector after bootstrap. U/V/W are 0/1/2.
 * Duty is per thousand after compensating the timer's deadtime.
 * Wait for Pwm_SixStepIsActive() before counting a newly accepted sector. */
PlatformStatus_t Pwm_SixStepSelect(uint8_t source, uint8_t sink, uint16_t duty_permille);
bool Pwm_SixStepIsActive(void);
#endif
/* True after output settling or flying capture, with no active hardware fault.
 * Read from the ADC task before publishing the first control reference. */
bool Pwm_OutputsReady(void);
#ifdef MOTOR_ENABLE_HSO
/* Precharge with a single lowest-phase low side. U/V/W are 0/1/2.
 * Off at request; only the next TIM1 epoch may turn on the clamp.
 * Commit the first synchronized duty in the last charge epoch. */
PlatformStatus_t Pwm_FlyingCharge(uint8_t low_phase,uint32_t charge_epochs);
bool Pwm_FlyingCommitDue(void);
#endif
/* Once per ADC control frame; writes next control-boundary preloads, deadline checked. */
PlatformStatus_t Pwm_Commit(const PwmCommand_t *command);
#ifdef M3508_ADC_AUDIT
void Pwm_AuditReadCompares(uint16_t ccr[3]);
#endif
uint32_t Pwm_LastWriteTick(void);
void Pwm_OnCarrierUpdate(void); /* IRQ binding is implemented by carrier_sampling.c. */
bool Pwm_AdvanceBridge(uint32_t sequence);
#if BOARD_SELECT_CURRENT_PAIR
bool Pwm_PreferVW(void);
#endif
void Pwm_Disable(void);
bool Pwm_MainOutputEnabled(void);
bool Pwm_BridgeIsOff(void);
bool Pwm_IsBootstrapActive(void);
bool Pwm_IsHardwareFaultActive(void);
bool Pwm_HasTimingFault(void);
uint32_t Pwm_ControlEpoch(void);
/* Physical ADC current reference and next TIM1 preload latch, in core ticks. */
bool Pwm_SampleTiming(uint32_t *reference_tick,uint32_t *next_latch_tick);
#endif
