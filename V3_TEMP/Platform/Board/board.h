#ifndef BOARD_H
#define BOARD_H
#include <stdbool.h>
#include <stdint.h>
#include "board_config.h"
#include "timing_solver.h"
typedef enum { PLATFORM_OK,PLATFORM_BUSY,PLATFORM_NO_DATA,PLATFORM_BAD_CONFIG,
 PLATFORM_IO_ERROR,PLATFORM_TIMEOUT,PLATFORM_INVALID_DATA,PLATFORM_DEADLINE_MISSED } PlatformStatus_t;
/* Pure calculation, Hz inputs, no I/O. BAD_CONFIG means no feasible window. */
PlatformStatus_t Board_CalculateTiming(uint32_t timer_hz,uint32_t adc_hz,uint32_t pwm_hz,
 float modulation_cap,BoardTiming_t *out);
TimingStatus_t Board_SolveTimingWithStride(uint32_t timer_hz,uint32_t adc_hz,uint32_t pwm_hz,
 float modulation_cap,unsigned observer_stride,BoardTiming_t *out);
/* Commissioned project profile (implemented by configuration assembly). */
TimingStatus_t Board_SolveTiming(uint32_t timer_hz,uint32_t adc_hz,uint32_t pwm_hz,
    float modulation_cap,BoardTiming_t *out);
/* Check the commissioned clock tree, then apply solved settings with PWM/ADC off. */
bool Board_ReadTimingClocks(uint32_t *timer_hz,uint32_t *adc_hz);
PlatformStatus_t Board_Configure(const BoardTiming_t *settings);
const BoardTiming_t *Board_Timing(void);
uint32_t Board_NowTicks(void);
uint32_t Board_NowMs(void);
float Board_Phase(void *context,float y,float x);
bool Board_SinCos(void *context,float angle_rad,float *sine,float *cosine);
void Board_SetLed(bool on);
bool Board_KeyPressed(void);
uint32_t Board_EnterCritical(void);
void Board_ExitCritical(uint32_t key);
/* Shared control-state update: ADC and lower priorities masked; Break/UEV remain live. */
uint32_t Board_EnterControlCritical(void);
void Board_ExitControlCritical(uint32_t key);
void Board_EmergencyDisable(void);
bool Board_IsEmergencyLatched(void);
PlatformStatus_t Board_ClearEmergency(void);
#endif
