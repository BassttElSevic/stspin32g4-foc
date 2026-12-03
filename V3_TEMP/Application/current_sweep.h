#ifndef CURRENT_SWEEP_H
#define CURRENT_SWEEP_H

#include "pwm_driver.h"
#include "math_tool.h"
#include <stddef.h>

typedef enum { SWEEP_DRIVE, SWEEP_COMPLETE, SWEEP_INVALID, SWEEP_VOLTAGE_INVALID } SweepStep_t;
#ifdef M3508_BENCH
#include "adc_driver.h"
#ifdef M3508_WINDING
bool CurrentSweep_CheckWindingBus(const AdcFrame_t *frame);
#ifdef M3508_AXIS_PROBE
#include "current_sensing.h"
size_t CurrentSweep_AxisCalibration(const CurrentSensing_t *sense, uint8_t *dst, size_t capacity);
#ifndef AXIS_PROBE_CYCLES
#define AXIS_PROBE_CYCLES 35
#endif
enum { AXIS_STAGES=8, AXIS_HALF=512, AXIS_CYCLES=AXIS_PROBE_CYCLES, AXIS_NEUTRAL=128,
       AXIS_STAGE_FRAMES=4*AXIS_HALF, CURRENT_SWEEP_DRIVE_SAMPLES=AXIS_STAGES*AXIS_STAGE_FRAMES };
#else
enum { M3508_WIND_CAL=3, M3508_WIND_DC=8, M3508_WIND_MAX_TONES=3,
#ifdef M3508_RESISTANCE
       M3508_WIND_TONES=0,
#else
       M3508_WIND_TONES=M3508_WIND_MAX_TONES,
#endif
       M3508_WIND_HALF=2048, M3508_WIND_SETTLE=2048,
       CURRENT_SWEEP_DRIVE_SAMPLES=(M3508_WIND_CAL+M3508_WIND_DC+2*M3508_WIND_TONES)*
                                   (M3508_WIND_SETTLE+2*M3508_WIND_HALF) };
#endif
#else
enum { M3508_LOOP_TONES=12, M3508_IMPEDANCE_TONES=3, M3508_DC_POINTS=3,
       M3508_AC_HALF=2048, M3508_DC_HALF=3072,
       M3508_SETTLE=2048, M3508_TONES=M3508_LOOP_TONES+M3508_IMPEDANCE_TONES,
       CURRENT_SWEEP_DRIVE_SAMPLES=M3508_DC_POINTS*(M3508_SETTLE+2*M3508_DC_HALF)+
                                   2*M3508_TONES*(M3508_SETTLE+2*M3508_AC_HALF) };
#endif
SweepStep_t CurrentSweep_Step(PhaseCurrent_t current,const AdcFrame_t *frame,PwmCommand_t *out);
size_t CurrentSweep_Capabilities(uint8_t *dst,size_t capacity);
size_t CurrentSweep_BenchResult(char kind,unsigned index,uint8_t *dst,size_t capacity);
#else
enum { CURRENT_SWEEP_DRIVE_SAMPLES=32768 };
SweepStep_t CurrentSweep_Step(PhaseCurrent_t current, float bus_v, uint32_t current_tick,
                              uint32_t latch_tick, PwmCommand_t *out);
size_t CurrentSweep_Bin(unsigned index, uint8_t *dst, size_t capacity);
#endif
bool CurrentSweep_Begin(float sample_period_s, uint32_t tick_hz);
void CurrentSweep_Abort(void);
float CurrentSweep_Progress(void);

#endif
