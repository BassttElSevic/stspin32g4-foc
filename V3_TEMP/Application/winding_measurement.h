#ifndef M3508_WINDING_MEASUREMENT_H
#define M3508_WINDING_MEASUREMENT_H
#include "adc_driver.h"
#include "math_tool.h"
#include <math.h>
#include <stddef.h>

enum { SLOTS = ADC_VOLTAGE_SWEEP_SLOTS };
typedef struct { float re, im; } Complex;
typedef struct {
    float hz;
    Complex step, rank_rotation[SLOTS][2];
} Tone;
typedef struct { Complex current[2], terminal[3]; } AcSum;
typedef struct { float phase[3], bus; unsigned slot; } VoltageSample;

static inline Complex rotation(float angle)
{
    return (Complex){cosf(angle), sinf(angle)};
}

static inline Complex multiply(Complex a, Complex b)
{
    return (Complex){a.re*b.re - a.im*b.im, a.re*b.im + a.im*b.re};
}

static inline void demodulate(Complex *sum, float sample, Complex phase)
{
    sum->re += sample*phase.re;
    sum->im -= sample*phase.im;
}

static inline float alpha(float u, float v, float w)
{
    return ((u-w)+(u-v))/3.0f;
}

static inline float beta(float v, float w) { return (v-w)*0.57735026919f; }

void WindingVoltage_Reset(const BoardTiming_t *t, unsigned half_frames);
void WindingVoltage_PrepareTone(Tone *tone, unsigned cycles, unsigned half_frames, float dt);
bool WindingVoltage_CheckBus(const AdcFrame_t *frame, unsigned stage, unsigned position);
bool WindingVoltage_FrameReady(const AdcFrame_t *frame, unsigned stage, unsigned position);
bool WindingVoltage_Read(const AdcFrame_t *frame, VoltageSample *sample);
#ifdef M3508_AXIS_PROBE
bool WindingVoltage_PeekCoast(const AdcFrame_t *frame, uint16_t phase[3], uint32_t *center_tick);
#endif
bool WindingVoltage_NextWindow(bool require_full, bool next_stage);
size_t WindingVoltage_FaultRecord(unsigned index, uint8_t *dst, size_t capacity);

static inline void accumulate_ac(AcSum *sum, const Tone *tone, DQ_t current, const VoltageSample *sample, Complex oscillator)
{
    demodulate(&sum->current[0], current.d, oscillator);
    demodulate(&sum->current[1], current.q, oscillator);
    Complex rank1 = multiply(oscillator, tone->rank_rotation[sample->slot][0]);
    Complex rank2 = multiply(oscillator, tone->rank_rotation[sample->slot][1]);
    /* Balanced coherent cycles in every slot reject constant baselines. Center
       before summation to preserve small AC terms against the large common mode. */
    demodulate(&sum->terminal[0], sample->phase[0]-12.0f, rank1);
    demodulate(&sum->terminal[1], sample->phase[1]-12.0f, rank2);
    demodulate(&sum->terminal[2], sample->phase[2]-12.0f, rank1);
}

#endif
