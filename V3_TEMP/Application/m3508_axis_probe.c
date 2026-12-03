#ifdef M3508_AXIS_PROBE
#include "current_sweep.h"
#include "control_config.h"
#include "sampling_config.h"
#include "system_config.h"
#include "voltage_model.h"
#include "winding_adc_timing.h"
#include "winding_measurement.h"
#include <string.h>

#ifndef AXIS_PROBE_MV
#define AXIS_PROBE_MV 120
#endif
enum { RAMP_FRAMES=256, GRID_COUNT=AXIS_HALF/2 };
_Static_assert(AXIS_CYCLES == 21 || AXIS_CYCLES == 35 || AXIS_CYCLES == 55,
               "Select a supported carrier cycle count");
_Static_assert(AXIS_PROBE_MV == 120 || AXIS_PROBE_MV == 180, "Select a supported peak voltage");
_Static_assert(AXIS_HALF % SLOTS == 0 && AXIS_HALF/SLOTS < 255 && AXIS_CYCLES % 2 == 1,
               "Each PWM slot gets a balanced set of carrier phases");
_Static_assert(AXIS_NEUTRAL + RAMP_FRAMES < AXIS_HALF, "Settle before opening the window");
static const float peak_v = AXIS_PROBE_MV / 1000.0f;
static Tone tone;
static Complex oscillator;
static AcSum data[AXIS_STAGES][2][2];
static volatile unsigned stage;
static unsigned position;
static bool have_tick;
static uint32_t previous_tick;

static unsigned excitation_axis(unsigned burst)
{
    /* Reverse each successive pair: AB, BA, AB, BA. */
    return (burst/2u + burst) % 2u;
}

static float envelope(unsigned pos)
{
    unsigned distance = pos < AXIS_STAGE_FRAMES/2 ? pos : AXIS_STAGE_FRAMES-pos;
    if (distance <= AXIS_NEUTRAL) return 0.0f;
    if (distance >= AXIS_NEUTRAL+RAMP_FRAMES) return 1.0f;
    float x = (distance-AXIS_NEUTRAL)/(float)RAMP_FRAMES;
    return x*x*(3.0f-2.0f*x);
}

bool CurrentSweep_Begin(float dt, uint32_t tick_hz)
{
    const BoardTiming_t *t = Board_Timing();
    if (!t || !WindingAdc_GridValid(t) || !tick_hz || tick_hz!=t->tick_hz ||
        !(dt>0.0f) || !isfinite(dt)) return false;
    const float hz = AXIS_CYCLES/(dt*AXIS_HALF);
    /* All carriers use the same control clock as the 35-cycle 900–1100 Hz profile. */
    const float frequency_scale = AXIS_CYCLES/35.0f;
    if (!(hz>=900.0f*frequency_scale && hz<=1100.0f*frequency_scale)) return false;
    WindingVoltage_Reset(t, AXIS_HALF);
    WindingVoltage_PrepareTone(&tone, AXIS_CYCLES, AXIS_HALF, dt);
    memset(data, 0, sizeof(data));
    stage = position = 0;
    have_tick = false;
    oscillator = (Complex){1,0};
    Adc_SetPhaseVoltageSweep(true);
    return true;
}

bool CurrentSweep_CheckWindingBus(const AdcFrame_t *frame)
{
    return WindingVoltage_CheckBus(frame, stage, position);
}

SweepStep_t CurrentSweep_Step(PhaseCurrent_t current, const AdcFrame_t *frame, PwmCommand_t *out)
{
    const unsigned burst = stage;
    const BoardTiming_t *t = Board_Timing();
    if (!frame || !out || burst>=AXIS_STAGES ||
        !(frame->bus_voltage_v>=SYSTEM_BUS_MIN_V && frame->bus_voltage_v<=SYSTEM_BUS_MAX_V)) return SWEEP_INVALID;
    if (!WindingVoltage_FrameReady(frame, burst, position)) return SWEEP_VOLTAGE_INVALID;
    const uint32_t elapsed = frame->reference_tick-previous_tick;
    if ((have_tick && (elapsed<t->control_ticks-t->control_ticks/10u || elapsed>t->control_ticks+t->control_ticks/10u)) ||
        frame->next_latch_tick-frame->reference_tick>2u*t->control_ticks) return SWEEP_INVALID;
    previous_tick = frame->reference_tick;
    have_tick = true;

    if (position>=AXIS_HALF && position<3u*AXIS_HALF) {
        VoltageSample sample;
        if (!WindingVoltage_Read(frame, &sample)) return SWEEP_VOLTAGE_INVALID;
        const AlphaBeta_t amps = Math_Clarke(current);
        if (!isfinite(amps.alpha) || !isfinite(amps.beta)) return SWEEP_INVALID;
        const unsigned half = (position-AXIS_HALF)/AXIS_HALF;
        accumulate_ac(&data[burst][half][sample.slot%2u], &tone,
                      (DQ_t){amps.alpha,amps.beta}, &sample, oscillator);
    }
    /* A sine times an even envelope gives a balanced bipolar burst. No position,
     * speed or current regulator contributes any voltage command to this test. */
    const float carrier = fmaxf(-1.0f, fminf(1.0f, oscillator.im));
    const float volts = peak_v*envelope(position)*carrier;
    const AlphaBeta_t vector = excitation_axis(burst) ? (AlphaBeta_t){0,volts} : (AlphaBeta_t){volts,0};
    DutyABC_t duty;
    uint8_t sector;
    if (!SVPWM_Calculate(vector, frame->bus_voltage_v, CONTROL_MODULATION_LIMIT, &duty, &sector))
        return SWEEP_INVALID;
    *out = (PwmCommand_t){duty.a,duty.b,duty.c};
    /* Pwm_Prepare starts with three equal zero compare values. Slew only
     * the common voltage during the first neutral interval. */
    if (burst==0 && position<AXIS_NEUTRAL) {
        float common = 0.5f*position/AXIS_NEUTRAL;
        *out = (PwmCommand_t){common,common,common};
    }

    ++position;
    if (position % AXIS_HALF == 0u) {
        const bool collected = position==2u*AXIS_HALF || position==3u*AXIS_HALF;
        if (!WindingVoltage_NextWindow(collected, position==AXIS_STAGE_FRAMES))
            return SWEEP_VOLTAGE_INVALID;
        oscillator = (Complex){1,0};
    } else {
        oscillator = multiply(oscillator, tone.step);
    }
    if (position==AXIS_STAGE_FRAMES) {
        position = 0;
        stage = burst+1u;
        if (stage==AXIS_STAGES) {
            Adc_SetPhaseVoltageSweep(false);
            return SWEEP_COMPLETE;
        }
    }
    return SWEEP_DRIVE;
}

void CurrentSweep_Abort(void)
{
    Adc_SetPhaseVoltageSweep(false);
    have_tick = false;
}

float CurrentSweep_Progress(void) { return (float)stage/AXIS_STAGES; }

size_t CurrentSweep_Capabilities(uint8_t *dst, size_t capacity)
{
    if (!dst || capacity<40u) return 0;
    const BoardTiming_t *t = Board_Timing();
    const uint8_t tag[8] = {'A','X','C','1',1,AXIS_STAGES,2,2};
    const uint16_t lengths[4] = {AXIS_HALF, AXIS_STAGE_FRAMES, AXIS_CYCLES, AXIS_NEUTRAL};
    const float current_lsb = SAMPLING_ADC_REFERENCE_V/(4095.0f*SAMPLING_SHUNT_OHM*SAMPLING_EFFECTIVE_GAIN);
    const float values[6] = {AXIS_CYCLES/(AXIS_HALF*t->sample_period_s), peak_v, 1.5f,
                             t->terminal_filter_tau_s, t->terminal_volts_per_count, current_lsb};
    memcpy(dst,tag,8); memcpy(dst+8,lengths,8); memcpy(dst+16,values,24);
    return 40u;
}

size_t CurrentSweep_BenchResult(char kind, unsigned index, uint8_t *dst, size_t capacity)
{
    if (!dst) return 0;
    if (kind=='E') return WindingVoltage_FaultRecord(index,dst,capacity);
    unsigned burst = index/4u, half = index/2u%2u, grid = index%2u;
    if (kind!='M' || capacity<42u || burst>=AXIS_STAGES || stage<=burst) return 0;
    const AcSum *sum = &data[burst][half][grid];
    const Complex *p = sum->terminal;
    const float k = 2.0f/GRID_COUNT;
    const float values[8] = {
        k*sum->current[0].re,k*sum->current[0].im,k*sum->current[1].re,k*sum->current[1].im,
        k*alpha(p[0].re,p[1].re,p[2].re),k*alpha(p[0].im,p[1].im,p[2].im),
        k*beta(p[1].re,p[2].re),k*beta(p[1].im,p[2].im)};
    const uint8_t tag[8] = {'A','X','P','1',(uint8_t)burst,(uint8_t)excitation_axis(burst),(uint8_t)half,(uint8_t)grid};
    const uint16_t count = GRID_COUNT;
    memcpy(dst,tag,8); memcpy(dst+8,&count,2); memcpy(dst+10,values,32);
    return 42u;
}
#endif
