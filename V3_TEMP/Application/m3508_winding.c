#if defined(M3508_WINDING) && !defined(M3508_AXIS_PROBE)
#include "current_sweep.h"
#include "control_config.h"
#include "dq_pi_tuner.h"
#include "foc.h"
#include "motor_config.h"
#include "sampling_config.h"
#include "system_config.h"
#include "winding_adc_timing.h"
#include "winding_measurement.h"
#include "winding_scale.h"
#include <math.h>
#include <string.h>

enum {
    FIRST_AC = M3508_WIND_CAL + M3508_WIND_DC,
    STAGES = FIRST_AC + 2 * M3508_WIND_TONES,
    STAGE_LENGTH = M3508_WIND_SETTLE + 2 * M3508_WIND_HALF,
    GRID_SAMPLES = M3508_WIND_HALF / 2,
    SLEW_FRAMES = 512
};
_Static_assert(SLOTS == 32 && M3508_WIND_HALF % SLOTS == 0, "Balanced PWM phase coverage");
_Static_assert(M3508_WIND_HALF / SLOTS < 255, "Per-slot counts fit a byte");
_Static_assert(M3508_WIND_SETTLE == M3508_WIND_HALF, "Coherent settling and acquisition periods");
static const struct {
    uint8_t version;
    float peak_ref, dc_refs[M3508_WIND_DC];
    unsigned tone_cycles[M3508_WIND_MAX_TONES];
} profile = {
#ifdef M3508_RESISTANCE
    .version = 5, .peak_ref = 0.90f,
    /* Reverse the plateau order on the second pass to balance linear drift. */
    .dc_refs = {0.45f,-0.45f,-0.90f,0.90f,0.90f,-0.90f,-0.45f,0.45f},
#else
    .dc_refs = {0.16f,-0.16f,-0.32f,0.32f,0.32f,-0.32f,-0.16f,0.16f},
#ifdef M3508_INDUCTANCE
    /* Odd counts spread the samples at each PWM position around the sine wave. */
    .version = 3, .peak_ref = 0.90f, .tone_cycles = {41, 71, 137},
#else
    .version = 2, .peak_ref = 0.30f, .tone_cycles = {21, 41, 71},
#endif
#endif
};
static const float voltage_limit = 1.0f;

typedef struct { float current, voltage; } DcSum;
static Tone tones[M3508_WIND_MAX_TONES];
static DcSum dc[M3508_WIND_DC][2][2];
static AcSum ac[2 * M3508_WIND_MAX_TONES][2][2];
static Foc_t foc;
static uint32_t prior_tick;
static bool have_tick;
static unsigned position;
static volatile unsigned stage; /* Only completely recorded stages are published. */
static DQ_t ramp_start, last_reference;
static float last_calibration_duty;
static Complex oscillator;

bool CurrentSweep_Begin(float dt, uint32_t tick_hz)
{
    const BoardTiming_t *t = Board_Timing();
    FocConfig_t cfg = {.voltage_limit_v=voltage_limit, .modulation_limit=CONTROL_MODULATION_LIMIT};
    if (!t || !tick_hz || t->tick_hz != tick_hz || !isfinite(dt) || dt <= 0.0f ||
        !WindingAdc_GridValid(t) ||
        (uint64_t)CURRENT_SWEEP_DRIVE_SAMPLES*t->control_ticks+tick_hz >= UINT32_MAX ||
        !DQPI_Tune(MOTOR_NOMINAL_PHASE_R_OHM, MOTOR_NOMINAL_LD_H, MOTOR_NOMINAL_LQ_H,
                   CONTROL_CURRENT_BANDWIDTH_HZ, dt, voltage_limit, &cfg.id_pi, &cfg.iq_pi) ||
        !FOC_Init(&foc, &cfg)) return false;
    WindingVoltage_Reset(t, M3508_WIND_HALF);
    for (unsigned k=0; k!=M3508_WIND_TONES; ++k)
        WindingVoltage_PrepareTone(&tones[k], profile.tone_cycles[k], M3508_WIND_HALF, dt);
    memset(dc, 0, sizeof(dc));
    if (M3508_WIND_TONES) memset(ac, 0, sizeof(ac));
    if (!WindingScale_Reset()) return false;
    have_tick = false;
    stage = position = 0;
    oscillator = (Complex){1.0f, 0.0f};
    last_reference = ramp_start = (DQ_t){0.0f, 0.0f};
    last_calibration_duty = 0.5f;
    Adc_SetPhaseVoltageSweep(true);
    return true;
}

bool CurrentSweep_CheckWindingBus(const AdcFrame_t *frame)
{
    return WindingVoltage_CheckBus(frame, stage, position);
}

static DQ_t reference(unsigned step, float slew)
{
    DQ_t target = {0.0f, 0.0f};
    if (step < FIRST_AC) target.d = profile.dc_refs[step-M3508_WIND_CAL];
    else if (step < FIRST_AC+M3508_WIND_TONES) target.d = profile.peak_ref*oscillator.re;
    else target.q = profile.peak_ref*oscillator.re;
    return (DQ_t){ramp_start.d+(target.d-ramp_start.d)*slew,
                  ramp_start.q+(target.q-ramp_start.q)*slew};
}

SweepStep_t CurrentSweep_Step(PhaseCurrent_t current, const AdcFrame_t *frame, PwmCommand_t *out)
{
    const BoardTiming_t *t = Board_Timing();
    unsigned step = stage;
    if (!frame || !out || step >= STAGES ||
        !(frame->bus_voltage_v >= SYSTEM_BUS_MIN_V && frame->bus_voltage_v <= SYSTEM_BUS_MAX_V))
        return SWEEP_INVALID;
    /* Includes settling and the very first commanded PWM frame. */
    if (!WindingVoltage_FrameReady(frame, step, position)) return SWEEP_VOLTAGE_INVALID;
    uint32_t elapsed = frame->reference_tick-prior_tick;
    if ((have_tick && (elapsed < t->control_ticks-t->control_ticks/10u ||
                       elapsed > t->control_ticks+t->control_ticks/10u)) ||
        frame->next_latch_tick-frame->reference_tick > 2u*t->control_ticks) return SWEEP_INVALID;
    prior_tick = frame->reference_tick;
    have_tick = true;

    DQ_t measured = {0.0f, 0.0f};
    if (step < M3508_WIND_CAL) {
        last_calibration_duty = WindingScale_Duty(step, position, STAGE_LENGTH);
        *out = (PwmCommand_t){last_calibration_duty, last_calibration_duty, last_calibration_duty};
    } else {
        float slew = position < SLEW_FRAMES ? (float)position/SLEW_FRAMES : 1.0f;
        last_reference = reference(step, slew);
        FocInput_t input = {.current_a=current, .bus_voltage_v=frame->bus_voltage_v,
                            .id_reference_a=last_reference.d, .iq_reference_a=last_reference.q};
        FocOutput_t result;
        if (!FOC_Step(&foc, &input, &result) || result.voltage_limited) return SWEEP_INVALID;
#if defined(M3508_INDUCTANCE) || defined(M3508_RESISTANCE)
        /* No voltage feedforward at standstill. The axis PIs clamp before the
         * vector limiter, so a single clipped axis can evade voltage_limited. */
        if (fabsf(result.requested_voltage_v.d)>=voltage_limit ||
            fabsf(result.requested_voltage_v.q)>=voltage_limit) return SWEEP_INVALID;
#endif
        measured = result.current_dq_a;
        float common = step == M3508_WIND_CAL ? (last_calibration_duty-0.5f)*(1.0f-slew) : 0.0f;
        *out = (PwmCommand_t){result.duty.a+common, result.duty.b+common, result.duty.c+common};
    }

    unsigned ac_index = step >= FIRST_AC ? step-FIRST_AC : 0u;
    const Tone *tone = &tones[ac_index%M3508_WIND_MAX_TONES];
    if (position >= M3508_WIND_SETTLE) {
        VoltageSample sample;
        if (!WindingVoltage_Read(frame, &sample)) return SWEEP_VOLTAGE_INVALID;
        unsigned half = (position-M3508_WIND_SETTLE)/M3508_WIND_HALF;
        unsigned grid = sample.slot%2u;
        if (step < M3508_WIND_CAL) {
            if (!WindingScale_Accumulate(step, half, grid, last_calibration_duty, sample.bus, sample.phase))
                return SWEEP_VOLTAGE_INVALID;
        } else if (step < FIRST_AC) {
            DcSum *sum = &dc[step-M3508_WIND_CAL][half][grid];
            sum->current += measured.d;
            sum->voltage += alpha(sample.phase[0], sample.phase[1], sample.phase[2]);
        } else accumulate_ac(&ac[ac_index][half][grid], tone, measured, &sample, oscillator);
    }
    if (step >= FIRST_AC) oscillator = multiply(oscillator, tone->step);
    ++position;
    if (position == M3508_WIND_SETTLE || position == M3508_WIND_SETTLE+M3508_WIND_HALF ||
        position == STAGE_LENGTH) {
        if (!WindingVoltage_NextWindow(position != M3508_WIND_SETTLE, position == STAGE_LENGTH))
            return SWEEP_VOLTAGE_INVALID;
        oscillator = (Complex){1.0f,0.0f};
        if (position == STAGE_LENGTH) {
            position = 0;
            ramp_start = last_reference;
            stage = step+1u;
            if (stage == STAGES) {
                Adc_SetPhaseVoltageSweep(false);
                return SWEEP_COMPLETE;
            }
        }
    }
    return SWEEP_DRIVE;
}

void CurrentSweep_Abort(void)
{
    Adc_SetPhaseVoltageSweep(false);
    have_tick = false;
}

float CurrentSweep_Progress(void) { return (float)stage/STAGES; }

size_t CurrentSweep_Capabilities(uint8_t *dst, size_t capacity)
{
    if (!dst || capacity < 32u) return 0;
    const BoardTiming_t *t = Board_Timing();
    const uint8_t tag[8] = {'M','W','C','1',profile.version,M3508_WIND_DC,M3508_WIND_TONES,2};
    const float current_lsb = SAMPLING_ADC_REFERENCE_V/(4095.0f*SAMPLING_SHUNT_OHM*SAMPLING_EFFECTIVE_GAIN);
#ifdef M3508_RESISTANCE
    const float trip = MOTOR_PHASE_CURRENT_TRIP_A;
#else
    const float trip = 1.5f;
#endif
    const float data[6] = {t->terminal_filter_tau_s, t->terminal_volts_per_count, current_lsb,
                           profile.peak_ref, trip, voltage_limit};
    memcpy(dst, tag, sizeof(tag));
    memcpy(dst+8, data, sizeof(data));
    return 32u;
}

static size_t dc_result(unsigned index, uint8_t *dst, size_t capacity)
{
    unsigned plateau = index/4u, half = index/2u%2u, grid = index%2u;
    if (capacity < 22u || plateau >= M3508_WIND_DC || stage <= M3508_WIND_CAL+plateau) return 0;
    const uint8_t tag[8] = {'M','W','D','1',(uint8_t)plateau,(uint8_t)half,(uint8_t)grid,0};
    const uint16_t count = GRID_SAMPLES;
    const DcSum *sum = &dc[plateau][half][grid];
    const float data[3] = {profile.dc_refs[plateau], sum->current/GRID_SAMPLES, sum->voltage/GRID_SAMPLES};
    memcpy(dst, tag, sizeof(tag));
    memcpy(dst+8, &count, sizeof(count));
    memcpy(dst+10, data, sizeof(data));
    return 22u;
}

size_t CurrentSweep_BenchResult(char kind, unsigned index, uint8_t *dst, size_t capacity)
{
    if (!dst) return 0;
    if (kind=='E') return WindingVoltage_FaultRecord(index, dst, capacity);
    if (kind == 'C') return WindingScale_Result(index, index/4u < stage, dst, capacity);
    if (kind == 'R') return dc_result(index, dst, capacity);
    unsigned bin = index/4u, half = index/2u%2u, grid = index%2u;
    if (kind != 'M' || capacity < 50u || FIRST_AC+bin >= STAGES || stage <= FIRST_AC+bin) return 0;
    unsigned axis = bin/M3508_WIND_MAX_TONES, tone = bin%M3508_WIND_MAX_TONES;
    const AcSum *sum = &ac[bin][half][grid];
    const Complex *p = sum->terminal;
    Complex v[2] = {{alpha(p[0].re,p[1].re,p[2].re),alpha(p[0].im,p[1].im,p[2].im)},
                    {beta(p[1].re,p[2].re),beta(p[1].im,p[2].im)}};
    const Complex *i = sum->current;
    const float scale = 2.0f/GRID_SAMPLES;
    const uint8_t tag[8] = {'M','W','A','1',(uint8_t)axis,(uint8_t)tone,(uint8_t)half,(uint8_t)grid};
    const uint16_t count = GRID_SAMPLES;
    const float data[10] = {tones[tone].hz,profile.peak_ref,i[axis].re*scale,i[axis].im*scale,
                            i[1u-axis].re*scale,i[1u-axis].im*scale,v[axis].re*scale,v[axis].im*scale,
                            v[1u-axis].re*scale,v[1u-axis].im*scale};
    memcpy(dst, tag, sizeof(tag));
    memcpy(dst+8, &count, sizeof(count));
    memcpy(dst+10, data, sizeof(data));
    return 50u;
}
#endif
