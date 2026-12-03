#ifdef M3508_WINDING
#include "current_sweep.h"
#include "control_config.h"
#include "dq_pi_tuner.h"
#include "foc.h"
#include "motor_config.h"
#include "sampling_config.h"
#include "system_config.h"
#include "winding_adc_timing.h"
#include "winding_scale.h"
#include <math.h>
#include <string.h>

enum {
    FIRST_AC = M3508_WIND_CAL + M3508_WIND_DC,
    STAGES = FIRST_AC + 2 * M3508_WIND_TONES,
    SLOTS = ADC_VOLTAGE_SWEEP_SLOTS,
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
static const float two_pi = 6.28318530718f;

typedef struct { float re, im; } Complex;
typedef struct {
    float hz;
    Complex step, rank_rotation[SLOTS][2];
} Tone;
typedef struct { float current, voltage; } DcSum;
typedef struct { Complex current[2], terminal[3]; } AcSum;
typedef struct { float phase[3], bus; unsigned slot; } VoltageSample;
static Tone tones[M3508_WIND_MAX_TONES];
static int32_t centroid_delay[SLOTS]; /* Previous voltage bank relative to this current sample. */
static DcSum dc[M3508_WIND_DC][2][2];
static AcSum ac[2 * M3508_WIND_MAX_TONES][2][2];
static Foc_t foc;
static uint32_t prior_tick;
static bool have_tick, have_slot;
static unsigned prior_slot, position;
static uint8_t slot_counts[SLOTS];
static volatile unsigned stage; /* Only completely recorded stages are published. */
static DQ_t ramp_start, last_reference;
static float last_calibration_duty;
static Complex oscillator;
/* Written and read by the same ADC IRQ. Never re-read a live DMA bank for
   the same frame after accepting its fixed and moving VM samples. */
static AdcVoltageBank_t verified_bank;
static uint32_t verified_epoch;
static bool bank_ready, entered_rotating;
static unsigned initial_fixed_frames;
typedef enum { VM_OK, VM_BANK_ERROR, VM_MODE_ERROR, VM_ANCHOR_MISMATCH,
               VM_MOVING_RANGE, VM_ANCHOR_RANGE } VmIssue;
static struct {
    uint8_t reason, stage, slot;
    uint16_t position, protection, anchor, moving, u, v, w;
    uint32_t epoch, tick;
} vm_witness;

static Complex rotation(float angle)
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

static void reset_coverage(void)
{
    memset(slot_counts, 0, sizeof(slot_counts));
    have_slot = false;
}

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
    for (unsigned slot=0; slot<SLOTS; ++slot) {
        unsigned trigger = WindingAdc_MovingTrigger(t, slot);
        uint32_t center = Timing_VoltageCenterTicks(t, trigger, 1u);
        centroid_delay[slot] = (int32_t)center-(int32_t)t->control_ticks-(int32_t)t->current_reference_ticks;
    }
    for (unsigned k=0; k!=M3508_WIND_TONES; ++k) {
        Tone *tone = &tones[k];
        float angle = two_pi*profile.tone_cycles[k]/M3508_WIND_HALF;
        tone->hz = profile.tone_cycles[k]/(dt*M3508_WIND_HALF);
        tone->step = rotation(angle);
        for (unsigned slot=0; slot<SLOTS; ++slot) {
            int32_t first = centroid_delay[slot]-(int32_t)(t->terminal_rank_ticks/3u);
            /* U, W sample on regular rank 1; V is one rank later. */
            float rad_per_tick = two_pi*tone->hz*t->seconds_per_tick;
            tone->rank_rotation[slot][0] = rotation(rad_per_tick*first);
            tone->rank_rotation[slot][1] = rotation(rad_per_tick*(first+(int32_t)t->terminal_rank_ticks));
        }
    }
    memset(dc, 0, sizeof(dc));
    if (M3508_WIND_TONES) memset(ac, 0, sizeof(ac));
    if (!WindingScale_Reset()) return false;
    reset_coverage();
    memset(&vm_witness, 0, sizeof(vm_witness));
    bank_ready = entered_rotating = false;
    initial_fixed_frames = 0;
    have_tick = false;
    stage = position = 0;
    oscillator = (Complex){1.0f, 0.0f};
    last_reference = ramp_start = (DQ_t){0.0f, 0.0f};
    last_calibration_duty = 0.5f;
    Adc_SetPhaseVoltageSweep(true);
    return true;
}

static bool record_issue(VmIssue why, const AdcFrame_t *frame, bool rotating)
{
    if (!vm_witness.reason) {
        vm_witness.reason=(uint8_t)why;
        vm_witness.stage=(uint8_t)stage;
        vm_witness.position=(uint16_t)position;
        vm_witness.slot=rotating?verified_bank.group.slot:UINT8_MAX;
        vm_witness.protection=frame->raw[0];
        vm_witness.epoch=frame->control_epoch;
        vm_witness.tick=frame->reference_tick;
        if (rotating) {
            vm_witness.anchor=verified_bank.wb[WINDING_ADC_ANCHOR_OFFSET+1u];
            vm_witness.moving=verified_bank.wb[WINDING_ADC_MOVING_OFFSET+1u];
            vm_witness.u=verified_bank.uv[WINDING_ADC_MOVING_OFFSET];
            vm_witness.v=verified_bank.uv[WINDING_ADC_MOVING_OFFSET+1u];
            vm_witness.w=verified_bank.wb[WINDING_ADC_MOVING_OFFSET];
        }
    }
    return false;
}

static bool bus_in_range(uint16_t raw)
{
    float voltage=raw*Board_Timing()->vbus_volts_per_count;
    return raw>8u && raw<4087u && voltage>=SYSTEM_BUS_MIN_V && voltage<=SYSTEM_BUS_MAX_V;
}

bool CurrentSweep_CheckWindingBus(const AdcFrame_t *frame)
{
    bank_ready=false;
    if (!frame) return false;
    if (Adc_CapturePhaseBank(frame->control_epoch-1u,&verified_bank)!=PLATFORM_OK)
        return record_issue(VM_BANK_ERROR,frame,false);
    if (verified_bank.group.scans==5u && verified_bank.group.slot==ADC_VOLTAGE_FIXED_SLOT) {
        if (entered_rotating || ++initial_fixed_frames>16u)
            return record_issue(VM_MODE_ERROR,frame,false);
        return true;
    }
    if (verified_bank.group.scans!=WINDING_ADC_SCANS || verified_bank.group.slot>=SLOTS)
        return record_issue(VM_BANK_ERROR,frame,false);
    entered_rotating=true;
    uint16_t anchor=verified_bank.wb[WINDING_ADC_ANCHOR_OFFSET+1u];
    if (!(frame->valid_rank_mask&ADC_VBUS_RANK_MASK) || anchor!=frame->raw[0])
        return record_issue(VM_ANCHOR_MISMATCH,frame,true);
    if (!frame->bus_valid || !bus_in_range(anchor))
        return record_issue(VM_ANCHOR_RANGE,frame,true);
    if (!bus_in_range(verified_bank.wb[WINDING_ADC_MOVING_OFFSET+1u]))
        return record_issue(VM_MOVING_RANGE,frame,true);
    verified_epoch=frame->control_epoch;
    bank_ready=true;
    return true;
}

static bool read_voltage(const AdcFrame_t *frame, VoltageSample *sample)
{
    const BoardTiming_t *t = Board_Timing();
    if (!bank_ready || verified_epoch!=frame->control_epoch) return false;
    const AdcVoltageBank_t *bank=&verified_bank;
    unsigned slot = bank->group.slot;
    int32_t delay = (int32_t)(bank->group.tick-frame->reference_tick);
    int32_t tolerance = (int32_t)(t->tick_hz/500000u); /* 2 us */
    int32_t residual = delay-centroid_delay[slot];
    if (residual < -tolerance || residual > tolerance ||
        (have_slot && slot != (prior_slot+1u)%SLOTS) ||
        slot_counts[slot] >= M3508_WIND_HALF/SLOTS) return false;
    const unsigned m=WINDING_ADC_MOVING_OFFSET;
    uint16_t codes[3] = {bank->uv[m], bank->uv[m+1u], bank->wb[m]};
    for (unsigned i=0; i<3; ++i) {
        if (codes[i] <= 5u || codes[i] >= 4091u) return false;
        sample->phase[i] = codes[i]*t->terminal_volts_per_count;
    }
    sample->bus = frame->bus_voltage_v;
    sample->slot = slot;
    ++slot_counts[slot];
    have_slot = true;
    prior_slot = slot;
    return true;
}

static inline float alpha(float u, float v, float w)
{
    return ((u-w)+(u-v))/3.0f;
}

static inline float beta(float v, float w) { return (v-w)*0.57735026919f; }

static void accumulate_ac(AcSum *sum, const Tone *tone, DQ_t current, const VoltageSample *sample)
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
    if (!bank_ready || verified_epoch!=frame->control_epoch) {
        (void)record_issue(VM_MODE_ERROR,frame,false);
        return SWEEP_VOLTAGE_INVALID;
    }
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
        if (!read_voltage(frame, &sample)) return SWEEP_VOLTAGE_INVALID;
        unsigned half = (position-M3508_WIND_SETTLE)/M3508_WIND_HALF;
        unsigned grid = sample.slot%2u;
        if (step < M3508_WIND_CAL) {
            if (!WindingScale_Accumulate(step, half, grid, last_calibration_duty, sample.bus, sample.phase))
                return SWEEP_VOLTAGE_INVALID;
        } else if (step < FIRST_AC) {
            DcSum *sum = &dc[step-M3508_WIND_CAL][half][grid];
            sum->current += measured.d;
            sum->voltage += alpha(sample.phase[0], sample.phase[1], sample.phase[2]);
        } else accumulate_ac(&ac[ac_index][half][grid], tone, measured, &sample);
    }
    if (step >= FIRST_AC) oscillator = multiply(oscillator, tone->step);
    ++position;
    if (position == M3508_WIND_SETTLE || position == M3508_WIND_SETTLE+M3508_WIND_HALF ||
        position == STAGE_LENGTH) {
        if (position != M3508_WIND_SETTLE) {
            for (unsigned slot=0; slot<SLOTS; ++slot)
                if (slot_counts[slot] != M3508_WIND_HALF/SLOTS) return SWEEP_VOLTAGE_INVALID;
        }
        oscillator = (Complex){1.0f,0.0f};
        memset(slot_counts, 0, sizeof(slot_counts));
        if (position == STAGE_LENGTH) {
            have_slot = false; /* Gap while the next setpoint settles. */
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
    if (kind=='E') {
        if (index!=0u || capacity<30u) return 0;
        const uint8_t tag[8]={'M','W','E','1',vm_witness.reason,vm_witness.stage,vm_witness.slot,0};
        const uint16_t raw[7]={vm_witness.position,vm_witness.protection,vm_witness.anchor,
                               vm_witness.moving,vm_witness.u,vm_witness.v,vm_witness.w};
        const uint32_t time[2]={vm_witness.epoch,vm_witness.tick};
        memcpy(dst,tag,8u); memcpy(dst+8,raw,14u); memcpy(dst+22,time,8u);
        return 30u;
    }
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
