#if defined(M3508_BENCH) && !defined(M3508_WINDING)
#include "current_sweep.h"
#include "control_config.h"
#include "dq_pi_tuner.h"
#include "foc.h"
#include "motor_config.h"
#include "system_config.h"
#ifdef M3508_ADC_AUDIT
#include "adc_audit.h"
#endif
#include <math.h>
#include <string.h>

enum { AC_BINS=2*M3508_TONES, STAGES=M3508_DC_POINTS+AC_BINS };
static const unsigned target_hz[M3508_TONES]={
#ifdef M3508_BANDWIDTH_300
    15,60,95,150,225,265,285,300,325,355,450,700,
#elif defined(M3508_BANDWIDTH_FINE)
    15,59,66,73,81,88,95,103,110,125,147,300,
#else
    15,30,45,60,75,150,225,300,450,700,1100,1800,
#endif
    300,450,700
};
#ifdef M3508_LOW_SIGNAL
#define BENCH_CURRENT_SCALE 0.5f
#else
#define BENCH_CURRENT_SCALE 1.0f
#endif
static const float dc_reference[M3508_DC_POINTS]={
    0.12f*BENCH_CURRENT_SCALE, 0.23f*BENCH_CURRENT_SCALE, 0.34f*BENCH_CURRENT_SCALE
};
static const float tau=6.28318530718f, voltage_limit_v=1.0f;
static const float sweep_bias_a=0.20f*BENCH_CURRENT_SCALE;

typedef struct {float real,imag;} Phasor;
typedef struct {float amps,pi_v,terminal_v;} DcHalf;
typedef struct {Phasor amps,cross,pi_v,terminal[3];} AcHalf;
typedef struct {float hz,cosine,sine;} Tone;

static Foc_t foc;
static Tone tones[M3508_TONES];
static DcHalf dc_data[M3508_DC_POINTS][2];
static AcHalf ac_data[AC_BINS][2];
static uint32_t period_ticks,last_tick;
static bool have_tick;
static unsigned position;
static volatile unsigned stage;
static float sine,cosine;

static bool make_config(float dt,FocConfig_t *config)
{
    *config=(FocConfig_t){.voltage_limit_v=voltage_limit_v,.modulation_limit=CONTROL_MODULATION_LIMIT};
#ifdef M3508_PI_TUNED
    /* Fixed stator axes. Kp = 2*pi*300 Hz*L from the locked-rotor test.
     * Ki uses the measured small-signal current response to PI voltage commands. */
    config->id_pi=(PIConfig_t){tau*300.0f*27.8e-6f,1600.0f,dt,-voltage_limit_v,voltage_limit_v};
    config->iq_pi=(PIConfig_t){tau*300.0f*35.6e-6f,1150.0f,dt,-voltage_limit_v,voltage_limit_v};
    return PI_ConfigValid(&config->id_pi) && PI_ConfigValid(&config->iq_pi);
#else
    return DQPI_Tune(MOTOR_NOMINAL_PHASE_R_OHM,MOTOR_NOMINAL_LD_H,MOTOR_NOMINAL_LQ_H,
                     CONTROL_CURRENT_BANDWIDTH_HZ,dt,voltage_limit_v,&config->id_pi,&config->iq_pi);
#endif
}

bool CurrentSweep_Begin(float dt,uint32_t tick_hz)
{
    const BoardTiming_t *t=Board_Timing();
    FocConfig_t config;
    if (!tick_hz || tick_hz!=t->tick_hz || !isfinite(dt) || dt<=0.0f || 1800.0f*dt>=0.45f ||
        t->terminal_phase_count<4u || !t->terminal_scans_per_control ||
        (uint64_t)CURRENT_SWEEP_DRIVE_SAMPLES*t->control_ticks+tick_hz>=UINT32_MAX ||
        !make_config(dt,&config) || !FOC_Init(&foc,&config)) return false;
    for (unsigned k=0;k<M3508_TONES;++k) {
        unsigned cycles=(unsigned)lroundf(target_hz[k]*M3508_AC_HALF*dt);
        if (!cycles) return false;
        float angle=tau*cycles/M3508_AC_HALF;
        tones[k]=(Tone){cycles/(M3508_AC_HALF*dt),cosf(angle),sinf(angle)};
    }
    memset(dc_data,0,sizeof(dc_data));
    memset(ac_data,0,sizeof(ac_data));
    period_ticks=t->control_ticks;
    have_tick=false;
    position=0;
    stage=0;
    cosine=1.0f;
    sine=0.0f;
#ifdef M3508_ADC_AUDIT
    AdcAudit_Begin();
#endif
    return true;
}

static float amplitude(unsigned tone)
{
    return (tone<M3508_LOOP_TONES?0.10f:0.15f)*BENCH_CURRENT_SCALE;
}

static float voltage_axis(const float v[3],bool q)
{
    return q?(v[1]-v[2])*0.57735026919f:(2.0f*v[0]-v[1]-v[2])/3.0f;
}

static bool terminal_sample(const AdcFrame_t *frame,float v[3])
{
    const BoardTiming_t *t=Board_Timing();
    AdcPhaseInterval interval;
    if (Adc_ReadPhaseInterval(frame->control_epoch-1u,&interval)!=PLATFORM_OK ||
        interval.scans!=t->terminal_scans_per_control) return false;
    const int32_t error=(int32_t)(interval.tick-frame->reference_tick+t->paired_voltage_age_ticks);
    const int32_t tolerance=(int32_t)(t->tick_hz/500000u);
    if (error < -tolerance || error > tolerance) return false;
    const float scale=t->terminal_volts_per_count/interval.scans;
    for (unsigned i=0;i<3;++i) v[i]=interval.phase_sum[i]*scale;
    return true;
}

static void accumulate(Phasor *sum,float value)
{
    sum->real+=value*cosine;
    sum->imag-=value*sine;
}

SweepStep_t CurrentSweep_Step(PhaseCurrent_t current,const AdcFrame_t *frame,PwmCommand_t *out)
{
    const unsigned step=stage;
    if (step>=STAGES || !frame || !out ||
        !(frame->bus_voltage_v>=SYSTEM_BUS_MIN_V && frame->bus_voltage_v<=SYSTEM_BUS_MAX_V)) return SWEEP_INVALID;
    uint32_t elapsed=frame->reference_tick-last_tick;
    if ((have_tick && (elapsed<period_ticks-period_ticks/10u || elapsed>period_ticks+period_ticks/10u)) ||
        frame->next_latch_tick-frame->reference_tick>2u*period_ticks) return SWEEP_INVALID;
    last_tick=frame->reference_tick;
    have_tick=true;

    const bool dc=step<M3508_DC_POINTS;
    const unsigned slot=dc?0u:step-M3508_DC_POINTS;
    const unsigned tone=slot%M3508_TONES;
    const bool q=slot>=M3508_TONES;
    const unsigned half_length=dc?M3508_DC_HALF:M3508_AC_HALF;
    const float slew=position<512u?position/512.0f:1.0f;
    const float bias_before=step==0u?0.0f:step<=M3508_DC_POINTS?dc_reference[step-1u]:sweep_bias_a;
    const float bias_target=dc?dc_reference[step]:sweep_bias_a;
    const float excitation=dc?0.0f:amplitude(tone)*cosine*slew;
    FocInput_t input={.current_a=current,.bus_voltage_v=frame->bus_voltage_v,
                      .id_reference_a=bias_before+(bias_target-bias_before)*slew+(q?0.0f:excitation),
                      .iq_reference_a=q?excitation:0.0f};
    FocOutput_t response;
    if (!FOC_Step(&foc,&input,&response) || response.voltage_limited) return SWEEP_INVALID;
    *out=(PwmCommand_t){response.duty.a,response.duty.b,response.duty.c};

    if (position>=M3508_SETTLE) {
        float v[3];
        if (!terminal_sample(frame,v)) return SWEEP_VOLTAGE_INVALID;
        const unsigned half=(position-M3508_SETTLE)/half_length;
        if (dc) {
            DcHalf *sum=&dc_data[step][half];
            sum->amps+=response.current_dq_a.d;
            sum->pi_v+=response.requested_voltage_v.d;
            sum->terminal_v+=voltage_axis(v,false);
        } else {
            AcHalf *sum=&ac_data[slot][half];
            accumulate(&sum->amps,q?response.current_dq_a.q:response.current_dq_a.d);
            accumulate(&sum->cross,q?response.current_dq_a.d:response.current_dq_a.q);
            accumulate(&sum->pi_v,q?response.requested_voltage_v.q:response.requested_voltage_v.d);
            /* Subtract a fixed mid-bus baseline to keep the AC sums well scaled. */
            for (unsigned i=0;i<3u;++i) accumulate(&sum->terminal[i],v[i]-12.0f);
        }
    }
    const Tone *osc=&tones[tone];
#ifdef M3508_ADC_AUDIT
    AdcAudit_DriveFrame(step,position,frame);
#endif
    const float next=sine*osc->cosine+cosine*osc->sine;
    cosine=cosine*osc->cosine-sine*osc->sine;
    sine=next;
    ++position;
    if (position==M3508_SETTLE || position==M3508_SETTLE+half_length) {
        cosine=1.0f;
        sine=0.0f;
    } else if (position==M3508_SETTLE+2u*half_length) {
        position=0;
        cosine=1.0f;
        sine=0.0f;
        stage=step+1u;
    }
    return stage==STAGES?SWEEP_COMPLETE:SWEEP_DRIVE;
}

void CurrentSweep_Abort(void) { have_tick=false; }
float CurrentSweep_Progress(void) { return (float)stage/STAGES; }

size_t CurrentSweep_Capabilities(uint8_t *dst,size_t capacity)
{
    const BoardTiming_t *t=Board_Timing();
    FocConfig_t config;
    if (!dst || capacity<32u || !make_config(t->sample_period_s,&config)) return 0;
    const uint8_t info[8]={'M','B','H','1',1,M3508_LOOP_TONES,M3508_IMPEDANCE_TONES,M3508_DC_POINTS};
    const float values[]={t->terminal_filter_tau_s,t->terminal_volts_per_count,config.id_pi.kp,
                          config.id_pi.ki_per_s,config.iq_pi.kp,config.iq_pi.ki_per_s};
    memcpy(dst,info,sizeof(info));
    memcpy(dst+8,values,sizeof(values));
    return 32u;
}

/* Align each regular ADC rank to the injected current and undo the group
 * mean's amplitude response. The exported voltage still includes the
 * analog divider RC, corrected on the host with the reported nominal tau. */
static Phasor aligned_terminal(const AcHalf *data,unsigned tone,bool q)
{
    const BoardTiming_t *t=Board_Timing();
    const float omega=tau*tones[tone].hz;
    const float stride=0.5f*omega*t->terminal_stride_ticks*t->seconds_per_tick;
    const float n=t->terminal_scans_per_control;
    const float scale=stride>1e-6f?n*sinf(stride)/sinf(n*stride):1.0f;
    float real[3],imag[3];
    for (unsigned i=0;i<3u;++i) {
        int32_t lag=-(int32_t)t->paired_voltage_age_ticks-(int32_t)(t->terminal_rank_ticks/3u);
        if (i==1u) lag+=(int32_t)t->terminal_rank_ticks;
        float angle=-omega*lag*t->seconds_per_tick;
        float c=cosf(angle)*scale,s=sinf(angle)*scale;
        real[i]=data->terminal[i].real*c-data->terminal[i].imag*s;
        imag[i]=data->terminal[i].imag*c+data->terminal[i].real*s;
    }
    return (Phasor){voltage_axis(real,q),voltage_axis(imag,q)};
}

static size_t dc_result(unsigned index,uint8_t *dst,size_t capacity)
{
    if (index>=M3508_DC_POINTS || index>=stage || capacity<36u) return 0;
    const uint8_t tag[6]={'M','B','D','1',(uint8_t)index,0};
    const uint16_t half=M3508_DC_HALF;
    const DcHalf a=dc_data[index][0],b=dc_data[index][1];
    const float values[]={dc_reference[index],a.amps/half,a.pi_v/half,a.terminal_v/half,
                          b.amps/half,b.pi_v/half,b.terminal_v/half};
    memcpy(dst,tag,sizeof(tag));
    memcpy(dst+6,&half,2);
    memcpy(dst+8,values,sizeof(values));
    return 36u;
}

size_t CurrentSweep_BenchResult(char kind,unsigned index,uint8_t *dst,size_t capacity)
{
    if (!dst) return 0;
    if (kind=='R') return dc_result(index,dst,capacity);
    if (kind!='M' || index>=2u*AC_BINS || capacity<50u) return 0;
    const unsigned slot=index/2u,tone=slot%M3508_TONES,half=index%2u;
    if (M3508_DC_POINTS+slot>=stage) return 0;
    const bool q=slot>=M3508_TONES;
    const AcHalf *data=&ac_data[slot][half];
    const Phasor v=aligned_terminal(data,tone,q);
    const float scale=2.0f/M3508_AC_HALF;
    const uint8_t tag[8]={'M','B','A','1',q,(uint8_t)tone,(uint8_t)half,0};
    const uint16_t count=M3508_AC_HALF;
    const float values[]={tones[tone].hz,amplitude(tone),data->amps.real*scale,data->amps.imag*scale,
                          data->cross.real*scale,data->cross.imag*scale,data->pi_v.real*scale,
                          data->pi_v.imag*scale,v.real*scale,v.imag*scale};
    memcpy(dst,tag,sizeof(tag));
    memcpy(dst+8,&count,2);
    memcpy(dst+10,values,sizeof(values));
    return 50u;
}
#endif
