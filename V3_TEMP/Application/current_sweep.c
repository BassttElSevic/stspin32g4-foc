#if defined(CURRENT_SWEEP) && !defined(M3508_BENCH)
#include "current_sweep.h"
#include "control_config.h"
#include "system_config.h"
#include "motor_config.h"
#include "dq_pi_tuner.h"
#include "foc.h"
#include <math.h>
#include <string.h>

/* Fixed stator angle, mechanically restrained rotor. The frame is rotor d/q
 * only when electrical zero has been aligned with stator alpha. */
enum { TONES=8, BLOCK=1024, BINS=2*TONES };
_Static_assert(CURRENT_SWEEP_DRIVE_SAMPLES==2u*BLOCK*BINS,"sweep watchdog duration");
static const unsigned target_hz[TONES]={75,150,225,300,450,700,1100,1800};
static const float tau=6.28318530718f;
static const float bias_a=0.30f, perturbation_a=0.10f;
static Foc_t foc;
static struct {float hz, cosine, sine;} tones[TONES];
static struct {float same_s,same_c,cross_s,cross_c;} results[BINS];
static uint32_t period_ticks, last_tick;
static bool have_tick;
static unsigned position;
static volatile unsigned bin;
static float sine, cosine, same_s, same_c, cross_s, cross_c;

bool CurrentSweep_Begin(float dt, uint32_t tick_hz)
{
    FocConfig_t config={.voltage_limit_v=1.0f,.modulation_limit=CONTROL_MODULATION_LIMIT};
    if (!tick_hz || !isfinite(dt) || dt<=0 || target_hz[TONES-1]*dt>=0.45f ||
        !DQPI_Tune(MOTOR_NOMINAL_PHASE_R_OHM,MOTOR_NOMINAL_LD_H,MOTOR_NOMINAL_LQ_H,
                   CONTROL_CURRENT_BANDWIDTH_HZ,dt,config.voltage_limit_v,
                   &config.id_pi,&config.iq_pi) || !FOC_Init(&foc,&config)) return false;
    unsigned previous=0;
    for (unsigned k=0;k<TONES;k++) {
        unsigned cycles=(unsigned)lroundf(target_hz[k]*BLOCK*dt);
        if (!cycles || cycles<=previous) return false;
        float step=tau*(float)cycles/BLOCK;
        tones[k].hz=(float)cycles/(BLOCK*dt);
        tones[k].cosine=cosf(step);
        tones[k].sine=sinf(step);
        previous=cycles;
    }
    period_ticks=(uint32_t)lroundf(dt*tick_hz);
    position=0; bin=0; have_tick=false;
    sine=0; cosine=1;
    same_s=same_c=cross_s=cross_c=0;
    return period_ticks>4;
}

SweepStep_t CurrentSweep_Step(PhaseCurrent_t current,float bus_v,uint32_t tick,
                              uint32_t latch_tick,PwmCommand_t *out)
{
    unsigned index=bin;
    if (index>=BINS || !out || !(bus_v>=SYSTEM_BUS_MIN_V && bus_v<=SYSTEM_BUS_MAX_V) ||
        !(fabsf(current.ia)<1.5f && fabsf(current.ib)<1.5f && fabsf(current.ic)<1.5f))
        return SWEEP_INVALID;
    uint32_t elapsed=tick-last_tick;
    if ((have_tick && (elapsed<period_ticks-period_ticks/10 ||
                       elapsed>period_ticks+period_ticks/10)) ||
        latch_tick-tick>2u*period_ticks) return SWEEP_INVALID;
    last_tick=tick; have_tick=true;
    const bool q=index>=TONES;
    unsigned k=index%TONES;
    float ramp=index==0 && position<256u ? (float)position/256.0f : 1.0f;
    FocInput_t input={.current_a=current,.bus_voltage_v=bus_v,
        .id_reference_a=ramp*(bias_a+(q?0.0f:perturbation_a*sine)),
        .iq_reference_a=q?perturbation_a*sine:0.0f};
    FocOutput_t response;
    if (!FOC_Step(&foc,&input,&response) || response.voltage_limited) return SWEEP_INVALID;
    *out=(PwmCommand_t){response.duty.a,response.duty.b,response.duty.c};
    if (position>=BLOCK) {
        float direct=q?response.current_dq_a.q:response.current_dq_a.d;
        float cross=q?response.current_dq_a.d:response.current_dq_a.q;
        same_s+=direct*sine; same_c+=direct*cosine;
        cross_s+=cross*sine; cross_c+=cross*cosine;
    }
    float next=sine*tones[k].cosine+cosine*tones[k].sine;
    cosine=cosine*tones[k].cosine-sine*tones[k].sine;
    sine=next;
    position++;
    if (position==BLOCK) {sine=0; cosine=1;}
    if (position==2u*BLOCK) {
        results[index].same_s=same_s; results[index].same_c=same_c;
        results[index].cross_s=cross_s; results[index].cross_c=cross_c;
        same_s=same_c=cross_s=cross_c=0;
        sine=0; cosine=1; position=0;
        bin=index+1;
    }
    return bin==BINS?SWEEP_COMPLETE:SWEEP_DRIVE;
}

void CurrentSweep_Abort(void)
{
    have_tick=false;
}

float CurrentSweep_Progress(void)
{
    return (float)bin/BINS;
}

size_t CurrentSweep_Bin(unsigned index,uint8_t *dst,size_t capacity)
{
    if (!dst || capacity<24 || index>=BINS || bin!=BINS) return 0;
    memcpy(dst,"BIN1",4);
    dst[4]=(uint8_t)(index/TONES);
    dst[5]=(uint8_t)(index%TONES);
    const uint16_t count=BLOCK;
    memcpy(dst+6,&count,2);
    memcpy(dst+8,&tones[index%TONES].hz,4);
    const float scale=2.0f/(BLOCK*perturbation_a);
    float gain=scale*hypotf(results[index].same_s,results[index].same_c);
    float phase=atan2f(results[index].same_c,results[index].same_s)*360.0f/tau;
    float cross=scale*hypotf(results[index].cross_s,results[index].cross_c);
    memcpy(dst+12,&gain,4); memcpy(dst+16,&phase,4); memcpy(dst+20,&cross,4);
    return 24;
}
#endif
