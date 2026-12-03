#ifdef M3508_AXIS_PROBE
#include "axis_placement.h"
#include "control_config.h"
#include "dq_pi_tuner.h"
#include "foc.h"
#include "motor_config.h"
#include "system_config.h"
#include <math.h>
#include <string.h>

enum { COMMON_FRAMES = 128 };
static const float voltage_limit_v = 1.0f, approach_s = 0.25f, travel_s = 1.20f;
static Foc_t regulator;
static unsigned index_used, frame_number, ramp, approach, travel, hold, fall, hold_count;
static uint8_t status;
static bool swept_placement;
static AlphaBeta_t direction, sum_i, sum_v;
static float peak_phase_a, target_a, target_angle;
static uint32_t previous_tick;
static PwmCommand_t last_duty;

int AxisPlacement_CommandIndex(const char *command)
{
    if ((command[0]!='P' && command[0]!='T') || strlen(command)!=3u || command[1]<'0' || command[1]>'1' ||
        command[2]<'0' || command[2]>'9') return -1;
    int index=10*(command[1]-'0')+command[2]-'0';
    return index<12 ? index : -1;
}

bool AxisPlacement_Begin(unsigned index, bool swept, float dt)
{
    FocConfig_t cfg={.voltage_limit_v=voltage_limit_v,.modulation_limit=CONTROL_MODULATION_LIMIT};
    if (index>=12u || !(dt>=1.0f/16500.0f && dt<=1.0f/12800.0f) ||
        !DQPI_Tune(MOTOR_NOMINAL_PHASE_R_OHM,MOTOR_NOMINAL_LD_H,MOTOR_NOMINAL_LQ_H,
                   300.0f,dt,voltage_limit_v,&cfg.id_pi,&cfg.iq_pi) ||
        !FOC_Init(&regulator,&cfg)) return false;
    target_angle=(float)index*(3.14159265359f/6.0f);
    direction=(AlphaBeta_t){cosf(target_angle),sinf(target_angle)};
    index_used=index;
    swept_placement=swept;
    target_a=swept ? 0.45f : 0.60f;
    ramp=(unsigned)(0.20f/dt+0.5f);
    approach=swept ? (unsigned)(approach_s/dt+0.5f) : 0u;
    travel=swept ? (unsigned)(travel_s/dt+0.5f) : 0u;
    hold=(unsigned)(0.40f/dt+0.5f);
    fall=(unsigned)(0.15f/dt+0.5f);
    frame_number=hold_count=0;
    sum_i=sum_v=(AlphaBeta_t){0,0};
    last_duty=(PwmCommand_t){0,0,0};
    peak_phase_a=0;
    status=1;
    return true;
}

float AxisPlacement_Allowance(void)
{
    return 1.20f+(swept_placement ? approach_s+travel_s : 0.0f);
}

SweepStep_t AxisPlacement_Step(PhaseCurrent_t current, const AdcFrame_t *frame, PwmCommand_t *out)
{
    const BoardTiming_t *timing=Board_Timing();
    if (!frame || !out || status!=1u ||
        !(frame->bus_voltage_v>=SYSTEM_BUS_MIN_V && frame->bus_voltage_v<=SYSTEM_BUS_MAX_V))
        return SWEEP_INVALID;
    uint32_t elapsed=frame->reference_tick-previous_tick;
    if ((frame_number && (elapsed<timing->control_ticks-timing->control_ticks/10u ||
                          elapsed>timing->control_ticks+timing->control_ticks/10u)) ||
        frame->next_latch_tick-frame->reference_tick>2u*timing->control_ticks) return SWEEP_INVALID;
    previous_tick=frame->reference_tick;
    peak_phase_a=fmaxf(peak_phase_a,fmaxf(fabsf(current.ia),fmaxf(fabsf(current.ib),fabsf(current.ic))));
    unsigned n=frame_number++;
    if (n<COMMON_FRAMES) {
        float common=0.5f*(float)n/COMMON_FRAMES;
        *out=(PwmCommand_t){common,common,common};
        return SWEEP_DRIVE;
    }
    n-=COMMON_FRAMES;
    const unsigned travel_start=ramp+approach;
    const unsigned hold_start=travel_start+travel;
    const unsigned fall_start=hold_start+hold;
    if (n>=fall_start+fall) {
        unsigned tail=n-(fall_start+fall);
        if (tail>=COMMON_FRAMES) {
            status=2;
            return SWEEP_COMPLETE;
        }
        /* Scale the final duty continuously down to the precharge zero vector. */
        float k=(float)(COMMON_FRAMES-1u-tail)/COMMON_FRAMES;
        *out=(PwmCommand_t){k*last_duty.a,k*last_duty.b,k*last_duty.c};
        return SWEEP_DRIVE;
    }
    float fraction=1.0f;
    if (n<ramp) fraction=(float)n/ramp;
    else if (n>=fall_start) fraction=(float)(fall_start+fall-1u-n)/fall;
    AlphaBeta_t unit=direction;
    if (swept_placement && n<hold_start) {
        if (n<travel_start) {
            unit=(AlphaBeta_t){direction.beta,-direction.alpha};
        } else {
            float t=(float)(n-travel_start)/(float)(travel-1u);
            /* Both angular velocity endpoints are zero. Angles are electrical. */
            float phase=t*t*(3.0f-2.0f*t);
            float angle=target_angle-1.57079632679f*(1.0f-phase);
            if (!Math_FastSinCos(angle,&unit.beta,&unit.alpha)) return SWEEP_INVALID;
        }
    }
    float reference=target_a*fraction;
    FocInput_t input={.current_a=current,.bus_voltage_v=frame->bus_voltage_v,
                      .id_reference_a=unit.alpha*reference,.iq_reference_a=unit.beta*reference};
    FocOutput_t result;
    if (!FOC_Step(&regulator,&input,&result) || result.voltage_limited ||
        fabsf(result.requested_voltage_v.d)>=voltage_limit_v ||
        fabsf(result.requested_voltage_v.q)>=voltage_limit_v) return SWEEP_INVALID;
    /* Park angles stay zero: D/Q fields here are stationary alpha/beta. */
    last_duty=*out=(PwmCommand_t){result.duty.a,result.duty.b,result.duty.c};
    if (n>=hold_start && n<fall_start) {
        sum_i.alpha+=result.current_dq_a.d;
        sum_i.beta+=result.current_dq_a.q;
        sum_v.alpha+=result.applied_stationary_v.alpha;
        sum_v.beta+=result.applied_stationary_v.beta;
        ++hold_count;
    }
    return SWEEP_DRIVE;
}

size_t AxisPlacement_Record(uint8_t *out, size_t capacity)
{
    if (!out || !status || capacity<44u) return 0;
    uint8_t head[8]={'A','P','L','1',1,(uint8_t)index_used,status,(uint8_t)swept_placement};
    uint32_t count=hold_count;
    float inv=count ? 1.0f/count : 0;
    float values[8]={30.0f*index_used,target_a,voltage_limit_v,sum_i.alpha*inv,sum_i.beta*inv,
                     sum_v.alpha*inv,sum_v.beta*inv,peak_phase_a};
    memcpy(out,head,8);
    memcpy(out+8,&count,4);
    memcpy(out+12,values,sizeof(values));
    return 44u;
}
#endif
