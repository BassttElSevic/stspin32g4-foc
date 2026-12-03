#ifdef M3508_ADC_AUDIT
#include "adc_audit.h"
#include "bench_packet.h"
#include "current_sweep.h"
#include <string.h>

#if !defined(M3508_PI_TUNED) || !defined(M3508_BANDWIDTH_300) || !defined(SWEEP_CENTERED_CURRENT) || !defined(SWEEP_SWD)
#error "ADC audit requires the centered SWD 300 Hz tuned bench"
#endif
enum { STAGES=M3508_DC_POINTS+2*M3508_TONES, OFF_CAPACITY=32, SLOTS=12, STRATA=4 };
_Static_assert(M3508_SETTLE%STRATA==0 && M3508_DC_HALF%STRATA==0 && M3508_AC_HALF%STRATA==0,
               "Each of the three windows has four equal strata");
_Static_assert(OFF_CAPACITY+STAGES*SLOTS <= 1000,"Three decimal wire index digits");

typedef struct {
    uint32_t sequence,tick;
    uint16_t raw[5],ccr[3],bus,center;
} Snapshot;
static Snapshot off[OFF_CAPACITY],drive[STAGES*SLOTS];
static unsigned off_count,off_skip,drive_count,next_position;

/* One fixed, data-independent pseudorandom offset per equal-duration stratum.
 * Evenly spaced sampling alone aliases with some coherent AC test tones. */
static unsigned sample_position(unsigned stage,unsigned slot)
{
    const unsigned half=stage<M3508_DC_POINTS ? M3508_DC_HALF : M3508_AC_HALF;
    const unsigned window=slot/STRATA;
    const unsigned start=window==0 ? 0 : M3508_SETTLE+(window-1u)*half;
    const unsigned width=(window==0 ? M3508_SETTLE : half)/STRATA;
    uint32_t hash=(uint32_t)(1u+stage*SLOTS+slot)*0x9e3779b9u;
    hash^=hash>>16;
    hash*=0x85ebca6bu;
    hash^=hash>>13;
    return start+(slot%STRATA)*width+hash%width;
}

static void capture(Snapshot *sample,const AdcFrame_t *frame)
{
    sample->sequence=frame->frame_seq;
    sample->tick=frame->reference_tick;
    sample->raw[0]=frame->raw[1];
    sample->raw[1]=frame->early_w_counts;
    sample->raw[2]=frame->raw[2];
    sample->raw[3]=frame->raw[3];
    sample->raw[4]=frame->late_u_counts;
    sample->bus=frame->raw[0];
    /* CarrierClock estimates the TIM3 delay by sequential timer reads.
     * Both timestamps share the uint32_t tick clock and may wrap. */
    const uint32_t origin=frame->next_latch_tick-Board_Timing()->control_ticks;
    sample->center=(uint16_t)(frame->reference_tick-origin);
}

void AdcAudit_OffFrame(const AdcFrame_t *frame)
{
    if (off_count>=OFF_CAPACITY) return;
    if (off_skip) { --off_skip; return; }
    capture(&off[off_count++],frame);
    off_skip=12u;
}

void AdcAudit_Begin(void)
{
    drive_count=0;
    next_position=sample_position(0,0);
}

void AdcAudit_DriveFrame(unsigned stage,unsigned position,const AdcFrame_t *frame)
{
    if (position!=next_position || drive_count>=STAGES*SLOTS || stage!=drive_count/SLOTS)
        return;
    Snapshot *sample=&drive[drive_count];
    capture(sample,frame);
    /* The current epoch has latched; the PI has not yet called Pwm_Commit
     * for the next one. CCR gives timer compare geometry, not a measured
     * MOSFET transition or analog settling time. */
    Pwm_AuditReadCompares(sample->ccr);
    ++drive_count;
    if (drive_count<STAGES*SLOTS)
        next_position=sample_position(drive_count/SLOTS,drive_count%SLOTS);
}

size_t AdcAudit_Read(const char *command,const CurrentSensing_t *sense,uint8_t *dst,size_t capacity)
{
    if (!command || !sense || !dst || !sense->calibrated) return 0;
    const BoardTiming_t *t=Board_Timing();
    if (strcmp(command,"AHD")==0) {
        if (capacity<50u) return 0;
        const uint8_t header[8]={'A','D','H','1',1,SLOTS,STAGES,OFF_CAPACITY};
        const uint16_t sizes[4]={(uint16_t)off_count,(uint16_t)drive_count,
                                  sense->config.adc_rail_margin_counts,0};
        const uint32_t rank_ticks=(uint32_t)(0.5+
            (BOARD_CURRENT_ADC_CYCLES+12.5)*t->current_oversampling*t->tick_hz/BOARD_ADC_HZ);
        const uint32_t timing[8]={t->tick_hz,t->pwm_arr,t->pwm_period_ticks,t->control_ticks,
            t->current_reference_ticks,rank_ticks,BOARD_CREST_UPDATE,t->current_oversampling};
        memcpy(dst,header,8); memcpy(dst+8,sizes,8); memcpy(dst+16,timing,32);
        return Bench_AppendCRC(dst,48,capacity);
    }
    if (strcmp(command,"AZR")==0) {
        if (capacity<38u) return 0;
        const float *z=sense->config.zero_offset_counts;
        const float zeros[5]={z[0],sense->early_w_zero,z[1],z[2],sense->late_u_zero};
        memcpy(dst,"ADZ1",4); memcpy(dst+4,zeros,20); memcpy(dst+24,sense->amps_per_count,12);
        return Bench_AppendCRC(dst,36,capacity);
    }
    if (capacity<40u || command[0]!='A' || strlen(command)!=4u) return 0;
    uint16_t index=0;
    for (unsigned i=1;i<=3;++i) {
        if (command[i]<'0' || command[i]>'9') return 0;
        index=(uint16_t)(10u*index+(unsigned)(command[i]-'0'));
    }
    if (index>=off_count+drive_count) return 0;
    const bool passive=index<off_count;
    const unsigned local=passive ? index : index-off_count;
    const Snapshot *sample=passive ? &off[local] : &drive[local];
    const uint8_t stage=passive ? 255u : (uint8_t)(local/SLOTS);
    const uint8_t slot=passive ? (uint8_t)local : (uint8_t)(local%SLOTS);
    const uint16_t position=passive ? 0 : (uint16_t)sample_position(stage,slot);
    memcpy(dst,"ADR1",4); memcpy(dst+4,&index,2); dst[6]=stage; dst[7]=slot;
    memcpy(dst+8,&position,2); memcpy(dst+10,&sample->bus,2);
    memcpy(dst+12,&sample->sequence,4); memcpy(dst+16,&sample->tick,4);
    memcpy(dst+20,sample->raw,10); memcpy(dst+30,sample->ccr,6); memcpy(dst+36,&sample->center,2);
    return Bench_AppendCRC(dst,38,capacity);
}
#endif
