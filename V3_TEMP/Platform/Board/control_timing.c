#include "control_timing.h"
#include "board_config.h"
volatile ControlTiming_t control_timing;
void ControlTiming_Record(ControlStage_t stage,uint32_t ticks,uint32_t mode)
{
    volatile ControlDuration_t *s=&control_timing.stages[stage];
    unsigned slot=(ticks+(BOARD_TIMER_HZ/1000000u)-1u)/(BOARD_TIMER_HZ/1000000u);
    if(slot>=CT_BUCKETS) slot=CT_BUCKETS-1u;
    if(!s->count || ticks<s->minimum) s->minimum=ticks;
    if(!s->count || ticks>s->maximum){s->maximum=ticks;s->maximum_mode=mode;}
    s->total+=ticks;
    ++s->bucket[slot];
    ++s->count;
}

void ControlTiming_RecordCommit(const BoardTiming_t *timing, uint32_t mode, uint32_t reference_tick,
                                uint32_t latch, uint32_t irq_tick, uint32_t written)
{
    uint32_t deadline=latch-timing->commit_guard_ticks;
    uint32_t slack=(int32_t)(deadline-written)>0?deadline-written:0;
    if(!control_timing.fast_frames || slack<control_timing.min_deadline_slack)control_timing.min_deadline_slack=slack;
    const uint32_t trigger=reference_tick-timing->current_reference_offset;
    const uint32_t latency=irq_tick-(trigger+timing->adc_sequence_ticks);
    if(latency< timing->control_ticks && latency>control_timing.max_expected_jeos_to_irq)
        control_timing.max_expected_jeos_to_irq=latency;
    if(written-trigger>control_timing.max_trigger_to_commit){
        control_timing.max_trigger_to_commit=written-trigger;control_timing.physical_max_mode=mode;
    }
    ++control_timing.fast_frames;
    ControlTiming_Record(CT_JEOS,written-irq_tick,mode);
}

void ControlTiming_RecordFastStage(unsigned slot, uint32_t mode, uint32_t start, uint32_t corrected,
                                  uint32_t park, uint32_t pi, uint32_t svpwm, uint32_t written)
{
    switch(slot){
    case 0: ControlTiming_Record(CT_CURRENT,corrected-start,mode); break;
    case 1: ControlTiming_Record(CT_PARK,park-corrected,mode); break;
    case 2: ControlTiming_Record(CT_PI,pi-park,mode); break;
    case 3: ControlTiming_Record(CT_SVPWM,svpwm-pi,mode); break;
    case 4: ControlTiming_Record(CT_CCR,written-svpwm,mode); break;
    default: break;
    }
}
