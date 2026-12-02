#include "phase_sampling.h"

void PhaseSampling_Reset(PhaseSampling_t *sampling)
{
    *sampling=(PhaseSampling_t){.window.status=PLATFORM_NO_DATA};
}

__attribute__((optimize("O2"))) void PhaseSampling_Add(PhaseSampling_t *sampling, const AdcFrame_t *f, PhaseCurrent_t current,
                       unsigned group_mask, bool usable, bool requested)
{
    PhaseSamplingWindow_t *window=&sampling->window;
    const unsigned position=(f->frame_seq-1u)&group_mask;
    /* A new plan can enable voltage collection in the middle of a group. */
    if(position==0u)*window=(PhaseSamplingWindow_t){.min_bus=UINT32_MAX,.voltage_requested=requested,
        .status=requested?PLATFORM_OK:PLATFORM_NO_DATA};
    AdcPhaseInterval v;
    const PlatformStatus_t status=window->voltage_requested?
        Adc_ReadPhaseInterval(f->control_epoch-1u,&v):PLATFORM_NO_DATA;
    if(status==PLATFORM_INVALID_DATA){
        window->status=status;
#ifdef SWD_BENCH
        window->rejected_sequence=f->frame_seq;
        window->rejected_reason=VOLTAGE_BANK_STATUS;
        window->rejected_status=status;
#endif
    }
    if(window->status==PLATFORM_OK){
        const uint32_t ticks=f->reference_tick-sampling->previous_tick;
        const BoardTiming_t *t=Board_Timing();
        if(status!=PLATFORM_OK || !sampling->previous_usable || !usable || window->count!=position ||
           sampling->previous_sequence+1u!=f->frame_seq || sampling->previous_epoch+1u!=f->control_epoch ||
           ticks<t->control_ticks-t->commit_guard_ticks || ticks>t->control_ticks+t->commit_guard_ticks ||
           f->reference_tick-v.tick>=ticks || (position && window->scans!=v.scans)){
            window->status=PLATFORM_NO_DATA;
#ifdef SWD_BENCH
            /* Match the first failed check in the original short-circuit order. */
            VoltageDropReason reason=VOLTAGE_SCAN_COUNT;
            if(status!=PLATFORM_OK)reason=VOLTAGE_BANK_STATUS;
            else if(!sampling->previous_usable || !usable)reason=VOLTAGE_CURRENT_UNUSABLE;
            else if(window->count!=position)reason=VOLTAGE_INTERVAL_ORDER;
            else if(sampling->previous_sequence+1u!=f->frame_seq)reason=VOLTAGE_FRAME_SEQUENCE;
            else if(sampling->previous_epoch+1u!=f->control_epoch)reason=VOLTAGE_EPOCH_SEQUENCE;
            else if(ticks<t->control_ticks-t->commit_guard_ticks ||
                    ticks>t->control_ticks+t->commit_guard_ticks)reason=VOLTAGE_CONTROL_INTERVAL;
            else if(f->reference_tick-v.tick>=ticks)reason=VOLTAGE_TIMESTAMP;
            window->rejected_sequence=f->frame_seq;
            window->rejected_reason=reason;
            window->rejected_status=status;
#endif
        }else{
            const float w=(float)(f->reference_tick-v.tick)/ticks;
            window->current_sum.ia+=current.ia+w*(sampling->previous_current.ia-current.ia);
            window->current_sum.ib+=current.ib+w*(sampling->previous_current.ib-current.ib);
            window->current_sum.ic+=current.ic+w*(sampling->previous_current.ic-current.ic);
            for(unsigned p=0;p<3u;++p)window->phase_sum[p]+=v.phase_sum[p];
            window->bus_sum+=v.bus_sum;
            if(v.bus_sum<window->min_bus)window->min_bus=v.bus_sum;
            if(v.bus_sum>window->max_bus)window->max_bus=v.bus_sum;
            if(!position){window->first_tick=v.tick;window->scans=v.scans;}
            window->tick_sum+=v.tick-window->first_tick;
            ++window->count;
        }
    }
    sampling->previous_current=current;
    sampling->previous_usable=usable;
    sampling->previous_sequence=f->frame_seq;
    sampling->previous_tick=f->reference_tick;
    sampling->previous_epoch=f->control_epoch;
}

__attribute__((optimize("O2"))) PhaseSamplingResult_t PhaseSampling_Decode(const PhaseSamplingWindow_t *w,unsigned stride)
{
    PhaseSamplingResult_t h={.status=w->status};
    if(h.status!=PLATFORM_OK)return h;
    if(!w->scans || w->count!=stride){h.status=PLATFORM_NO_DATA;return h;}
    const BoardTiming_t *t=Board_Timing();
    const float per_scan=1.0f/w->scans,scale=1.0f/stride;
    const float bus_scale=t->vbus_volts_per_count*per_scan;
    h.min_bus=w->min_bus*bus_scale;
    h.max_bus=w->max_bus*bus_scale;
    const float volts=t->terminal_volts_per_count*(per_scan*scale);
    h.voltage=Math_Clarke((PhaseCurrent_t){w->phase_sum[0]*volts,w->phase_sum[1]*volts,w->phase_sum[2]*volts});
    h.current=Math_Clarke((PhaseCurrent_t){w->current_sum.ia*scale,w->current_sum.ib*scale,w->current_sum.ic*scale});
    h.bus=w->bus_sum*(t->vbus_volts_per_count*(per_scan*scale));
    h.tick=w->first_tick+w->tick_sum/stride;
    return h;
}

bool PhaseSampling_Elapsed(const PhaseSampling_t *s,const AdcFrame_t *f,const BoardTiming_t *t,float *seconds)
{
    const uint32_t interval=f->reference_tick-s->previous_tick;
    if(f->frame_seq!=s->previous_sequence+1u || interval<t->control_ticks-t->commit_guard_ticks ||
       interval>t->control_ticks+t->commit_guard_ticks)return false;
    *seconds=interval*t->seconds_per_tick;
    return true;
}
