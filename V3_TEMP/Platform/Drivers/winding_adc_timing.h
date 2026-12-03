#ifndef M3508_WINDING_ADC_TIMING_H
#define M3508_WINDING_ADC_TIMING_H

#include "timing_solver.h"

/* Halfword indices in either DMA bank. Each regular scan has two ranks. */
enum { WINDING_ADC_MOVING_OFFSET = 0, WINDING_ADC_ANCHOR_OFFSET = 2, WINDING_ADC_SCANS = 2 };

static inline uint32_t WindingAdc_AnchorTrigger(const BoardTiming_t *t)
{
    /* Keep the same physical PWM phase AND epoch age as the protection tap
     * in the normal bank. Only the other regular scan moves. */
    return t->terminal_first_ticks + (t->terminal_scans_per_control - 1u)*t->terminal_stride_ticks;
}

static inline uint32_t WindingAdc_MovingTrigger(const BoardTiming_t *t, unsigned slot)
{
    const uint32_t base = t->terminal_sweep_start_ticks + t->pwm_period_ticks*slot/ADC_VOLTAGE_SWEEP_SLOTS;
    const uint32_t adc_guard = (t->commit_guard_ticks + 1u)/2u;
    if (base + t->terminal_scan_ticks + adc_guard > WindingAdc_AnchorTrigger(t))
        return base >= t->pwm_period_ticks ? base - t->pwm_period_ticks : 0u;
    return base;
}

static inline bool WindingAdc_GridValid(const BoardTiming_t *t)
{
    if (!t || !t->control_ticks || t->control_ticks > UINT16_MAX ||
        t->control_divider != 2u || t->pwm_period_ticks != t->control_ticks/2u ||
        t->control_ticks % 2u || t->current_on_tim3 || t->carrier_frame_enabled ||
        t->terminal_scans_per_control != 5u || t->terminal_samples_per_pwm ||
        !t->terminal_stride_ticks || !t->terminal_scan_ticks || !t->terminal_rank_ticks ||
        !t->commit_guard_ticks || t->pwm_period_ticks < ADC_VOLTAGE_SWEEP_SLOTS ||
        t->tim3_arr >= t->control_ticks || t->terminal_scan_ticks >= t->control_ticks ||
        t->current_ready_ticks >= t->control_ticks || t->commit_guard_ticks >= t->control_ticks ||
        t->terminal_first_ticks >= t->control_ticks || t->terminal_stride_ticks >= t->control_ticks ||
        t->terminal_sweep_start_ticks >= t->control_ticks) return false;

    const uint32_t anchor = WindingAdc_AnchorTrigger(t);
    const uint32_t adc_guard = (t->commit_guard_ticks + 1u)/2u;
    if (anchor >= t->tim3_arr || anchor + t->terminal_scan_ticks + t->commit_guard_ticks > t->control_ticks)
        return false;
    for (unsigned slot = 0; slot < ADC_VOLTAGE_SWEEP_SLOTS; ++slot) {
        const uint32_t moving = WindingAdc_MovingTrigger(t, slot);
        if (moving < t->current_ready_ticks + adc_guard ||
            moving + t->terminal_scan_ticks + adc_guard > anchor) return false;
    }
    return true;
}

#endif
