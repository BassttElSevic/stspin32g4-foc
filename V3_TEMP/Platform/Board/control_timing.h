#ifndef CONTROL_TIMING_H
#define CONTROL_TIMING_H
#include <stdint.h>
#include "timing_solver.h"
/* DWT ticks at the core clock. A stage has one writer. Histograms give upper
 * bounds in 1-us buckets; the overflow bucket uses the observed maximum. */
typedef enum { CT_JEOS, CT_CURRENT, CT_PARK, CT_PI, CT_SVPWM, CT_CCR, CT_HSO,
               CT_DEFERRED=8, CT_MEDIUM, CT_STAGE_COUNT } ControlStage_t;
enum { CT_BUCKETS=97 };
typedef struct {
    uint32_t count, minimum, maximum, maximum_mode;
    uint64_t total;
    uint32_t bucket[CT_BUCKETS];
} ControlDuration_t;
typedef struct {
    ControlDuration_t stages[CT_STAGE_COUNT];
    uint32_t fast_frames, missing_measurements, stale_estimates, max_estimate_age;
    uint32_t min_deadline_slack, late_writes, adc_errors, dma_errors;
    uint32_t max_trigger_to_commit,max_expected_jeos_to_irq,physical_max_mode;
} ControlTiming_t;
extern volatile ControlTiming_t control_timing;
static inline void ControlTiming_AdcError(void){++control_timing.adc_errors;}
static inline void ControlTiming_DmaError(void){++control_timing.dma_errors;}
static inline void ControlTiming_LateWrite(void){++control_timing.late_writes;}
static inline void ControlTiming_Missing(uint32_t count){control_timing.missing_measurements+=count;}
static inline void ControlTiming_EstimateAge(uint32_t ticks){
    if(ticks>control_timing.max_estimate_age)control_timing.max_estimate_age=ticks;
}
void ControlTiming_Record(ControlStage_t stage,uint32_t ticks,uint32_t mode);
void ControlTiming_RecordCommit(const BoardTiming_t *timing, uint32_t mode, uint32_t reference_tick,
                                uint32_t latch, uint32_t irq_tick, uint32_t written);
void ControlTiming_RecordFastStage(unsigned slot, uint32_t mode, uint32_t start, uint32_t corrected,
                                  uint32_t park, uint32_t pi, uint32_t svpwm, uint32_t written);
#endif
