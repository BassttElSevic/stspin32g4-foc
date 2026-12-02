#ifndef PHASE_SAMPLING_H
#define PHASE_SAMPLING_H
#include "adc_driver.h"
#include "math_tool.h"

#ifdef SWD_BENCH
typedef enum {
    VOLTAGE_BANK_STATUS=2, VOLTAGE_CURRENT_UNUSABLE,
    VOLTAGE_INTERVAL_ORDER, VOLTAGE_FRAME_SEQUENCE, VOLTAGE_EPOCH_SEQUENCE,
    VOLTAGE_CONTROL_INTERVAL, VOLTAGE_TIMESTAMP, VOLTAGE_SCAN_COUNT,
    VOLTAGE_GROUP_INCOMPLETE, VOLTAGE_GROUP_BUS_RANGE, VOLTAGE_SINGLE_EPOCH
} VoltageDropReason;
#endif

/* Sum actual ADC banks and the currents interpolated to their centroids.
 * Only the current interrupt writes this accumulator, after submitting PWM. */
typedef struct {
    PhaseCurrent_t current_sum;
    uint32_t phase_sum[3],bus_sum,min_bus,max_bus,first_tick,tick_sum;
    unsigned count,scans;
    PlatformStatus_t status;
#ifdef SWD_BENCH
    uint32_t rejected_sequence;
    uint8_t rejected_reason,rejected_status;
#endif
    bool voltage_requested;
} PhaseSamplingWindow_t;
typedef struct {
    AlphaBeta_t voltage,current;
    uint32_t tick;
    float bus,min_bus,max_bus;
    PlatformStatus_t status;
} PhaseSamplingResult_t;
typedef struct {
    PhaseSamplingWindow_t window;
    PhaseCurrent_t previous_current;
    uint32_t previous_tick, previous_sequence, previous_epoch;
    bool previous_usable;
} PhaseSampling_t;

/* One context per stream. Add after PWM commit in the current IRQ. Frame and
 * current are from the same conversion; mask is group size minus one. */
/* Elapsed time since the last captured frame; enforces the solved cadence.
 * Epoch continuity against the last PWM commit is checked by the caller. */
bool PhaseSampling_Elapsed(const PhaseSampling_t *s,const AdcFrame_t *f,
                           const BoardTiming_t *timing,float *seconds);
static inline PhaseSamplingWindow_t PhaseSampling_Window(const PhaseSampling_t *s) { return s->window; }
void PhaseSampling_Reset(PhaseSampling_t *sampling);
void PhaseSampling_Add(PhaseSampling_t *sampling, const AdcFrame_t *frame, PhaseCurrent_t current,
                       unsigned mask, bool usable, bool requested);
/* Decode an immutable completed window in PendSV. Times are hardware ticks,
 * current is A, voltages are V. The caller applies the board's bus limits. */
PhaseSamplingResult_t PhaseSampling_Decode(const PhaseSamplingWindow_t *window, unsigned stride);
#endif
