#ifndef CURRENT_SENSING_H
#define CURRENT_SENSING_H
#include <stdbool.h>
#include <stdint.h>
#include "math_tool.h"

typedef enum {
    SENSE_LOCATION_UNKNOWN, SENSE_LOW_SIDE,
    SENSE_HIGH_SIDE, SENSE_PHASE_INLINE
} SensingLocation_t;
typedef enum { PHASE_A, PHASE_B, PHASE_C } PhaseId_t;

typedef struct {
    uint8_t channel_count;            /* 1/2/3，与位置独立 */
    SensingLocation_t location;
    uint8_t adc_resolution_bits;
    float adc_reference_v;
    float shunt_ohm[3];
    float amplifier_gain[3];
    float zero_offset_counts[3];
    int8_t polarity[3];               /* +1 或 -1 */
    PhaseId_t phase_for_channel[3];
    uint16_t adc_rail_margin_counts;
    float phase_trip_a; /* Absolute raw current trip before common-mode projection. */
    float max_common_offset_a;       /* Zero disables projection, nonzero only for a 3-wire inline sensor. */
} CurrentSamplingConfig_t;

typedef struct {
    uint16_t counts[3];
    uint8_t valid_channel_mask;
    uint32_t sequence;
    bool sampling_window_valid;
} CurrentADCData_t;

typedef enum {
    CURRENT_OK, CURRENT_BAD_CONFIG, CURRENT_NOT_CALIBRATED,
    CURRENT_INVALID_FRAME, CURRENT_ADC_SATURATED,
    CURRENT_UNSUPPORTED, CURRENT_OVER_LIMIT
} CurrentStatus_t;

typedef struct {
    CurrentSamplingConfig_t config;
    float amps_per_count[3];
    uint64_t calibration_sum[3];
    uint32_t calibration_count;
    uint32_t calibration_target;
    uint32_t last_calibration_sequence;
    bool calibrated;
#ifdef SWEEP_CENTERED_CURRENT
    uint32_t centered_count,early_w_sum,late_u_sum;
    float early_w_zero,late_u_zero;
#endif
} CurrentSensing_t;

static inline bool CurrentSensing_IsCalibrated(const CurrentSensing_t *s){return s->calibrated;}
/* Counts and signed A/count for the three channels, in native ADC order. */
void CurrentSensing_ReadScale(const CurrentSensing_t *s,float zero[3],float amps_per_count[3]);

CurrentStatus_t CurrentSensing_Init(CurrentSensing_t *sense,
                                   const CurrentSamplingConfig_t *config);
CurrentStatus_t CurrentSensing_BeginCalibration(CurrentSensing_t *sense,
                                               uint32_t sample_count);
CurrentStatus_t CurrentSensing_AccumulateCalibration(
    CurrentSensing_t *sense, const CurrentADCData_t *raw, bool *finished);
CurrentStatus_t CurrentSensing_Update(const CurrentSensing_t *sense,
                                      const CurrentADCData_t *raw,
                                      PhaseCurrent_t *current);
/* Convert two simultaneous channels and reconstruct the omitted phase.
 * The omitted channel is indexed in raw ADC order and is not read. */
CurrentStatus_t CurrentSensing_UpdatePair(const CurrentSensing_t *sense,
    const CurrentADCData_t *raw, unsigned omitted_channel, PhaseCurrent_t *current);

#ifdef SWEEP_CENTERED_CURRENT
/* Native order: early U, center V, center W. Each extra aperture gets its
 * own bridge-off offset even though it shares a shunt with another rank. */
CurrentStatus_t CurrentSensing_AccumulateCenteredCalibration(CurrentSensing_t *sense,
    const CurrentADCData_t *raw, uint16_t early_w, uint16_t late_u, bool *finished);
CurrentStatus_t CurrentSensing_UpdateCentered(const CurrentSensing_t *sense,
    const CurrentADCData_t *raw, uint16_t early_w, uint16_t late_u, float trip_a,
    PhaseCurrent_t *current);
#endif

/* U and W must describe the same instant. Call only after raw checks. */
static inline PhaseCurrent_t CurrentSensing_ReconstructV(PhaseCurrent_t current)
{
    current.ib=-(current.ia+current.ic);
    return current;
}

#endif
