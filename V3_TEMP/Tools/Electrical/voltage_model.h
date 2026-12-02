#ifndef VOLTAGE_MODEL_H
#define VOLTAGE_MODEL_H
#include "math_tool.h"
typedef struct {
    float phase_v[3],lag_s,rank_s,stride_s,tau_s;
    unsigned scans;
} PhaseVoltageAperture_t;

/* Linear SVPWM phase-peak ceiling before the caller's configured clamp. */
static inline float Voltage_PhasePeakLimit(float bus_v,float modulation)
{
    return bus_v*modulation*0.57735026919f;
}

/* Duty is unitless. Voltages below are phase peak, in the stationary frame. */
AlphaBeta_t FOC_DutyVector(DutyABC_t duty);
/* Mean applied alpha/beta voltage between consecutive current samples. */
AlphaBeta_t FOC_AppliedVoltage(AlphaBeta_t previous,AlphaBeta_t recent,PhaseCurrent_t current,
                               float bus_v,float recent_weight,float deadtime_duty);
bool SVPWM_Calculate(AlphaBeta_t voltage_v, float bus_voltage_v,
                     float modulation_limit, DutyABC_t *duty,
                     uint8_t *sector);

#endif
