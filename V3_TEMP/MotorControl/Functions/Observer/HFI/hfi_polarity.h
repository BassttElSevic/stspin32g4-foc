#pragma once
#include "hfi_carrier.h"

/* Each group contains the fundamental current phasors and the second harmonic
 * of both stationary currents and the three measured terminal voltages. */
enum { HFI_POLE_CHANNELS=7, HFI_POLE_GROUPS=5 };
typedef struct {
    Phasor values[HFI_POLE_CHANNELS];
    unsigned count;
} HfiPoleGroup;
typedef struct {
    unsigned frame, cycles, good, scans;
    float drive, ripple, lag;
    Phasor correction[2], block[HFI_POLE_CHANNELS];
    HfiPoleGroup group[2][HFI_POLE_GROUPS];
} HfiPoleProbe;
typedef struct {
    float angle, residual_v, pilot_condition, ripple, drive;
    Phasor residual[2], fundamental;
    unsigned valid;
} HfiPoleResult;
void HfiPole_Init(HfiPoleProbe *p);
/* Commands one zero-mean 16-aperture rotating carrier. Each sample uses the
 * actual current and completed voltage bank. Returns true at the end of a scan. */
bool HfiPole_Step(HfiPoleProbe *p,PhaseCurrent_t current,const HfiVoltageAperture *voltage,
                  float dt,AlphaBeta_t *next);
HfiPoleResult HfiPole_Solve(const HfiPoleProbe *p,unsigned half);
