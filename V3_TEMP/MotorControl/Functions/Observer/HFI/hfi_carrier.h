#pragma once
#include "math_tool.h"
#include "phasor.h"

#include "voltage_model.h"
typedef PhaseVoltageAperture_t HfiVoltageAperture;
typedef struct {
    PhaseCurrent_t current[4];
    float volts[4][3];
    Phasor correction[2];
    unsigned mask, scans;
    float lag_s;
} HfiCarrier;
typedef struct {
    Phasor contrast;       /* (gd-gq)/(gd+gq) * exp(j*2*theta), stationary axes */
    float mean_inverse_h, ripple_peak_a, voltage_peak_v;
    bool valid;
} HfiCarrierResult;
typedef struct {
    float angle,omega,axis_offset;
    Phasor mean;
    int sign;
} HfiCarrierTrack;
#ifdef CONTINUOUS_HFI
typedef struct {
    uint32_t tick,sequence;
    float angle_rad,speed_e_rad_s;
    bool qualified;
} HfiTrackSample_t;
#endif
/* One set of histories for this drive. The ADC slot owns these fields from
 * acquisition through RUN. Deferred consumers read only published samples. */
typedef struct {
    HfiCarrier probe;
    HfiCarrierTrack track;
    float drive;
    uint32_t frame,epoch;
#ifdef CONTINUOUS_HFI
    HfiTrackSample_t samples[2];
    unsigned published,valid_streak;
#endif
} HfiTracking_t;
HfiTracking_t *HfiTracking_Instance(void);
void HfiTracking_Reset(HfiTracking_t *state,float initial_v);
bool HfiTracking_AcceptFrame(HfiTracking_t *state,uint32_t epoch);
void HfiTracking_AdjustDrive(HfiTracking_t *state,float ripple_a);
#ifdef CONTINUOUS_HFI
PhaseCurrent_t HfiTracking_Mean(const HfiTracking_t *state,PhaseCurrent_t newest);
void HfiTracking_Publish(HfiTracking_t *state,uint32_t centre_tick,uint32_t sequence,bool valid);
bool HfiTracking_Read(const HfiTracking_t *state,HfiTrackSample_t *sample);
#endif
/* Voltage and current refer to their own aperture centres. With demodulate
 * false, keep collecting the four terminal-voltage samples for HSO. */
HfiCarrierResult HfiCarrier_Sample(HfiCarrier *carrier,unsigned slot, PhaseCurrent_t current,
                                  const HfiVoltageAperture *voltage,float dt,float resistance,bool demodulate);
AlphaBeta_t HfiCarrier_Vector(unsigned slot,float volts);
/* Set the carrier-axis offset at an established DC bias. reference_angle is the
 * prior rotor-angle estimate in electrical radians. Call once before torque. */
bool HfiCarrier_ReferenceBias(HfiCarrierTrack *track,Phasor biased_contrast,float reference_angle);
/* Returns true when this update had enough directional response to correct the prediction. */
bool HfiCarrier_Track(HfiCarrierTrack *track,Phasor contrast,float dt,float bandwidth);
bool HfiCarrier_UpdateTrack(HfiCarrierTrack *track,HfiCarrierResult sample,float dt,float bandwidth);
float HfiCarrier_DirectionGain(const HfiCarrierResult *sample,float angle);
