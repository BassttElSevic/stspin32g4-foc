#pragma once
#include "motor_modules.h"

#include "rotating_hfi.h"
#include "rotating_hfi_config.h"
#include "hfi_carrier.h"
typedef struct {
    uint32_t tick;
    float axis,pole,angle,omega,low_uH,high_uH,first,second,iq_a;
} RotatingHfiRow;
typedef struct {
    uint32_t sweeps,flips,polarized,frames,epoch_gaps,stop_tick;
    float peak_a,probe_v,period_s,final_angle;
    float response[RHFI_DIRECTIONS];
    RotatingHfiRow row[RHFI_USE_D_PULSE?RHFI_ACQUIRE_SWEEPS:170];
    uint32_t carrier_off_tick; /* First PWM preload committed without injection. */
} RotatingHfiRecord;
extern volatile RotatingHfiRecord rotating_hfi_record;
/* A fixture can supply D/Q references or request an independent motion shot.
 * Acquire/commutate remains owned by the normal HFI startup. */
typedef struct {
    bool external_reference,pulse;
    float pulse_angle_rad;
} HfiFixtureInput_t;
typedef struct {
    DQ_t reference_a;
    float angle_rad,initial_angle_rad,speed_e_rad_s,window_period_s;
    unsigned windows,motion_window;
    bool angle_valid;
} HfiFixtureFeedback_t;
void StartHfi_SetFixture(HfiFixtureInput_t fixture);
bool StartHfi_ReadFixture(HfiFixtureFeedback_t *sample);
void StartHfi_SetFixtureReference(DQ_t reference_a);
/* Read-only sample from the last complete startup EMF aperture, in volts. */
bool StartHfi_ReadEmf(uint32_t tick,AlphaBeta_t *emf);

extern const StartupDescriptor_t StartHfi_Descriptor;
