#ifndef FOC_H
#define FOC_H
#include <stdbool.h>
#include <stdint.h>
#include "math_tool.h"
#include "pi_controller.h"
#include "voltage_model.h"

/* Incremental inverter impedance projected along and across the bias current.
 * Knots supplied by the board are in ascending A; values exclude winding Rs. */
enum { FOC_TRIM_KNOTS=7 };
typedef struct {float bias_a,parallel_ohm,normal_ohm;} CurrentTrimKnot;
typedef struct {
    const CurrentTrimKnot *current_trim;
    float trim_bandwidth_rad_s,trim_bus_min_v,trim_bus_max_v;
    PIConfig_t id_pi;
    PIConfig_t iq_pi;
    float modulation_limit;           /* 无量纲 (0,1]，由项目配置提供 */
    float voltage_limit_v;            /* Maximum dq voltage vector, V peak. */
    MathBackend_t math;
} FocConfig_t;

typedef struct {
    AlphaBeta_t voltage_v; /* Added in the stationary frame before SVPWM. */
    float reserve_v;       /* At least the norm of voltage_v, phase peak. */
} FocExcitation_t;

typedef struct {
    PhaseCurrent_t current_a;
    float theta_current_rad;
    float theta_voltage_rad;
    float bus_voltage_v;
    float id_reference_a;
    float iq_reference_a;
    float d_feedforward_v;
    float omega_e,ld_h,lq_h,flux_wb;
    uint32_t (*ticks)(void); /* Optional DWT clock, in timer ticks. */
    const FocExcitation_t *excitation;
} FocInput_t;

typedef struct {
    DutyABC_t duty;
    DQ_t current_dq_a;
    DQ_t requested_voltage_v;
    DQ_t applied_voltage_v;
    AlphaBeta_t applied_stationary_v;
    uint32_t park_tick,pi_tick,svpwm_tick;
    uint8_t sector;
    bool voltage_limited;
    bool valid;
} FocOutput_t;

typedef struct {
    FocConfig_t config;
    PIController_t id_pi;
    PIController_t iq_pi;
    float previous_omega_e;
    bool speed_feedforward_initialized;
    DQ_t trim_sum,trim_mean;
    unsigned trim_samples;
} Foc_t;

bool FOC_Init(Foc_t *foc, const FocConfig_t *config);
/* Disarmed tuning. Non-null axes are validated together and reinitialized;
 * other axes keep their state. trim is the map to use after success. */
bool FOC_ConfigureCurrentPi(Foc_t *foc,const PIConfig_t *d,const PIConfig_t *q,const CurrentTrimKnot *trim);
/* Disarmed fixture may temporarily select a trim map and gains. Keeps accumulated
 * PI state until an explicit reset. Invalid settings leave the live state intact. */
bool FOC_ApplyTuningConfig(Foc_t *foc,const FocConfig_t *settings);
static inline FocConfig_t FOC_ReadConfig(const Foc_t *foc){return foc->config;}
void FOC_Reset(Foc_t *foc);
/* Seed the running PI from a voltage already expressed in the new D/Q frame.
 * Feedback and reference are D/Q A, voltage is V and omega is electrical rad/s. */
void FOC_MatchVoltage(Foc_t *foc,DQ_t voltage,DQ_t measured,DQ_t reference,
                      float omega_e,float ld_h,float lq_h,float flux_wb);
/* One call after each successful CCR write. Integral state is preserved when gains change. */
void FOC_TrackOperatingCurrent(Foc_t *foc,DQ_t current,float bus_v);
bool FOC_Step(Foc_t *foc, const FocInput_t *input, FocOutput_t *output);
#endif
