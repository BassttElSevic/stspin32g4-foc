#pragma once
#include "math_tool.h"

typedef struct {
    float initial_a, hold_s, ramp_a_per_s, limit_a;
    float limit_hold_s, timeout_s, confirmation_s;
} HfiStartupConfig;

typedef struct {
    float current_a, motion_s, at_limit_s;
} HfiStartup;

typedef enum { HFI_STARTING, HFI_START_MOVING, HFI_START_TIMEOUT } HfiStartupStatus;

/* Validate the ramp can reach the cap and hold it within the overall timeout. */
bool HfiStartup_ConfigValid(const HfiStartupConfig *config);

/* Near-zero speed torque search. All currents are magnitudes in A.
 * Zero-initialize state at start. Caller qualifies angle and motion. */
HfiStartupStatus HfiStartup_Step(HfiStartup *state, const HfiStartupConfig *config,
                                float age_s, float dt_s, bool angle_valid, bool moving);

/* Terminal EMF, in V, must point along signed Q within 45 electrical degrees. */
bool HfiStartup_EmfAgrees(AlphaBeta_t emf, float angle_rad, float direction, float minimum_v);

/* First 16 of each 48 carrier apertures. Return a signed terminal EMF in V
 * only for two complete packets separated by 1..10 ms. State is caller owned. */
typedef struct {
    AlphaBeta_t sum_i, sum_v, prior_i, last_v;
    uint32_t prior_tick, sample_tick;
    uint8_t phase, valid;
} HfiEmfSampler;
bool HfiStartup_SampleEmf(HfiEmfSampler *s, const float phase_v[3], bool voltage_valid,
                          AlphaBeta_t current, uint32_t tick, uint32_t tick_hz, float rs);
