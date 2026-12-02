#ifndef TOOLS_PID_H
#define TOOLS_PID_H
#include "pi_controller.h"

typedef struct {
    PIConfig_t pi;
    float kd_s;
    float derivative_filter_tau_s;
} PIDConfig_t;

typedef struct {
    PIController_t pi;
    float kd_s;
    float derivative_filter_tau_s;
    float previous_measurement;
    float filtered_derivative;
    bool derivative_initialized;
} PIDController_t;

/* One context per loop. Output uses the PI limits. The derivative acts on
 * measurement with a first-order filter. dt_s is the actual update period.
 * Init returns false on invalid gains. Update returns NAN for invalid input. */
bool PID_Init(PIDController_t *pid, const PIDConfig_t *config);
void PID_Reset(PIDController_t *pid, float output, float measurement);
/* Seed before the first update, using the same reference, measurement and dt. */
void PID_MatchOutput(PIDController_t *pid, float output, float reference,
                     float measurement, float dt_s);
float PID_Update(PIDController_t *pid, float reference, float measurement, float dt_s);
/* Feed back the output actually applied after downstream limiting. */
void PID_TrackOutput(PIDController_t *pid, float applied);
#endif
