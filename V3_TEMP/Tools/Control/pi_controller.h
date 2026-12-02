#ifndef CONTROLLER_H
#define CONTROLLER_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp;
    float ki_per_s;
    float dt_s;
    float output_min;
    float output_max;
} PIConfig_t;

typedef struct {
    PIConfig_t config;
    float integrator;
    float last_error;
    float last_output;
    float committed_increment;       /* 供后级饱和处理；模块内部状态 */
} PIController_t;

bool PI_ConfigValid(const PIConfig_t *config);
bool PI_Init(PIController_t *pi, const PIConfig_t *config);
float PI_UpdateSplit(PIController_t *,float proportional_error,float integral_error,float dt_s);
float PI_Update(PIController_t *pi, float error);
void PI_Reset(PIController_t *pi, float initial_output);
void PI_TrackAppliedOutput(PIController_t *pi, float applied_output);

/* Caller has validated all axes before publishing a coordinated change. */
static inline void PI_ApplyValidatedConfig(PIController_t *pi,const PIConfig_t *config){pi->config=*config;}

/* Running gain schedule, same units as PIConfig_t. Retains integral and rollback state. */
static inline void PI_SetIntegralGain(PIController_t *pi,float ki_per_s)
{
    pi->config.ki_per_s=ki_per_s;
}

/* Transfer an output offset between feedforward and integral action. */
static inline void PI_ShiftIntegral(PIController_t *pi, float delta_output)
{
    pi->integrator += delta_output;
}

/* Downstream accepted this update. Discard its rollback amount. */
static inline void PI_AcceptOutput(PIController_t *pi)
{
    pi->committed_increment = 0.0f;
}

bool Controller_DesignCurrentPI(float resistance_ohm,
                               float inductance_h,
                               float bandwidth_hz,
                               float dt_s,
                               float output_limit_v,
                               PIConfig_t *out);

#endif
