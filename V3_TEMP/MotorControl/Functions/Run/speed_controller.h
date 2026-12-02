#ifndef MOTOR_SPEED_CONTROLLER_H
#define MOTOR_SPEED_CONTROLLER_H
#include "pid.h"
#include "sliding_speed.h"
#include "ladrc_speed.h"

typedef enum { SPEED_CTRL_PID, SPEED_CTRL_SMC, SPEED_CTRL_LADRC } SpeedControllerType_t;
typedef struct {
    SpeedControllerType_t type;
    bool ramp_feedforward;
    PIDConfig_t pid;
    SlidingSpeedConfig smc;
    float ladrc_bandwidth_hz, eso_bandwidth_hz, input_gain_rad_s2_per_a;
} SpeedControllerConfig_t;
typedef struct {
    SpeedControllerConfig_t config;
    union { PIDController_t pid; SlidingSpeed smc; ESO_t eso; } state;
    float last_applied_iq_a;
    bool entering;
} SpeedController_t;
bool SpeedController_Init(SpeedController_t *s,const SpeedControllerConfig_t *c);
/* Stop-only retune. Rejected settings leave the live controller intact. */
bool SpeedController_Reconfigure(SpeedController_t *s,const SpeedControllerConfig_t *c);
/* Copy under the caller's control critical section. Inactive ESO returns zero fields. */
ESO_t SpeedController_ReadEso(const SpeedController_t *s);
void SpeedController_Reset(SpeedController_t *s,float initial_iq_a);
float SpeedController_Step(SpeedController_t *s,float reference,float speed,float iq,float dt);
void SpeedController_MatchOutput(SpeedController_t *s,float applied_iq_a);
void SpeedController_TrackAppliedOutput(SpeedController_t *s,float applied_iq_a);
#endif
