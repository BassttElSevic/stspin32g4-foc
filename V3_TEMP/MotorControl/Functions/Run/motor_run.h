#pragma once
#include "motor_modules.h"
/* A position law supplies a mechanical speed command. No physical multi-turn
 * source is registered on this board. The same cascade can be exercised off-board. */
typedef struct {
    SpeedController_t speed;
    PositionStep_t position_step;
    void *position_context;
    DQ_t target;
    float speed_reference_rad_s,release_rate,ramp,age_s;
    bool release_id;
} MotorRun_t;
bool MotorRun_Init(MotorRun_t *run,const MotorControlConfig_t *config);
void MotorRun_Enter(MotorRun_t *run,const RotorEstimate_t *estimate,DQ_t applied,bool match_speed_output);
void MotorRun_Stop(MotorRun_t *run);
void MotorRun_CommandChanging(MotorRun_t *run,const RunCommand_t *previous,const RunCommand_t *next,
                              const RotorEstimate_t *estimate,float applied_iq);
ModuleResult_t MotorRun_Step(MotorRun_t *run,const RunCommand_t *command,const RotorEstimate_t *estimate,
                             float measured_iq,float applied_iq,float dt_s);
