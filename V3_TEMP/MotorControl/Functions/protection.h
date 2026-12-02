#ifndef MOTOR_PROTECTION_H
#define MOTOR_PROTECTION_H
#include "math_tool.h"

typedef struct {
    float absolute_rad_s;
    float relative;
} ObserverSpeedWindow_t;

typedef struct {
    float phase_trip_a, bus_min_v, bus_max_v;
    float brake_max_a, brake_taper_v, brake_cutoff_v;
    float flux_relative_tolerance;
    ObserverSpeedWindow_t run_speed_window;
    float loss_s;
} ProtectionConfig_t;

typedef struct {
    float invalid_s, last_valid_speed_rad_s;
    bool have_valid_speed;
} ProtectionContext_t;

typedef enum { OBS_VALID, OBS_HOLD, OBS_LOST } ObserverStatus_t;
bool Protection_CheckPhaseCurrent(PhaseCurrent_t current, float trip_a);
bool Protection_CheckBusVoltage(float bus_v, float minimum_v, float maximum_v);
bool Protection_LimitDQCurrent(DQ_t request, float max_a, DQ_t *limited);
float Protection_LimitRegeneration(float iq_a, float bus_v, int direction,
                                   const ProtectionConfig_t *config);
/* Apply the bus-dependent brake cap and the final D/Q vector limit. */
bool Protection_LimitCurrentReference(DQ_t request,float motor_limit_a,float bus_v,int direction,
                                      bool tracking,const ProtectionConfig_t *config,DQ_t *limited);
#endif
