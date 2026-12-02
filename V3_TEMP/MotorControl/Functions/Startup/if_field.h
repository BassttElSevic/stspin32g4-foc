#ifndef IF_FIELD_H
#define IF_FIELD_H
#include "math_tool.h"
/* One imposed field. Electrical rad, signed mechanical rad/s and phase-peak A. */
typedef struct { float angle_rad,speed_rad_s; DQ_t current_a; } IfCommand_t;
typedef struct {
    float speed_target_rad_s,acceleration_rad_s2,alignment_a,drive_d_a,drive_q_a,ramp_s;
    uint8_t pole_pairs;
} IfRamp_t;
/* The caller supplies the sample interval and the time since entering REVUP.
 * During blend the established field speed is held and currents are at plateau. */
void IfField_Step(IfCommand_t *field,const IfRamp_t *law,bool ramping,float dt_s,float ramp_age_s);
#endif
