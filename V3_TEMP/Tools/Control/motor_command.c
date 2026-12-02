#include "motor_command.h"
#include <math.h>

bool MotorCommand_WithinLimits(const MotorCommand_t *c, float max_current_a, float max_speed_rad_s)
{
    if (!c || (unsigned)c->mode>(unsigned)MOTOR_SPEED ||
        !isfinite(c->id_a) || !isfinite(c->iq_a) ||
        hypotf(c->id_a,c->iq_a)>max_current_a || !isfinite(c->speed_rad_s) ||
        fabsf(c->speed_rad_s)>max_speed_rad_s || !isfinite(c->position_rad)) return false;
    return true;
}
