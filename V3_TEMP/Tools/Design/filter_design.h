#ifndef FILTER_DESIGN_H
#define FILTER_DESIGN_H
#include <math.h>

/* Discretizations used by the existing filters. dt and tau are in seconds. */
static inline float Filter_LagWeight(float dt,float tau)
{
    return dt/(tau+dt);
}
static inline float Filter_ZohWeight(float dt,float tau)
{
    return 1.0f-expf(-dt/tau);
}

typedef struct { float b0,b1,a2; } NotchCoefficients_t;
/* dt_s is the filter update period. Both frequency arguments are in Hz. */
NotchCoefficients_t Filter_DesignNotch(float dt_s,float frequency_hz,float bandwidth_hz);
#endif
