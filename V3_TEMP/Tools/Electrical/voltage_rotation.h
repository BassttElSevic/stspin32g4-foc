#ifndef VOLTAGE_ROTATION_H
#define VOLTAGE_ROTATION_H
#include "math_tool.h"
typedef struct {
    AlphaBeta_t previous;
    uint32_t previous_tick, elapsed_ticks, intervals;
    float angle_sum;
    bool have_previous;
} VoltageRotationWindow;
typedef enum { ROTATION_INVALID, ROTATION_PARTIAL, ROTATION_READY } RotationStatus;
/* Two consecutive terminal vectors give a signed electrical step in radians.
 * Four valid steps yield mechanical RPM. Timestamps share the caller's timer. */
RotationStatus VoltageRotation_Sample(VoltageRotationWindow *w, AlphaBeta_t volts, uint32_t tick,
    uint32_t tick_hz, unsigned pole_pairs, uint32_t min_ticks, uint32_t max_ticks,
    float minimum_v, float *step_rad, float *rpm);
#endif
