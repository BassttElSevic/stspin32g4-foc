#ifndef MATH_TOOL_H
#define MATH_TOOL_H
#include <stdbool.h>
#include <stdint.h>

typedef struct { float ia, ib, ic; } PhaseCurrent_t;
typedef struct { float alpha, beta; } AlphaBeta_t;
typedef struct { float d, q; } DQ_t;
typedef struct { float a, b, c; } DutyABC_t;

typedef bool (*SinCosFn_t)(void *context, float radians,
                          float *sin_value, float *cos_value);
typedef struct {
    SinCosFn_t sincos;                /* NULL 选择软件实现 */
    void *context;
    float (*phase)(void *context,float y,float x); /* atan2(y,x), radians */
} MathBackend_t;
/* Shortest mechanical displacement in radians; inputs are counts within one turn. */
float Math_EncoderDeltaRadians(uint32_t count,uint32_t reference,uint32_t counts_per_turn);
/* Shortest signed displacement in (-pi, pi]. */
float Math_SignedArc(float angle_rad);
/* Advance by at most max_step per call. A zero step holds the previous value. */
float Math_SlewStep(float current, float target, float max_step);
/* Single-turn correction for a recently extrapolated wrapped angle. */
float Math_WrapNearbyRadians(float angle_rad);
float Math_WrapRadians(float angle_rad);
float Math_Phase(const MathBackend_t *backend,float y,float x);

bool Math_FastSinCos(float angle,float *s,float *c);
bool Math_SinCos(const MathBackend_t *backend, float angle_rad,
                float *sin_value, float *cos_value);
AlphaBeta_t Math_Clarke(PhaseCurrent_t current);
DQ_t Math_Park(AlphaBeta_t value, float sin_angle, float cos_angle);
AlphaBeta_t Math_InversePark(DQ_t value, float sin_angle, float cos_angle);
float Math_Clamp(float value, float lower, float upper);
bool Math_LimitDQ(DQ_t requested, float limit, DQ_t *applied);

#endif
