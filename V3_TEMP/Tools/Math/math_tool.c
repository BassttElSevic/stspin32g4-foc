#include "math_tool.h"
#include <math.h>
#include <stddef.h>

float Math_Phase(const MathBackend_t *backend,float y,float x)
{
    return backend && backend->phase?backend->phase(backend->context,y,x):atan2f(y,x);
}
bool Math_SinCos(const MathBackend_t *backend, float a, float *s, float *c)
{
    if (!s || !c || !isfinite(a)) return false;
    if (backend && backend->sincos) {
        if (!backend->sincos(backend->context, a, s, c)) return false;
    } else { *s = sinf(a); *c = cosf(a); }
    return isfinite(*s) && isfinite(*c);
}
AlphaBeta_t Math_Clarke(PhaseCurrent_t i)
{
    return (AlphaBeta_t){(2.0f*i.ia-i.ib-i.ic)/3.0f,
                         (i.ib-i.ic)*0.57735026919f};
}
DQ_t Math_Park(AlphaBeta_t x, float s, float c)
{ return (DQ_t){x.alpha*c+x.beta*s, -x.alpha*s+x.beta*c}; }
AlphaBeta_t Math_InversePark(DQ_t x, float s, float c)
{ return (AlphaBeta_t){x.d*c-x.q*s, x.d*s+x.q*c}; }
float Math_Clamp(float x, float lo, float hi)
{
    if (!isfinite(x) || !isfinite(lo) || !isfinite(hi) || lo > hi) return NAN;
    return x < lo ? lo : (x > hi ? hi : x);
}
bool Math_LimitDQ(DQ_t x, float limit, DQ_t *out)
{
    if (!out || !isfinite(x.d) || !isfinite(x.q) || !isfinite(limit) || limit < 0) return false;
    const float mag2=x.d*x.d+x.q*x.q;
    if(!isfinite(mag2))return false;
    if(mag2<=limit*limit){*out=x;return true;}
    float k=limit/sqrtf(mag2);
    *out = (DQ_t){x.d*k, x.q*k};
    return true;
}

__attribute__((noinline)) float Math_WrapRadians(float x)
{
 const float turn=6.28318530718f;
 if(x>=0.0f && x<turn)return x;
 if(x>=turn && x<2.0f*turn)return x-turn;
 if(x<0.0f && x>=-turn)return x+turn;
 x=fmodf(x,turn);
 return x<0.0f?x+turn:x;
}

float Math_SignedArc(float angle_rad)
{
    const float turn = 6.28318530718f;
    const float positive = Math_WrapRadians(angle_rad);
    return positive > 0.5f * turn ? positive - turn : positive;
}

float Math_SlewStep(float current, float target, float max_step)
{
    return current + Math_Clamp(target - current, -max_step, max_step);
}

float Math_WrapNearbyRadians(float angle_rad)
{
    if (angle_rad >= 6.2831853f) angle_rad -= 6.2831853f;
    if (angle_rad < 0.0f) angle_rad += 6.2831853f;
    return angle_rad;
}

float Math_EncoderDeltaRadians(uint32_t count,uint32_t reference,uint32_t counts_per_turn)
{
    if(!counts_per_turn)return NAN;
    int64_t delta=(int64_t)count-reference;
    if(delta>(int64_t)(counts_per_turn/2u))delta-=counts_per_turn;
    if(delta<-(int64_t)(counts_per_turn/2u))delta+=counts_per_turn;
    return (float)delta*(6.28318530718f/(float)counts_per_turn);
}
