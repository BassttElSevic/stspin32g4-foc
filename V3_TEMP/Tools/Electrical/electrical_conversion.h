#ifndef ELECTRICAL_CONVERSION_H
#define ELECTRICAL_CONVERSION_H
#include <stdbool.h>
#include <math.h>

/* 12-bit ADC divider conversions used by both terminal and bus channels. */
static inline bool Electrical_DividerValid(float top,float bottom,float capacitance)
{
    return isfinite(top) && top>0 && isfinite(bottom) && bottom>0 &&
           isfinite(capacitance) && capacitance>=0;
}
static inline float Electrical_DividerVoltsPerCount(float vref,float top,float bottom)
{
    return vref/4095.0f*(top+bottom)/bottom;
}
static inline float Electrical_DividerTau(float top,float bottom,float capacitance)
{
    return top*bottom/(top+bottom)*capacitance;
}
static inline float Electrical_CurrentCapacity(float zero_v,float ref_v,float rail_counts,float shunt,float gain)
{
    const float headroom=fminf(zero_v,ref_v-zero_v)-ref_v*rail_counts/4095.0f;
    return headroom/(shunt*gain);
}
#endif
