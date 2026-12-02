#ifndef FILTER_MATH_H
#define FILTER_MATH_H

static inline float Filter_NotchStep(float x,float b0,float b1,float a2,float *z1,float *z2)
{
    float y=b0*x+*z1;
    *z1=b1*(x-y)+*z2;
    *z2=b0*x-a2*y;
    return y;
}
#endif
