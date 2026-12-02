#include "voltage_rotation.h"
#include <math.h>

RotationStatus VoltageRotation_Sample(VoltageRotationWindow *w, AlphaBeta_t v, uint32_t tick,
    uint32_t hz, unsigned poles, uint32_t min_ticks, uint32_t max_ticks,
    float minimum_v, float *step_rad, float *rpm)
{
    AlphaBeta_t prev=w->previous;
    uint32_t dt=tick-w->previous_tick;
    float threshold=minimum_v*minimum_v;
    bool valid=w->have_previous && hz && poles && dt && dt>=min_ticks && dt<=max_ticks &&
        prev.alpha*prev.alpha+prev.beta*prev.beta>threshold && v.alpha*v.alpha+v.beta*v.beta>threshold;
    w->previous=v;
    w->previous_tick=tick;
    w->have_previous=true;
    if(!valid){
        w->intervals=0; w->elapsed_ticks=0; w->angle_sum=0;
        *step_rad=0; *rpm=0;
        return ROTATION_INVALID;
    }
    *step_rad=atan2f(v.beta*prev.alpha-v.alpha*prev.beta,v.alpha*prev.alpha+v.beta*prev.beta);
    w->angle_sum+=*step_rad;
    w->elapsed_ticks+=dt;
    if(++w->intervals<4u)return ROTATION_PARTIAL;
    *rpm=w->angle_sum*(60.0f*hz/(6.28318530718f*poles))/(float)w->elapsed_ticks;
    w->intervals=0; w->elapsed_ticks=0; w->angle_sum=0;
    return ROTATION_READY;
}
