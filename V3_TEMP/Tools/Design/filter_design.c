#include "filter_design.h"

NotchCoefficients_t Filter_DesignNotch(float dt,float frequency_hz,float bandwidth_hz)
{
    const float w=6.28318530718f*frequency_hz*dt;
    const float a=sinf(w)*bandwidth_hz/(2.0f*frequency_hz);
    const float b0=1.0f/(1.0f+a);
    return (NotchCoefficients_t){b0,-2.0f*cosf(w)*b0,(1.0f-a)*b0};
}
