#include "phase_pll.h"
#include "math_tool.h"
float Pll_UpdateSpeed(float *integral,float phase_error,float bandwidth,float dt,float proportional_factor,float bound)
{
    *integral=Math_Clamp(*integral+bandwidth*bandwidth*dt*phase_error,-bound,bound);
    return Math_Clamp(*integral+proportional_factor*bandwidth*phase_error,-bound,bound);
}
