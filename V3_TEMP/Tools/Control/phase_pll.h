#ifndef PHASE_PLL_H
#define PHASE_PLL_H
/* One sampled PI phase correction. All speeds are electrical rad/s, dt is seconds.
 * Caller owns the integrator (seed in rad/s) and its phase detector. */
float Pll_UpdateSpeed(float *integral,float phase_error,float bandwidth,float dt,float proportional_factor,float speed_bound);
#endif
