#ifndef RAMP_FEEDFORWARD_H
#define RAMP_FEEDFORWARD_H

/* Reference step in mechanical rad/s, period in s, plant gain in rad/s^2/A.
 * The caller supplies a positive period and plant gain, and a weight in [0,1]. */
static inline float RampFeedforward_Current(float reference_step, float dt_s,
                                            float input_gain, float weight)
{
    return weight * (reference_step / dt_s) / input_gain;
}
#endif
