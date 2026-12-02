#include "ladrc_speed.h"
#include <math.h>

static const float two_pi = 6.28318530718f;

bool ESO_Init(ESO_t *eso, float bandwidth_hz, float input_gain)
{
    if (!eso || !isfinite(bandwidth_hz) || bandwidth_hz <= 0.0f ||
        !isfinite(input_gain) || input_gain == 0.0f) return false;
    *eso = (ESO_t){.bandwidth_hz = bandwidth_hz, .input_gain = input_gain};
    return true;
}

void ESO_Reset(ESO_t *eso)
{
    eso->valid = false;
}

bool ESO_Update(ESO_t *eso, float measurement, float applied_input, float dt_s)
{
    const float omega = two_pi * eso->bandwidth_hz;
    if (!isfinite(measurement) || !isfinite(applied_input) || !(dt_s > 0.0f && omega * dt_s < 2.0f)) {
        ESO_Reset(eso);
        return false;
    }
    if (!eso->valid) {
        eso->estimate = measurement;
        eso->disturbance = 0.0f;
        eso->valid = true;
        return true;
    }
    const float error = measurement - eso->estimate;
    eso->estimate += dt_s * (eso->input_gain * applied_input + eso->disturbance + 2.0f * omega * error);
    eso->disturbance += dt_s * omega * omega * error;
    eso->valid = isfinite(eso->estimate) && isfinite(eso->disturbance);
    return eso->valid;
}

void LADRC_MatchOutput(ESO_t *eso, float reference, float bandwidth_hz, float applied_input)
{
    eso->disturbance = two_pi * bandwidth_hz * (reference - eso->estimate)
                       - eso->input_gain * applied_input;
}

float LADRC_Output(const ESO_t *eso, float reference, float bandwidth_hz)
{
    if (!eso->valid) return NAN;
    const float target_rate = two_pi * bandwidth_hz * (reference - eso->estimate);
    return (target_rate - eso->disturbance) / eso->input_gain;
}
