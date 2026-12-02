#include "field_weakening.h"
#include <math.h>

bool FieldWeakening_Init(FieldWeakening_t *state, float dt_s, float voltage_ratio,
                         float filter_s, float kp, float ki, float max_id_a)
{
    if (!state || !(voltage_ratio > 0.0f && voltage_ratio < 1.0f) ||
        !(isfinite(filter_s) && filter_s > 0.0f)) return false;
    const PIConfig_t config = {
        .kp = kp, .ki_per_s = ki, .dt_s = dt_s,
        .output_min = 0.0f, .output_max = max_id_a
    };
    if (!PI_Init(&state->regulator, &config)) return false;
    state->voltage_ratio = voltage_ratio;
    state->filter_alpha = dt_s / (dt_s + filter_s);
    FieldWeakening_Reset(state);
    return true;
}

float FieldWeakening_Step(FieldWeakening_t *state, DQ_t requested_v, float available_v)
{
    const float magnitude = hypotf(requested_v.d, requested_v.q);
    if (!(available_v > 0.0f) || !isfinite(available_v) || !isfinite(magnitude)) return NAN;

    if (!state->have_voltage) {
        state->filtered_request_v = magnitude;
        state->have_voltage = true;
    } else {
        state->filtered_request_v += state->filter_alpha * (magnitude - state->filtered_request_v);
    }
    return PI_Update(&state->regulator, state->filtered_request_v - state->voltage_ratio * available_v);
}

void FieldWeakening_Reset(FieldWeakening_t *state)
{
    PI_Reset(&state->regulator, 0.0f);
    state->filtered_request_v = 0.0f;
    state->have_voltage = false;
}

DQ_t FieldWeakening_Mix(DQ_t reference_a, float reduction_a, float current_limit_a)
{
    if (reduction_a <= 0.0f) return reference_a;
    reference_a.d = Math_Clamp(reference_a.d - reduction_a, -current_limit_a, current_limit_a);
    const float q_max = sqrtf(fmaxf(0.0f, current_limit_a * current_limit_a - reference_a.d * reference_a.d));
    reference_a.q = Math_Clamp(reference_a.q, -q_max, q_max);
    return reference_a;
}
