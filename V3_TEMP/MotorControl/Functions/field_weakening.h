#ifndef FIELD_WEAKENING_H
#define FIELD_WEAKENING_H

#include "pi_controller.h"
#include "math_tool.h"

typedef struct {
    PIController_t regulator;
    float voltage_ratio;
    float filter_alpha;
    float filtered_request_v;
    bool have_voltage;
} FieldWeakening_t;

bool FieldWeakening_Init(FieldWeakening_t *state, float dt_s, float voltage_ratio,
                         float filter_s, float kp, float ki, float max_id_a);
float FieldWeakening_Step(FieldWeakening_t *state, DQ_t requested_v, float available_v);
void FieldWeakening_Reset(FieldWeakening_t *state);
DQ_t FieldWeakening_Mix(DQ_t reference_a, float reduction_a, float current_limit_a);

#endif
