#ifndef TOOLS_SPEED_ESO_H
#define TOOLS_SPEED_ESO_H
#include <stdbool.h>

/* First-order plant: y_dot = input_gain * u + disturbance.
 * Use consistent units for y and u. Disturbance is measured in y units/s. */
typedef struct {
    float bandwidth_hz, input_gain;
    float estimate, disturbance;
    bool valid;
} ESO_t;

bool ESO_Init(ESO_t *eso, float bandwidth_hz, float input_gain);
void ESO_Reset(ESO_t *eso);
/* Call once per measurement with the applied input and elapsed seconds.
 * Invalid data invalidates the estimate. The next valid sample seeds y. */
bool ESO_Update(ESO_t *eso, float measurement, float applied_input, float dt_s);
/* Use after a successful update. MatchOutput seeds the disturbance estimate
 * so that the first LADRC output equals the previously applied input. */
void LADRC_MatchOutput(ESO_t *eso, float reference, float bandwidth_hz, float applied_input);
float LADRC_Output(const ESO_t *eso, float reference, float bandwidth_hz);
#endif
