#ifndef DQ_PI_TUNER_H
#define DQ_PI_TUNER_H
#include "pi_controller.h"
/* Select a design bandwidth with at least ten current samples per cycle.
 * Invalid frequency or period returns zero. Explicit bench tuning stays strict. */
float DQPI_ChooseBandwidth(float requested_hz,float period_s);
/* Stopped drive. Phase SI model and current-loop period in seconds.
 * On failure both outputs retain their former values. */
bool DQPI_Tune(float rs_ohm, float ld_h, float lq_h, float bandwidth_hz,
               float period_s, float voltage_limit_v, PIConfig_t *d, PIConfig_t *q);
/* Add measured command-to-current resistance beyond winding Rs. Kp and the
 * actual motor model are preserved. Both PI outputs are committed together. */
bool DQPI_ApplyIncrementalResistance(float bandwidth_hz, float delta_d_ohm, float delta_q_ohm,
                                     PIConfig_t *d, PIConfig_t *q);
#endif
