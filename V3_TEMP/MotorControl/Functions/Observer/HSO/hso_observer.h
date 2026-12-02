#ifndef HSO_OBSERVER_H
#define HSO_OBSERVER_H
#include "math_tool.h"

typedef struct {
    float resistance_ohm, inductance_h, phase_flux_wb;
    float maximum_current_a, maximum_voltage_v, maximum_electrical_speed_rad_s;
    float dt_s, terminal_tau_s, speed_lp_hz;
    uint32_t tick_hz;
} HsoConfig_t;
typedef struct {
    AlphaBeta_t current_a, voltage_v;           /* Paired at voltage_tick. */
    float model_omega_e;                        /* Signed electrical rad/s. */
    uint32_t voltage_tick;
} TerminalInput_t;
typedef TerminalInput_t HsoInput_t;
typedef struct {
    float angle_rad, speed_rad_s, flux_wb;
    uint32_t measurement_tick;
    bool valid;
} HsoResult_t;

/* One hardware drive; all calls are serialized in PendSV. */
bool HsoObserver_Init(const HsoConfig_t *config);
/* Seed the electrical angle in radians at the next HSO input's sample time. */
void HsoObserver_SeedAngle(float electrical_angle_rad);
void HsoObserver_Stop(void);
bool HsoObserver_Step(const HsoInput_t *input,HsoResult_t *out);
/* Characterize the stationary terminal-voltage error, in volts. */
void HsoObserver_AlignmentSample(AlphaBeta_t voltage,AlphaBeta_t current);
bool HsoObserver_AlignmentReady(void);
/* Called on a settled rotating I/f plateau. Two agreeing periods qualify the correction. */
bool HsoObserver_PlateauSample(const HsoInput_t *input);
#endif
