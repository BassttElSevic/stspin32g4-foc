#ifndef MOTOR_IDENTIFICATION_H
#define MOTOR_IDENTIFICATION_H
#include <stdbool.h>
#include <stdint.h>

/* Per-phase SI quantities with amplitude-invariant Clarke transform. */
enum { IDENTIFICATION_RS_POINTS=3 };
typedef struct { float current_a, voltage_v; } IdentificationPlateau_t;
/* Fit V = offset + R*I for three stationary, ascending current plateaus. */
bool Identification_Resistance(const IdentificationPlateau_t points[IDENTIFICATION_RS_POINTS],
                               float minimum_step_a, float *resistance_ohm);

/* Compare the two half-windows with the full DC fit. Returns phase ohms. */
bool Identification_ResistanceBlocks(const IdentificationPlateau_t full[IDENTIFICATION_RS_POINTS],
    const IdentificationPlateau_t first[IDENTIFICATION_RS_POINTS],float min_step_a,
    float voltage_lsb_v,float *rs_ohm);

typedef struct { float ic,is,vc,vs; } IdentificationAcSum_t;
typedef struct { float current_a, voltage_v, resistance_ohm, inductance_h; } IdentificationAcResult_t;
/* Same-frequency I and V projections over one complete block. Undo the
 * terminal RC response and obtain R+j*w*L from the complex voltage/current ratio. */
bool Identification_AcImpedance(IdentificationAcSum_t sum,unsigned count,float omega,
                                float terminal_tau_s,IdentificationAcResult_t *out);

/* Between successive zero crossings of a sinusoidal line EMF, the signed
 * voltage integral is +/-2*sqrt(3)*phase flux, including during coast-down. */
typedef struct {
    uint32_t last_tick, candidate_tick, boundary_tick;
    float last_v, integral, candidate_integral, boundary_integral, peak;
    int side,candidate_direction;
    bool initialized,have_boundary;
} CoastHalfWave_t;
bool Identification_CoastHalf(CoastHalfWave_t *s,float line_v,uint32_t tick,
    uint32_t tick_hz,float min_peak,float *flux_wb,float *half_seconds);
#endif
