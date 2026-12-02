#ifndef IDENTIFICATION_WINDOW_H
#define IDENTIFICATION_WINDOW_H
#include "motor_identification.h"
#include "math_tool.h"

enum { IDENTIFICATION_AC_PERIOD=23 };
typedef enum { ID_WINDOW_COLLECTING,ID_WINDOW_READY,ID_WINDOW_BAD_SAMPLE,ID_WINDOW_BAD_FIT } IdentificationWindowStatus;
typedef struct {
    uint32_t samples;
    IdentificationPlateau_t sum,first_half;
} IdentificationDcWindow;
typedef struct { IdentificationAcSum_t sum; IdentificationAcResult_t first; } IdentificationAcWindow;
/* Accumulate complete ordered PWM-slot sweeps. RAW is ADC counts, volts is U/V/W
 * in V, current is stationary alpha in A. READY returns full and first-half means. */
IdentificationWindowStatus Identification_DcSample(IdentificationDcWindow *w,uint32_t slots,uint32_t slot,
    const uint16_t raw[3],const float volts[3],float current,IdentificationPlateau_t *full);
/* Coherent voltage/current phasors at a 23-frame period. The held voltage ranks
 * are aligned to the current tick before Clarke projection; tick deltas wrap. */
IdentificationWindowStatus Identification_AcSample(IdentificationAcWindow *w,bool q,uint32_t frame,
    unsigned slots,float dt_s,uint32_t tick_hz,uint32_t rank_ticks,int32_t voltage_delay,
    const MathBackend_t *math,AlphaBeta_t amps,const float volts[3],float tau_s,float lsb_v,
    IdentificationAcResult_t *pair_mean);
typedef struct {
    CoastHalfWave_t lines[3];
    uint8_t first_line;
    float first_flux,first_rpm;
} IdentificationCoastWindow;
/* Examine unpowered terminal voltages. A pair of consistent half waves from
 * different lines at decreasing speed publishes flux in Wb and both RPMs. */
bool Identification_CoastFluxSample(IdentificationCoastWindow *w,const float volts[3],
    const uint16_t raw[3],uint32_t tick,float bus,float peak_a,uint32_t hz,unsigned poles,
    float max_rad_s,float lsb_v,float tau_s,float *result_flux,float *high_rpm,float *low_rpm);
void Identification_AcReference(uint32_t frame,float *cosine,float *sine);
#endif
