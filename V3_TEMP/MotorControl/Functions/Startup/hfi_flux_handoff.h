#pragma once
#include "hso_observer.h"
/* Direction and magnitude evidence from carrier-balanced terminal voltage. */
typedef struct {
    AlphaBeta_t prior_i, emf;
    unsigned streak;
    bool accepted;
} CarrierFluxEvidence_t;
bool CarrierFlux_Qualify(CarrierFluxEvidence_t *s,const HsoConfig_t *cfg,const HsoInput_t *in,
                         const HsoResult_t *h,unsigned gap,float min_speed,float min_emf,unsigned count);
void CarrierFlux_ResetTrace(void);
