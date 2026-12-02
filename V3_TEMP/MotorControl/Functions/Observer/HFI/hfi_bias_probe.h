#pragma once
#include "hfi_carrier.h"

/* One sample per complete four-aperture carrier. Currents are in A,
 * angle in electrical radians and differential gains in inverse henries. */
typedef struct {float id,iq,gd,gq,gdq;unsigned n;} HfiBiasBin;
typedef struct {
    HfiBiasBin bins[2][2][5];   /* pulse pair, sign, actual |Id| bin */
    HfiBiasBin trace[4][16];    /* four consecutive windows per point */
    Phasor neutral[5];
    float target,cs,sn,cs2,sn2;
    unsigned step;
} HfiBiasProbe;
typedef struct {float positive_a,negative_a,gd,gq,gdq,positive_q,negative_q,paired; } HfiBiasResult;
typedef struct {float q_weight,cross_weight,stator[4];} HfiBiasCalibration;
float HfiBias_Score(const HfiBiasProbe *p,const HfiBiasResult *a,const HfiBiasResult *b,
                    const HfiBiasCalibration *calibration);
void HfiBias_Reset(HfiBiasProbe *probe);
void HfiBias_SetAxis(HfiBiasProbe *probe,float angle,float bias_a);
bool HfiBias_Step(HfiBiasProbe *probe,HfiCarrierResult carrier,AlphaBeta_t mean,float *next_id);
/* At these boundaries the pair will receive no further samples. */
bool HfiBias_CompletedPair(const HfiBiasProbe *probe,unsigned *pair);
HfiBiasResult HfiBias_Solve(const HfiBiasProbe *probe,unsigned pair);
