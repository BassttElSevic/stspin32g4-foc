#pragma once
#include "math_tool.h"
enum { RHFI_DIRECTIONS = 16 };
typedef struct {
    float axis, pole_angle, inv_mean, first, second, low_h, high_h;
    bool valid;
} RotatingHfiSpectrum;
typedef struct {
    float angle, omega;
    unsigned votes, flips;
    bool initialized, polarized;
} RotatingHfiTrack;
/* Direction vector from +U toward +beta. Input and results use electrical radians.
 * Samples are directional inverse incremental inductances in 1/H. */
AlphaBeta_t RotatingHfi_Direction(unsigned index);
RotatingHfiSpectrum RotatingHfi_Analyze(const float response[RHFI_DIRECTIONS],const MathBackend_t *math);
/* Fresh independent sweeps only, midpoint timestamps separated by dt seconds.
 * Returns false if the candidate spectrum has no usable saliency. */
bool RotatingHfi_Update(RotatingHfiTrack *track,const RotatingHfiSpectrum *spectrum,
                        float dt,unsigned required_votes);
