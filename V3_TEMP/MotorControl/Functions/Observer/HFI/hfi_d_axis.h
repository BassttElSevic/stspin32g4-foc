#pragma once
#include "math_tool.h"

/* Both pulse increments are in the stationary frame, amperes, aligned to the
 * actual positive and negative carrier intervals. axis is their unit vector. */
DQ_t HfiDAxis_Response(AlphaBeta_t positive, AlphaBeta_t negative, AlphaBeta_t axis);
typedef struct {
    float angle, omega;
    float pair_angle, contrast_a, cross_a;
    DQ_t diagonal;
    bool has_diagonal;
} HfiDAxisTrack;

/* A four-aperture boxcar rejects the carrier and its sampled harmonics.
 * Call once for every consecutive aperture, first_slot marks its first tap. */
void HfiDAxis_Accumulate(PhaseCurrent_t *sum, PhaseCurrent_t sample, bool first_slot);
PhaseCurrent_t HfiDAxis_Average(PhaseCurrent_t sum);

/* Alternating +45/-45 degree probes share one reference for both diagonals.
 * contrast_a is signed V*dt*(1/Ld-1/Lq) measured in that frame.
 * time_s is one complete four-aperture carrier cycle, radians are electrical. */
AlphaBeta_t HfiDAxis_NextProbe(HfiDAxisTrack *track, bool positive_diagonal);
void HfiDAxis_TrackPair(HfiDAxisTrack *track, DQ_t response, bool positive_diagonal,
                        float time_s, float bandwidth_rad_s);
