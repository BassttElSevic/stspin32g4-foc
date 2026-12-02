#include "hfi_d_axis.h"
#include <math.h>

DQ_t HfiDAxis_Response(AlphaBeta_t positive, AlphaBeta_t negative, AlphaBeta_t axis)
{
    AlphaBeta_t diff = {(positive.alpha-negative.alpha)*0.5f,
                        (positive.beta-negative.beta)*0.5f};
    return Math_Park(diff, axis.beta, axis.alpha);
}

void HfiDAxis_Accumulate(PhaseCurrent_t *sum, PhaseCurrent_t sample, bool first_slot)
{
    if (first_slot) *sum = (PhaseCurrent_t){0};
    sum->ia += sample.ia;
    sum->ib += sample.ib;
    sum->ic += sample.ic;
}

PhaseCurrent_t HfiDAxis_Average(PhaseCurrent_t sum)
{
    return (PhaseCurrent_t){sum.ia*0.25f, sum.ib*0.25f, sum.ic*0.25f};
}

AlphaBeta_t HfiDAxis_NextProbe(HfiDAxisTrack *track, bool positive_diagonal)
{
    if (positive_diagonal) track->pair_angle = track->angle;
    float theta = track->pair_angle + (positive_diagonal ? 0.7853981634f : -0.7853981634f);
    AlphaBeta_t axis;
    Math_FastSinCos(theta, &axis.beta, &axis.alpha);
    return axis;
}

void HfiDAxis_TrackPair(HfiDAxisTrack *track, DQ_t response, bool positive_diagonal,
                        float time_s, float bandwidth_rad_s)
{
    track->angle = Math_WrapNearbyRadians(track->angle + time_s*track->omega);
    if (positive_diagonal) {
        track->diagonal = response;
        track->has_diagonal = true;
        return;
    }
    if (!track->has_diagonal) return;
    track->has_diagonal = false;
    float duration = 2.0f*time_s;
    float smoothing = duration/(0.004f+duration);
    float common = 0.5f*(track->diagonal.d+response.d);
    float x = response.q-track->diagonal.q;
    float y = track->diagonal.d-response.d;
    /* Signed tensor contrast in the predicted rotor frame. The symmetric
     * diagonal pair cancels the isotropic carrier response in both terms. */
    track->contrast_a += smoothing*(x-track->contrast_a);
    track->cross_a += smoothing*(y-track->cross_a);
    if (fabsf(track->contrast_a) < fmaxf(0.025f, 0.035f*fabsf(common))) return;
    float error = 0.5f*atanf(track->cross_a/track->contrast_a);
    error -= Math_SignedArc(track->angle-track->pair_angle)*0.5f;
    track->omega += duration*bandwidth_rad_s*bandwidth_rad_s*error;
    track->angle = Math_WrapNearbyRadians(track->angle+duration*1.41421356f*bandwidth_rad_s*error);
}
