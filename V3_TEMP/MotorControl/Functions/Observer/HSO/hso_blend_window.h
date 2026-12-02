#ifndef HSO_BLEND_WINDOW_H
#define HSO_BLEND_WINDOW_H
#include "observer_quality.h"
#include <math.h>

typedef struct {
    ObserverSpeedWindow_t speed_window;
    float blend_margin_rad_s;
    float blend_hold_s;
} HsoHandoffConfig_t;

static inline bool HsoHandoff_ConfigValid(const HsoHandoffConfig_t *c,float loss_s)
{
    return isfinite(c->speed_window.absolute_rad_s+c->blend_margin_rad_s) &&
           c->speed_window.absolute_rad_s>=0.0f && c->blend_margin_rad_s>=0.0f &&
           isfinite(c->speed_window.relative) && c->speed_window.relative>=0.0f &&
           isfinite(c->blend_hold_s) && c->blend_hold_s>=0.0f && c->blend_hold_s<=loss_s;
}

/* Hold the last reference during a brief, speed-only excursion. Speeds are
 * mechanical rad/s. This check leaves the live qualification state untouched. */
static inline bool HsoBlend_MayCoast(ObserverStatus_t verdict,float invalid_s,bool step_ok,
    float flux,float speed,float nominal,float base,int direction,float dt,
    const ProtectionConfig_t *limits,const HsoHandoffConfig_t *handoff)
{
    if(verdict!=OBS_HOLD || !step_ok || !(invalid_s<=handoff->blend_hold_s))return false;
    ObserverSpeedWindow_t window=handoff->speed_window;
    window.absolute_rad_s+=handoff->blend_margin_rad_s;
    ProtectionContext_t probe={0};
    return ObserverQuality_Check(&probe,step_ok,flux,speed,nominal,base,direction,dt,limits,window)==OBS_VALID;
}
#endif
