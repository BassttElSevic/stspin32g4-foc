#include "observer_quality.h"
#include <math.h>
bool ObserverQuality_Expired(float age_s,const ProtectionConfig_t *config)
{
    return !(age_s<config->loss_s);
}

void ObserverQuality_Reset(ProtectionContext_t *p)
{
    *p=(ProtectionContext_t){0};
}

ObserverStatus_t ObserverQuality_Check(ProtectionContext_t *p,bool step_ok,
    float flux,float speed,float nominal,float baseline,int direction,float dt,
    const ProtectionConfig_t *c,ObserverSpeedWindow_t speed_window)
{
    if (!p || !c || !(dt>0.0f) || !isfinite(dt)) return OBS_LOST;
    bool valid=step_ok && nominal>0.0f && isfinite(nominal) && isfinite(flux) &&
        fabsf(flux-nominal)<=nominal*c->flux_relative_tolerance &&
        isfinite(baseline) && isfinite(speed) && (direction==1 || direction==-1) &&
        direction*speed>=0.0f &&
        fabsf(speed-baseline)<=speed_window.absolute_rad_s+speed_window.relative*fabsf(baseline);
    if (valid) {
        p->invalid_s=0.0f;
        p->last_valid_speed_rad_s=speed;
        p->have_valid_speed=true;
        return OBS_VALID;
    }
    p->invalid_s+=dt;
    return ObserverQuality_Expired(p->invalid_s,c)?OBS_LOST:OBS_HOLD;
}
