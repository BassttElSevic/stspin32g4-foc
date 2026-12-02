#ifndef OBSERVER_QUALITY_H
#define OBSERVER_QUALITY_H
#include "protection.h"
bool ObserverQuality_Expired(float age_s,const ProtectionConfig_t *config);
void ObserverQuality_Reset(ProtectionContext_t *context);
ObserverStatus_t ObserverQuality_Check(ProtectionContext_t *context,
    bool step_ok, float flux_wb, float speed_rad_s, float nominal_flux_wb,
    float baseline_rad_s, int direction, float dt_s, const ProtectionConfig_t *config,
    ObserverSpeedWindow_t speed_window);
#endif
