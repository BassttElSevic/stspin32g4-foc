#pragma once
#include "motor_modules.h"
MotorStatus_t MotorRegistry_Resolve(const MotorSelectionConfig_t *selection,const MotorControlConfig_t *config,
                                    ResolvedMotorModules_t *out);
/* Legacy CAN mode IDs map to selections at the application boundary. */
bool MotorRegistry_FromWire(MotorAngleSource_t source, MotorSelectionConfig_t *selection);
