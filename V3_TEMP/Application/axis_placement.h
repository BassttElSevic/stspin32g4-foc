#ifndef AXIS_PLACEMENT_H
#define AXIS_PLACEMENT_H

#include "current_sweep.h"

#define AXIS_PLACEMENT_COAST_MS 400u
int AxisPlacement_CommandIndex(const char *command);
bool AxisPlacement_Begin(unsigned index, bool swept, float dt);
float AxisPlacement_Allowance(void);
SweepStep_t AxisPlacement_Step(PhaseCurrent_t current, const AdcFrame_t *frame, PwmCommand_t *out);
size_t AxisPlacement_Record(uint8_t *out, size_t capacity);

#endif
