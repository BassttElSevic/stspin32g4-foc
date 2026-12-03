#ifndef AXIS_COAST_VOLTAGE_H
#define AXIS_COAST_VOLTAGE_H

#include "adc_driver.h"
#include <stddef.h>

void AxisCoast_Prepare(const BoardTiming_t *timing);
void AxisCoast_Sample(const AdcFrame_t *frame, uint32_t release_tick);
size_t AxisCoast_Record(unsigned packet, uint8_t *out, size_t capacity);

#endif
