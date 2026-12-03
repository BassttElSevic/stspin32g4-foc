#ifndef COMMISSION_PADS_H
#define COMMISSION_PADS_H

#ifdef COMMISSION_ADC
#include <stdbool.h>
#include <stdint.h>

/* After ADC calibration, before the PWM timebase or ADC stream starts.
 * Returns PA1, PA3, internal OPAMP1 output and OPAMP1 output via PA2. */
bool Commission_ReadWPads(uint16_t result[4]);
#endif

#endif
