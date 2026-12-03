#ifndef WINDING_BUS_DIAG_H
#define WINDING_BUS_DIAG_H
#ifdef M3508_WINDING
#include "adc_driver.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Bus-only acquisition. The foreground must exclude motor starts and reset
 * while active. The injected ADC callback also supplies frames in APP_FAULT. */
bool WindingBus_Begin(void);
bool WindingBus_Active(void);
void WindingBus_Frame(const AdcFrame_t *frame);
size_t WindingBus_Result(unsigned index, uint8_t *dst, size_t capacity);
#endif
#endif
