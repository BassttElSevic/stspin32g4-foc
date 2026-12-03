#ifndef UART_DRIVER_H
#define UART_DRIVER_H
#include <stdbool.h>
#include <stdint.h>
#include "board.h"

PlatformStatus_t Uart_TryWrite(const uint8_t *data, uint16_t length);
#if defined(UART_JOG) || defined(COMMISSION_ADC) || defined(CURRENT_SWEEP) || defined(SIX_STEP_JOG)
/* Poll one byte. A completed !command\n is valid until the next poll. */
const char *Uart_ReadTestCommand(void);
#endif


#endif
