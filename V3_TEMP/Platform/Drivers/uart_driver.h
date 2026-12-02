#ifndef UART_DRIVER_H
#define UART_DRIVER_H
#include <stdbool.h>
#include <stdint.h>
#include "board.h"

PlatformStatus_t Uart_TryWrite(const uint8_t *data, uint16_t length);


#endif
