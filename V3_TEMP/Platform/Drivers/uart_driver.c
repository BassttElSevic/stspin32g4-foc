#include "uart_driver.h"
#include "usart.h"
#include <string.h>
static uint8_t tx[64];
static volatile bool busy,failed;
PlatformStatus_t Uart_TryWrite(const uint8_t *data,uint16_t length)
{
    if (!data || !length || length>sizeof(tx)) return PLATFORM_BAD_CONFIG;
    if (failed) return PLATFORM_IO_ERROR;
    if (busy) return PLATFORM_BUSY;
    busy=true; memcpy(tx,data,length);
    if (HAL_UART_Transmit_DMA(&huart1,tx,length)!=HAL_OK) { busy=false; return PLATFORM_IO_ERROR; }
    return PLATFORM_OK;
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{ if (uart->Instance==USART1) busy=false; }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{ if (uart->Instance==USART1) failed=true; }
