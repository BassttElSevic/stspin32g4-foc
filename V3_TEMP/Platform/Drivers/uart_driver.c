#include "uart_driver.h"
#include "usart.h"
#include <string.h>
static uint8_t tx[64];
static volatile bool busy,failed;
#if defined(UART_JOG) || defined(COMMISSION_ADC) || defined(CURRENT_SWEEP) || defined(SIX_STEP_JOG)
static int read_test_byte(void)
{
    uint32_t status=USART1->ISR;
    if (status & (USART_ISR_ORE|USART_ISR_FE|USART_ISR_NE)) {
        USART1->ICR=USART_ICR_ORECF|USART_ICR_FECF|USART_ICR_NECF;
        USART1->RQR=USART_RQR_RXFRQ;
        return -2;
    }
    if (!(status & USART_ISR_RXNE_RXFNE)) return -1;
    return (int)(USART1->RDR & 0xffu);
}

const char *Uart_ReadTestCommand(void)
{
    static char line[5];
    static unsigned length;
    static bool collecting;
    int byte=read_test_byte();
    if (byte=='!') {
        length=0;
        collecting=true;
    } else if (byte=='\n' && collecting) {
        collecting=false;
        line[length]='\0';
        return line;
    } else if (byte!=-1 && collecting) {
        if (byte<'A' && byte!='?' && (byte<'0' || byte>'9')) collecting=false;
        else if (byte>'Z' || length>=sizeof(line)-1u) collecting=false;
        else line[length++]=(char)byte;
    }
    return NULL;
}
#endif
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
