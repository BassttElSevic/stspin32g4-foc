#include "can_driver.h"
#include "fdcan.h"
#include <stddef.h>
static CanFrame_t frames[8];
static volatile uint8_t write_index,read_index;
static volatile uint32_t dropped;
PlatformStatus_t Can_Init(uint16_t receive_id_a,uint16_t receive_id_b)
{
    if (receive_id_a>0x7ffu || receive_id_b>0x7ffu || receive_id_a==receive_id_b ||
        hfdcan1.Init.StdFiltersNbr!=2u) return PLATFORM_BAD_CONFIG;
    write_index=read_index=0; dropped=0;
    FDCAN_FilterTypeDef filter={0};
    filter.IdType=FDCAN_STANDARD_ID; filter.FilterIndex=0;
    filter.FilterType=FDCAN_FILTER_MASK; filter.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1=receive_id_a; filter.FilterID2=0x7ffu;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1,&filter)!=HAL_OK) return PLATFORM_IO_ERROR;
    filter.FilterIndex=1; filter.FilterID1=receive_id_b;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1,&filter)!=HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1)!=HAL_OK ||
        HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0)!=HAL_OK) return PLATFORM_IO_ERROR;
    return PLATFORM_OK;
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can,uint32_t flags)
{
    if (can->Instance!=FDCAN1 || !(flags&FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) return;
    for (unsigned n=0;n<4 && HAL_FDCAN_GetRxFifoFillLevel(can,FDCAN_RX_FIFO0);n++) {
        FDCAN_RxHeaderTypeDef h; uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(can,FDCAN_RX_FIFO0,&h,data)!=HAL_OK) { ++dropped; break; }
        if (h.IdType!=FDCAN_STANDARD_ID || h.RxFrameType!=FDCAN_DATA_FRAME || h.FDFormat!=FDCAN_CLASSIC_CAN ||
            h.DataLength>FDCAN_DLC_BYTES_8) { ++dropped; continue; }
        uint8_t next=(uint8_t)((write_index+1u)&7u);
        if (next==read_index) { ++dropped; continue; }
        CanFrame_t *f=&frames[write_index]; f->standard_id=(uint16_t)h.Identifier;
        f->length=(uint8_t)h.DataLength; f->remote_frame=false;
        f->received_tick=Board_NowTicks();
        for (unsigned i=0;i<f->length;i++) f->data[i]=data[i];
        __DMB(); write_index=next;
    }
}
PlatformStatus_t Can_TryRead(CanFrame_t *out)
{
    if (!out) return PLATFORM_BAD_CONFIG;
    uint32_t key=Board_EnterCritical();
    if (read_index==write_index) { Board_ExitCritical(key); return PLATFORM_NO_DATA; }
    *out=frames[read_index]; read_index=(uint8_t)((read_index+1u)&7u);
    Board_ExitCritical(key); return PLATFORM_OK;
}
uint32_t Can_GetDroppedCount(void) { return dropped; }
PlatformStatus_t Can_TryWrite(const CanFrame_t *f)
{
    if (!f || f->standard_id>0x7ffu || f->length>8 || f->remote_frame) return PLATFORM_BAD_CONFIG;
    if (!HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1)) return PLATFORM_BUSY;
    FDCAN_TxHeaderTypeDef h={0}; h.Identifier=f->standard_id; h.IdType=FDCAN_STANDARD_ID;
    h.TxFrameType=FDCAN_DATA_FRAME; h.DataLength=f->length;
    h.ErrorStateIndicator=FDCAN_ESI_ACTIVE; h.BitRateSwitch=FDCAN_BRS_OFF; h.FDFormat=FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&h,f->data)==HAL_OK?PLATFORM_OK:PLATFORM_IO_ERROR;
}
