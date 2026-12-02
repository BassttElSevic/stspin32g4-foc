#ifndef CAN_DRIVER_H
#define CAN_DRIVER_H
#include <stdbool.h>
#include <stdint.h>
#include "board.h"

#include "can_frame.h"

PlatformStatus_t Can_TryRead(CanFrame_t *out);
/* Configure two exact standard receive IDs; protocol/address mapping is owned
 * by Application. Requires two standard-filter slots in the generated config. */
PlatformStatus_t Can_Init(uint16_t receive_id_a,uint16_t receive_id_b);
uint32_t Can_GetDroppedCount(void);
PlatformStatus_t Can_TryWrite(const CanFrame_t *frame);

#endif
