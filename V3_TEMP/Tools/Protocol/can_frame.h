#ifndef CAN_FRAME_H
#define CAN_FRAME_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t standard_id;
    uint8_t length;
    uint8_t data[8];
    bool remote_frame;
    uint32_t received_tick;          /* Platform monotonic ticks, IRQ receipt time. */
} CanFrame_t;
#endif
