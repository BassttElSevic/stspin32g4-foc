#ifndef GATE_DRIVER_H
#define GATE_DRIVER_H
#include <stdbool.h>
#include <stdint.h>
#include "board.h"

typedef struct {
    uint8_t raw_status;
    bool ready;
    bool nfault_active;
    bool registers_verified;
    uint32_t sequence;
    uint32_t sample_tick;
    bool valid;
} GateStatus_t;

PlatformStatus_t Gate_BeginInit(void);
PlatformStatus_t Gate_Poll(uint32_t now_ms);
PlatformStatus_t Gate_ReadStatus(GateStatus_t *out);
bool Gate_StatusFreshAt(uint32_t now,uint32_t maximum_age);
PlatformStatus_t Gate_ClearFault(void);


#endif
