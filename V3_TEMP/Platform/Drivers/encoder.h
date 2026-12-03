#ifndef ENCODER_H
#define ENCODER_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "board.h"

typedef struct {
    uint16_t count;
    uint16_t counts_per_turn;         /* 本板 16384 */
    uint32_t sequence;
    uint32_t sample_tick;
    uint32_t done_tick;
    uint32_t status_bits;            /* 已解码的器件状态，不能无依据填零表示正常 */
    bool valid;
    bool timestamp_valid;
} EncoderSample_t;

PlatformStatus_t Encoder_Init(void);
PlatformStatus_t Encoder_RequestRotor(uint32_t request_tick);
PlatformStatus_t Encoder_ReadRotor(EncoderSample_t *out);
void Encoder_PollAux(uint32_t now_ms);
PlatformStatus_t Encoder_ReadAux(EncoderSample_t *out);
void Encoder_Stop(void);
bool Encoder_DecodeSSI(const uint8_t frame[3], uint16_t *angle, uint8_t *status);
#ifdef M3508_AXIS_PROBE
/* Only the idle foreground calls this synchronous SPI read with the bridge off. */
size_t Encoder_ProbeRecord(uint8_t *out,size_t capacity);
#endif

#endif
