#ifndef ENCODER_PROTOCOL_H
#define ENCODER_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

/* MT6701 SSI, 14-bit angle, four status bits and six-bit CRC. */
bool Encoder_DecodeSSIWithSeed(const uint8_t frame[3],uint8_t seed,uint16_t *angle,uint8_t *status);
#endif
