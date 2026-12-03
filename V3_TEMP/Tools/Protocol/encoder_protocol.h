#ifndef ENCODER_PROTOCOL_H
#define ENCODER_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

/* MT6701 SSI, 14-bit angle, four status bits and six-bit CRC. */
enum { ENCODER_SSI_ACTIVITY=1, ENCODER_SSI_CRC_OK=2, ENCODER_SSI_FIELD_OK=4 };
uint8_t Encoder_SSIFlags(const uint8_t frame[3],uint8_t seed);
bool Encoder_DecodeSSIWithSeed(const uint8_t frame[3],uint8_t seed,uint16_t *angle,uint8_t *status);
#endif
