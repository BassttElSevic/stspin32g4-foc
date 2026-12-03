#include "encoder_protocol.h"
#include <stddef.h>
uint8_t Encoder_SSIFlags(const uint8_t frame[3],uint8_t seed)
{
    if (!frame) return 0;
    uint32_t word=((uint32_t)frame[0]<<16)|((uint32_t)frame[1]<<8)|frame[2];
    uint32_t data=word>>6;
    uint8_t crc=seed;
    for (int bit=17;bit>=0;--bit) {
        uint8_t feedback=(uint8_t)(((data>>bit)&1u)^((crc>>5)&1u));
        crc=(uint8_t)((crc<<1)&0x3fu);
        if (feedback) crc^=0x03u;
    }
    return (word!=0 && word!=0xffffffu ? ENCODER_SSI_ACTIVITY : 0) |
           (crc==(word&0x3fu) ? ENCODER_SSI_CRC_OK : 0) |
           ((data&0x0bu)==0 ? ENCODER_SSI_FIELD_OK : 0); /* Push-button bit is informational. */
}

bool Encoder_DecodeSSIWithSeed(const uint8_t frame[3],uint8_t seed,uint16_t *angle,uint8_t *status)
{
    if (!frame || !angle || !status) return false;
    uint8_t flags=Encoder_SSIFlags(frame,seed);
    *angle=(uint16_t)(((uint16_t)frame[0]<<6) | (frame[1]>>2));
    *status=(uint8_t)(((frame[1]<<2)|(frame[2]>>6))&15u);
    return (flags&(ENCODER_SSI_CRC_OK|ENCODER_SSI_FIELD_OK))==(ENCODER_SSI_CRC_OK|ENCODER_SSI_FIELD_OK);
}
