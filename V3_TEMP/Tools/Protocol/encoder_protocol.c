#include "encoder_protocol.h"
#include <stddef.h>
bool Encoder_DecodeSSIWithSeed(const uint8_t frame[3],uint8_t seed,uint16_t *angle,uint8_t *status)
{
    if (!frame || !angle || !status) return false;
    uint32_t word=((uint32_t)frame[0]<<16)|((uint32_t)frame[1]<<8)|frame[2];
    uint32_t data=word>>6;
    uint8_t crc=seed;
    for (int bit=17;bit>=0;--bit) {
        uint8_t feedback=(uint8_t)(((data>>bit)&1u)^((crc>>5)&1u));
        crc=(uint8_t)((crc<<1)&0x3fu);
        if (feedback) crc^=0x03u;
    }
    *angle=(uint16_t)(word>>10); *status=(uint8_t)((word>>6)&15u);
    return crc==(word&0x3fu) && ((*status&0x0bu)==0); /* Push-button bit is informational. */
}
