#ifndef BENCH_PACKET_H
#define BENCH_PACKET_H
#include <stddef.h>
#include <stdint.h>

/* CRC-16/CCITT-FALSE, transmitted least-significant byte first. */
static inline size_t Bench_AppendCRC(uint8_t *data,size_t length,size_t capacity)
{
    if (!length || length>capacity || capacity-length<2u) return 0;
    uint16_t crc=0xffffu;
    for (size_t i=0; i<length; ++i) {
        crc^=(uint16_t)data[i]<<8;
        for (unsigned bit=0; bit<8; ++bit)
            crc=(uint16_t)((crc<<1)^((crc&0x8000u)?0x1021u:0u));
    }
    data[length++]=(uint8_t)crc;
    data[length++]=(uint8_t)(crc>>8);
    return length;
}
#endif
