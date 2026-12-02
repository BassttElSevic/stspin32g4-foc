#ifndef BANDWIDTH_FIT_H
#define BANDWIDTH_FIT_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    uint32_t count,clipped,first_tick,last_tick;
    float ref_s,ref_c,id_s,id_c,iq_s,iq_c,ud_s,ud_c,uq_s,uq_c;
} BandwidthBin;
typedef struct {float d_ohm,q_ohm;} BandwidthFit_t;
/* Paired synchronous sweep bins. Timestamps/guard are timer ticks; dt is seconds.
 * Caller provides two work arrays of length entries. Out is written on success. */
bool Bandwidth_Fit(const unsigned *tones,unsigned length,const volatile BandwidthBin *db,const volatile BandwidthBin *qb,unsigned block_size,uint32_t period,uint32_t guard,float seconds_per_tick,float dt,const uint32_t delay_ticks[2],float rs,float *resistance_d,float *resistance_q,BandwidthFit_t *out);
bool Bandwidth_Verify(const unsigned *tones,unsigned length,const volatile BandwidthBin *db,const volatile BandwidthBin *qb,unsigned block_size,uint32_t period,uint32_t guard,unsigned design_hz);
#endif
