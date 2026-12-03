#ifdef M3508_AXIS_PROBE
#include "axis_coast_voltage.h"
#include "axis_placement.h"
#include "winding_measurement.h"
#include <string.h>

enum { BIN_US=2000, BINS=AXIS_PLACEMENT_COAST_MS*1000/BIN_US, PER_PACKET=3,
       PACKETS=(BINS+PER_PACKET-1)/PER_PACKET, ROW_BYTES=18 };
_Static_assert(PACKETS<=99 && 8+PER_PACKET*ROW_BYTES+2<=64, "SWD packet bounds");

typedef struct {
    uint32_t sum[3], first_offset, last_offset;
    uint16_t minimum[3];
    uint8_t count, rails;
} CoastBin;

static CoastBin bins[BINS];
static uint32_t frames, bin_ticks;
static const BoardTiming_t *clock_config;

void AxisCoast_Prepare(const BoardTiming_t *timing)
{
    clock_config=timing;
    bin_ticks=timing->tick_hz/(1000000u/BIN_US);
    frames=0;
    memset(bins,0,sizeof(bins));
}

void AxisCoast_Sample(const AdcFrame_t *frame, uint32_t release_tick)
{
    uint16_t phase[3];
    uint32_t center;
    if (!bin_ticks || !WindingVoltage_PeekCoast(frame,phase,&center)) return;
    /* Moving bank is one frame old. Admit only complete U/W and V apertures
       after gate disable and before the end of the physical coast interval. */
    uint32_t elapsed=center-release_tick;
    uint32_t rank=clock_config->terminal_rank_ticks;
    uint32_t first_to_center=rank/3u;
    if (elapsed<first_to_center || elapsed>=BINS*bin_ticks-(rank-first_to_center)) return;
    unsigned index=elapsed/bin_ticks;
    CoastBin *b=&bins[index];
    if (b->count==UINT8_MAX) return;
    uint32_t offset=elapsed-index*bin_ticks;
    if (!b->count) {
        memcpy(b->minimum,phase,sizeof(phase));
        b->first_offset=offset;
    }
    b->last_offset=offset;
    for (unsigned i=0;i<3;++i) {
        b->sum[i]+=phase[i];
        if (phase[i]<b->minimum[i]) b->minimum[i]=phase[i];
        if (phase[i]<=5u) b->rails|=(uint8_t)(1u<<i);
        if (phase[i]>=4091u) b->rails|=(uint8_t)(8u<<i);
    }
    ++b->count;
    ++frames;
}

size_t AxisCoast_Record(unsigned packet, uint8_t *out, size_t capacity)
{
    if (!clock_config || !out || packet>PACKETS) return 0;
    if (!packet) {
        if (capacity<28u) return 0;
        const uint8_t head[8]={'Q','C','H','1',1,PER_PACKET,BINS,PACKETS};
        const uint16_t lengths[2]={BIN_US,AXIS_PLACEMENT_COAST_MS};
        const uint32_t counts[2]={frames,clock_config->tick_hz};
        const float scales[2]={clock_config->terminal_volts_per_count,
                               clock_config->terminal_rank_ticks*(1000000.0f/clock_config->tick_hz)};
        memcpy(out,head,8);
        memcpy(out+8,lengths,4);
        memcpy(out+12,counts,8);
        memcpy(out+20,scales,8);
        return 28;
    }
    unsigned first=(packet-1u)*PER_PACKET;
    unsigned rows=BINS-first < PER_PACKET ? BINS-first : PER_PACKET;
    if (capacity<8u+rows*ROW_BYTES) return 0;
    const uint8_t head[8]={'Q','C','B','1',1,(uint8_t)packet,(uint8_t)first,(uint8_t)rows};
    memcpy(out,head,8);
    for (unsigned i=0;i<rows;++i) {
        const CoastBin *b=&bins[first+i];
        uint8_t *p=out+8u+i*ROW_BYTES;
        p[0]=b->count;
        p[1]=b->rails;
        uint16_t means[3];
        for (unsigned k=0;k<3;++k)
            means[k]=b->count ? (uint16_t)((16u*b->sum[k]+b->count/2u)/b->count) : 0u;
        uint16_t offsets[2]={
            (uint16_t)((uint64_t)b->first_offset*1000000u/clock_config->tick_hz),
            (uint16_t)((uint64_t)b->last_offset*1000000u/clock_config->tick_hz)};
        memcpy(p+2,means,6);
        memcpy(p+8,b->minimum,6);
        memcpy(p+14,offsets,4);
    }
    return 8u+rows*ROW_BYTES;
}
#endif
