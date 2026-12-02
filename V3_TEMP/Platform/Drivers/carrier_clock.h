#ifndef CARRIER_CLOCK_H
#define CARRIER_CLOCK_H
#include "board.h"
#if (defined(REVERSAL_BENCH) && BOARD_CREST_UPDATE) || defined(CURRENT_BANDWIDTH_TEST)
#define CARRIER_FAILURE_TRACE 1
#endif
typedef struct {
    uint32_t sample_tick,sequence;
#ifdef CARRIER_FAILURE_TRACE
    uint32_t reason,master_ticks,slave_ticks,lag_ticks;
#endif
} CarrierEpoch_t;
#ifdef CARRIER_FAILURE_TRACE
void CarrierClock_RecordFailure(const CarrierEpoch_t *event);
#endif
void CarrierClock_Reset(void);
void CarrierClock_EnableSampling(bool enabled);
void CarrierClock_StopExpectingCommit(void);
void CarrierClock_RecordCommit(void);
bool CarrierClock_Committed(void);
bool CarrierClock_Valid(void);
uint32_t CarrierClock_Origin(void);
uint32_t CarrierClock_Sequence(void);
bool CarrierClock_HasFault(void);
void CarrierClock_LatchFault(void);
/* TIM1 update ISR only. BUSY means triggers are off; deadline failures require immediate bridge shutdown. */
PlatformStatus_t CarrierClock_Begin(CarrierEpoch_t *event);
bool CarrierClock_ArmCurrent(bool pair_ready);
/* ADC JEOS. Reject a timer rollover during the read. Timestamps are core ticks. */
bool CarrierClock_SampleTiming(uint32_t sequence,uint32_t *reference,uint32_t *latch);
#endif
