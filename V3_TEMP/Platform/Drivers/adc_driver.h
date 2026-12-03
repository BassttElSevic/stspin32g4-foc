#ifndef ADC_DRIVER_H
#define ADC_DRIVER_H
#include "board.h"
#include "phase_voltage_sample.h"
enum {ADC_VBUS_RANK_MASK=1u,
#ifdef CURRENT_SWEEP_UV_PAIR
      ADC_PHASE_RANK_MASK=6u /* simultaneous U and V */
#else
      ADC_PHASE_RANK_MASK=14u
#endif
};
#ifdef SWEEP_CENTERED_CURRENT
bool Adc_CenteredSequenceReady(void);
#elif BOARD_SELECT_CURRENT_PAIR
/* TIM1 epoch handler before the injected trigger. True selects V/W. */
bool Adc_SelectCurrentPair(bool prefer_v);
#endif
typedef struct {
 /* Logical order: bus, U, V, W regardless of physical injection rank order. */
 uint16_t raw[4];
#ifdef SWEEP_CENTERED_CURRENT
 /* raw[1]=early U (ADC2 rank 1), raw[2]=middle V, raw[3]=middle W.
  * Retain every physical sample for rail and overcurrent checks. */
 uint16_t early_w_counts,late_u_counts;
#endif
#ifdef SHUNT_PROBE_PHASE
 uint16_t early_selected,early_w,active_ccr[3];
#endif
#ifdef ADC_V_PAD_OBSERVE
 uint16_t v_pad_before,v_pad_after; /* ADC2 direct PA7 voltages surrounding amplified V. */
#endif
 uint8_t valid_rank_mask;
#if BOARD_SELECT_CURRENT_PAIR
 bool current_pair_vw; /* ADC2 sampled V at the same time as W. */
#endif
 uint32_t frame_seq,control_epoch,reference_tick,next_latch_tick,irq_tick;
 float bus_voltage_v; /* Latest bus conversion, or first-carrier mean for paired HSO. */
 bool sampling_window_valid,bus_valid;
 bool carrier_complete; /* Current, terminal voltages and bus from the first carrier. */
 float carrier_volts[3];
 uint32_t carrier_voltage_tick,carrier_ready_tick;
} AdcFrame_t;
PlatformStatus_t Adc_ReadPhaseVoltage(PhaseVoltageSample_t *out);
/* ADC ISR only. Consumes successive fixed voltage groups with one-frame delay. */
/* Completed regular ADC bank. Sums are raw counts over scans. The timestamp
 * is its ADC centroid on the same hardware clock as the injected current. */
typedef struct { uint32_t phase_sum[3],bus_sum,tick,scans; } AdcPhaseInterval;
PlatformStatus_t Adc_ReadPhaseInterval(uint32_t epoch,AdcPhaseInterval *out);
enum { ADC_MEAN_MAX_GROUP=8 };
typedef struct {
 float volts[3],bus,min_bus,max_bus;
 uint32_t tick[ADC_MEAN_MAX_GROUP];
} AdcPhaseMean;
/* PendSV: consecutive fixed-grid voltage groups ending at last_epoch. Ticks are
 * oldest first. Each group's rail status and bus extrema survive averaging. */
PlatformStatus_t Adc_ReadPhaseGroup(uint32_t last_epoch,unsigned count,AdcPhaseMean *out);
PlatformStatus_t Adc_ReadPhaseVoltageAt(uint32_t epoch,PhaseVoltageSample_t *out);
enum { ADC_VOLTAGE_BANK_SCANS=ADC_VOLTAGE_MAX_SCANS };
typedef struct {
 uint32_t sequence,tick;
 uint16_t scans;
 uint8_t slot,bank;
 bool valid;
} AdcVoltageGroup_t;
/* Packed STM32 ADC ranks from one completed timer epoch. */
typedef struct {
 AdcVoltageGroup_t group;
 union {
   struct {uint16_t uv[2*ADC_VOLTAGE_BANK_SCANS],wb[2*ADC_VOLTAGE_BANK_SCANS];};
   struct {uint32_t uv_pair[ADC_VOLTAGE_BANK_SCANS],wb_pair[ADC_VOLTAGE_BANK_SCANS];};
 };
} AdcVoltageBank_t;
/* Capture validates the epoch and age and takes an immutable copy after CCR. */
PlatformStatus_t Adc_CapturePhaseBank(uint32_t epoch,AdcVoltageBank_t *bank);
PlatformStatus_t Adc_DecodePhaseBank(const AdcVoltageBank_t *bank,PhaseVoltageSample_t *out);
void Adc_SetPhaseVoltageSweep(bool enabled); /* Full-carrier voltage scan during identification. */
void Adc_PhaseVoltageOnEpoch(uint32_t epoch,uint32_t sequence); /* TIM1 UEV, after arming the current trigger. */
typedef void (*AdcFrameHandler_t)(const AdcFrame_t *,void *);
PlatformStatus_t Adc_Subscribe(AdcFrameHandler_t handler,void *context);
PlatformStatus_t Adc_CalibrateHardware(void);
PlatformStatus_t Adc_Start(void);
void Adc_Stop(void);
/* ADC2 JEOS entry: verify both ADCs completed this frame, clear flags, call control. */
void Adc_OnInterrupt(void);
/* From injected ADC callback only. Delivers this same frame once the bus
 * and four U/V/W scans complete. Fails closed if the epoch has expired. */
PlatformStatus_t Adc_ScheduleCarrierFrame(const AdcFrame_t *frame);
void Adc_OnCarrierReady(void);
#endif
